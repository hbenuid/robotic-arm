#include "arm_mujoco/mujoco_system.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <memory>
#include <numbers>
#include <set>
#include <span>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "mujoco/mujoco.h"
#include "rclcpp/logging.hpp"

namespace arm_mujoco
{

namespace
{

std::vector<std::string> names(const std::vector<hardware_interface::InterfaceInfo> & interfaces)
{
  std::vector<std::string> out;
  out.reserve(interfaces.size());
  for (const auto & interface : interfaces) {
    out.push_back(interface.name);
  }
  return out;
}

// MuJoCo's arrays as spans: its counts are mjtSize (long long) in 3.17, its ids int
template <typename T>
std::span<T> array(T * first, mjtSize count)
{
  return {first, static_cast<std::size_t>(count)};
}

template <typename I>
std::size_t at(I index)
{
  return static_cast<std::size_t>(index);
}

// A joint's start in the block: its position state's initial_value (the interfaces themselves are
// made only after on_init), NaN if it has none.
double start_of(const hardware_interface::ComponentInfo & joint)
{
  for (const auto & state : joint.state_interfaces) {
    if (state.name == hardware_interface::HW_IF_POSITION && !state.initial_value.empty()) {
      return std::stod(state.initial_value);
    }
  }
  return std::nan("");
}

}  // namespace

hardware_interface::CallbackReturn MuJoCoSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & hardware = info_.hardware_parameters;
  const auto mjcf = hardware.find("mjcf");
  const auto gap = hardware.find("table_gap_m");
  if (mjcf == hardware.end() || gap == hardware.end()) {
    RCLCPP_ERROR(get_logger(), "the block's hardware needs the parameters mjcf and table_gap_m");
    return CallbackReturn::ERROR;
  }
  try {
    model_ = build(mjcf->second, std::stod(gap->second));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      get_logger(), "table_gap_m '%s' is not a number: %s", gap->second.c_str(), e.what());
    return CallbackReturn::ERROR;
  }
  if (!model_) {
    return CallbackReturn::ERROR;
  }
  data_.reset(mj_makeData(model_.get()));
  qpos_ = array(data_->qpos, model_->nq);
  qvel_ = array(data_->qvel, model_->nv);
  ctrl_ = array(data_->ctrl, model_->nu);
  const auto qposadr = array(model_->jnt_qposadr, model_->njnt);
  const auto dofadr = array(model_->jnt_dofadr, model_->njnt);

  joints_.clear();
  joints_.reserve(info_.joints.size());
  for (const auto & joint : info_.joints) {
    bool commanded = false;
    if (!serves(joint, commanded)) {
      return CallbackReturn::ERROR;
    }
    const int id = mj_name2id(model_.get(), mjOBJ_JOINT, joint.name.c_str());
    if (id < 0) {
      RCLCPP_ERROR(get_logger(), "joint '%s' is not in the MJCF", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (commanded && mj_name2id(model_.get(), mjOBJ_ACTUATOR, joint.name.c_str()) < 0) {
      RCLCPP_ERROR(
        get_logger(),
        "joint '%s' has no servo to command: an equality's follower moves with its leader",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    double begin = std::nan("");
    try {
      begin = start_of(joint);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        get_logger(), "joint '%s': its initial_value is not a number", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    joints_.push_back(
      {joint.name + "/" + hardware_interface::HW_IF_POSITION,
       commanded ? joint.name + "/" + hardware_interface::HW_IF_VELOCITY : std::string{},
       qposadr[at(id)], dofadr[at(id)], commanded, begin});
  }
  servos_.assign(at(model_->nu), Servo{});
  for (int a = 0; at(a) < servos_.size(); ++a) {
    auto & servo = servos_[at(a)];
    servo.actuator = a;
    const char * name = mj_id2name(model_.get(), mjOBJ_ACTUATOR, a);
    for (const auto & joint : joints_) {
      if (
        joint.commanded &&
        joint.position == std::string(name) + "/" + hardware_interface::HW_IF_POSITION) {
        servo.joint = &joint;
      }
    }
  }
  start();
  return CallbackReturn::SUCCESS;
}

bool MuJoCoSystem::serves(const hardware_interface::ComponentInfo & joint, bool & commanded) const
{
  using hardware_interface::HW_IF_POSITION;
  using hardware_interface::HW_IF_VELOCITY;
  const auto commands = names(joint.command_interfaces);
  const auto states = names(joint.state_interfaces);
  commanded = !commands.empty();
  if (!commanded && states == std::vector<std::string>{HW_IF_POSITION}) {
    return true;
  }
  if (
    commands == std::vector<std::string>{HW_IF_POSITION} &&
    states == std::vector<std::string>{HW_IF_POSITION, HW_IF_VELOCITY}) {
    return true;
  }
  RCLCPP_ERROR(
    get_logger(),
    "joint '%s': the sim commands a joint by position and reports its position and velocity, or "
    "only reports a held joint's position - check the robot description's ros2_control block",
    joint.name.c_str());
  return false;
}

std::unique_ptr<mjModel, MuJoCoSystem::ModelDeleter> MuJoCoSystem::build(
  const std::string & mjcf, double table_gap) const
{
  std::array<char, 1024> error{};
  mjSpec * spec = mj_parseXML(mjcf.c_str(), nullptr, error.data(), static_cast<int>(error.size()));
  if (spec == nullptr) {
    RCLCPP_ERROR(get_logger(), "MuJoCo could not read '%s': %s", mjcf.c_str(), error.data());
    return nullptr;
  }
  spec->option.timestep = kTimestepS;
  spec->option.integrator = mjINT_IMPLICITFAST;  // the servos' damping taken implicitly

  // the table: a plane whose top is where MoveIt's table's top is
  mjsGeom * table = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
  mjs_setName(table->element, "table");
  table->type = mjGEOM_PLANE;
  table->size[0] = 1.0;
  table->size[1] = 1.0;
  table->size[2] = 0.01;
  table->pos[2] = -table_gap;

  // a position servo on every joint but an equality's follower (gains set once the arm stands)
  std::set<std::string> followers;
  for (mjsElement * e = mjs_firstElement(spec, mjOBJ_EQUALITY); e != nullptr;
       e = mjs_nextElement(spec, e)) {
    const mjsEquality * equality = mjs_asEquality(e);
    if (equality->type == mjEQ_JOINT) {
      followers.insert(mjs_getString(equality->name1));
    }
  }
  std::vector<std::string> servoed;
  for (mjsElement * e = mjs_firstElement(spec, mjOBJ_JOINT); e != nullptr;
       e = mjs_nextElement(spec, e)) {
    std::string name = mjs_getString(mjs_getName(e));
    if (!followers.contains(name)) {
      servoed.push_back(std::move(name));
    }
  }
  for (const auto & name : servoed) {
    mjsActuator * servo = mjs_addActuator(spec, nullptr);
    mjs_setName(servo->element, name.c_str());
    mjs_setString(servo->target, name.c_str());
    servo->trntype = mjTRN_JOINT;
    servo->gaintype = mjGAIN_FIXED;
    servo->biastype = mjBIAS_AFFINE;
  }

  std::unique_ptr<mjModel, ModelDeleter> model(mj_compile(spec, nullptr));
  if (!model) {
    RCLCPP_ERROR(
      get_logger(), "MuJoCo could not compile '%s': %s", mjcf.c_str(), mjs_getError(spec));
  }
  mj_deleteSpec(spec);
  return model;
}

void MuJoCoSystem::start()
{
  for (const auto & joint : joints_) {
    if (!std::isnan(joint.start)) {
      qpos_[at(joint.qpos)] = joint.start;
    }
  }
  // each follower where its equality puts it: y - y0 = c0 + c1 dx + c2 dx^2 + ..., dx = x - x0
  const auto qposadr = array(model_->jnt_qposadr, model_->njnt);
  const auto qpos0 = array(model_->qpos0, model_->nq);
  const auto types = array(model_->eq_type, model_->neq);
  const auto follower = array(model_->eq_obj1id, model_->neq);
  const auto leader = array(model_->eq_obj2id, model_->neq);
  const auto coefficients = array(model_->eq_data, model_->neq * mjNEQDATA);
  for (std::size_t e = 0; e < types.size(); ++e) {
    if (types[e] != mjEQ_JOINT) {
      continue;
    }
    const auto y = at(qposadr[at(follower[e])]);
    const auto x = at(qposadr[at(leader[e])]);
    const double dx = qpos_[x] - qpos0[x];
    double dy = 0.0;
    double power = 1.0;
    for (std::size_t k = 0; k < 5; ++k) {
      dy += coefficients[(e * mjNEQDATA) + k] * power;
      power *= dx;
    }
    qpos_[y] = qpos0[y] + dy;
  }
  mj_forward(model_.get(), data_.get());

  // each servo a critically damped spring of kServoHz at the arm's inertia about its joint, here
  const auto nv = at(model_->nv);
  std::vector<mjtNum> mass(nv * nv);
  mj_fullM(model_.get(), data_.get(), mass.data());
  const double w = 2.0 * std::numbers::pi * kServoHz;
  const auto transmission = array(model_->actuator_trnid, model_->nu * 2);
  const auto dofadr = array(model_->jnt_dofadr, model_->njnt);
  const auto gain = array(model_->actuator_gainprm, model_->nu * mjNGAIN);
  const auto bias = array(model_->actuator_biasprm, model_->nu * mjNBIAS);
  for (auto & servo : servos_) {
    const auto a = at(servo.actuator);
    const auto joint = at(transmission[a * 2]);  // its transmission's target: the joint
    const auto dof = at(dofadr[joint]);
    const double inertia = mass[(dof * nv) + dof];
    const double kp = inertia * w * w;
    const double kv = 2.0 * inertia * w;
    gain[a * mjNGAIN] = kp;
    bias[(a * mjNBIAS) + 1] = -kp;
    bias[(a * mjNBIAS) + 2] = -kv;
    servo.lead = kv / kp;
    servo.from = servo.to = qpos_[at(qposadr[joint])];
    servo.slope = 0.0;
    ctrl_[a] = servo.from;
  }
}

hardware_interface::CallbackReturn MuJoCoSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (const auto & joint : joints_) {
    if (joint.commanded) {
      set_command(joint.position, get_state(joint.position));
    }
  }
  for (auto & servo : servos_) {
    servo.to = servo.from;
    servo.slope = 0.0;
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type MuJoCoSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  const int steps =
    std::clamp(static_cast<int>(std::lround(period.seconds() / kTimestepS)), 1, kMaxSteps);
  for (int k = 1; k <= steps; ++k) {
    const double s = static_cast<double>(k) / steps;
    for (const auto & servo : servos_) {
      ctrl_[at(servo.actuator)] =
        servo.from + ((servo.to - servo.from) * s) + (servo.lead * servo.slope);
    }
    mj_step(model_.get(), data_.get());
  }
  for (auto & servo : servos_) {  // the target reached: it holds there until a newer command
    servo.from = servo.to;
    servo.slope = 0.0;
  }
  for (const auto & joint : joints_) {
    set_state(joint.position, qpos_[at(joint.qpos)]);
    if (joint.commanded) {
      set_state(joint.velocity, qvel_[at(joint.qvel)]);
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MuJoCoSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  const double dt = period.seconds();
  for (auto & servo : servos_) {
    if (servo.joint == nullptr) {
      continue;  // a servo the block does not command holds its joint where it started
    }
    const double target = get_command(servo.joint->position);
    if (std::isnan(target)) {
      continue;
    }
    servo.to = target;
    servo.slope = dt > 0.0 ? (target - servo.from) / dt : 0.0;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace arm_mujoco

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(arm_mujoco::MuJoCoSystem, hardware_interface::SystemInterface)
