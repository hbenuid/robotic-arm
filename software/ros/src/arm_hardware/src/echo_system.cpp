#include "arm_hardware/echo_system.hpp"

#include <cmath>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/logging.hpp"

namespace arm_hardware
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

}  // namespace

hardware_interface::CallbackReturn EchoSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  // The framework reads the block first: it makes every interface the block lists, each at its
  // initial_value.
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  joints_.clear();
  joints_.reserve(info_.joints.size());
  for (const auto & joint : info_.joints) {
    bool commanded = false;
    if (!serves(joint, commanded)) {
      return CallbackReturn::ERROR;
    }
    if (commanded) {  // a read-only joint reports where it started, and nothing may move it
      joints_.push_back(
        {joint.name + "/" + hardware_interface::HW_IF_POSITION,
         joint.name + "/" + hardware_interface::HW_IF_VELOCITY});
    }
  }
  return CallbackReturn::SUCCESS;
}

bool EchoSystem::serves(const hardware_interface::ComponentInfo & joint, bool & commanded) const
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
    "joint '%s': echo hardware commands a joint by position and reports its position and "
    "velocity, or only reports a fixed joint's position - check the robot description's "
    "ros2_control block",
    joint.name.c_str());
  return false;
}

hardware_interface::CallbackReturn EchoSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (const auto & joint : joints_) {
    set_command(joint.position, get_state(joint.position));
    set_state(joint.velocity, 0.0);
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type EchoSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  const double dt = period.seconds();
  for (const auto & joint : joints_) {
    const double target = get_command(joint.position);
    if (std::isnan(target)) {
      continue;  // no command yet: the joint stays where it is
    }
    const double was = get_state(joint.position);
    set_state(joint.position, target);
    set_state(joint.velocity, dt > 0.0 ? (target - was) / dt : 0.0);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type EchoSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  return hardware_interface::return_type::
    OK;  // a real arm's plugin sends each command to its board here
}

}  // namespace arm_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(arm_hardware::EchoSystem, hardware_interface::SystemInterface)
