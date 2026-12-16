#include "arm_hardware/mks_servo_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "mks_servo/protocol.hpp"
#include "mks_servo/slcan_bus.hpp"
#include "rclcpp/logging.hpp"

namespace arm_hardware
{

namespace
{

using std::chrono::milliseconds;

// The boards lose a frame sent within ~0.25 ms of the one before to them; 1 ms apart, none of 4400
// was lost (measured on the arm: robotic_arm's dashboard/bus.py, TX_GAP_S).
constexpr auto kTxGap = std::chrono::microseconds(1000);
constexpr auto kSetupTimeout = milliseconds(500);  // configure's, activate's and the stop's waits
constexpr auto kReadTimeout = milliseconds(12);    // a tick's encoder replies (a tick: 20 ms)
constexpr double kCountsPerTurn = 0x4000;
constexpr double kLimitSlack = 1e-3;  // rad past a limit a command may sit (rounding)
constexpr int kAccMax = 255;

std::string text_of(const std::unordered_map<std::string, std::string> & params, const char * key)
{
  const auto found = params.find(key);
  if (found == params.end()) {
    throw std::invalid_argument(std::string("no <param name=\"") + key + "\">");
  }
  return found->second;
}

double number(const std::unordered_map<std::string, std::string> & params, const char * key)
{
  const auto text = text_of(params, key);
  try {
    return std::stod(text);
  } catch (const std::exception &) {
    throw std::invalid_argument(std::string(key) + " '" + text + "' is not a number");
  }
}

std::int64_t whole(const std::unordered_map<std::string, std::string> & params, const char * key)
{
  const double value = number(params, key);
  if (std::trunc(value) != value) {
    throw std::invalid_argument(std::string(key) + " " + text_of(params, key) + " is not whole");
  }
  return static_cast<std::int64_t>(value);
}

}  // namespace

MksServoSystem::~MksServoSystem()
{
  try {
    if (live_) {
      stop_boards();
    }
    release();
    // NOLINTNEXTLINE(bugprone-empty-catch): a destructor stops what it can and must not throw
  } catch (...) {
  }
}

hardware_interface::CallbackReturn MksServoSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  using hardware_interface::HW_IF_POSITION;
  using hardware_interface::HW_IF_VELOCITY;
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  try {
    const auto & hardware = info_.hardware_parameters;
    port_ = text_of(hardware, "port");
    heartbeat_ms_ = static_cast<int>(whole(hardware, "heartbeat_ms"));
    match_counts_ = whole(hardware, "match_counts");
    const auto file = hardware.find("last_counts_file");
    last_counts_file_ = file == hardware.end() ? "" : file->second;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "the ros2_control block's <hardware>: %s", e.what());
    return CallbackReturn::ERROR;
  }
  joints_.clear();
  joints_.reserve(info_.joints.size());
  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.empty()) {
      continue;  // a read-only joint (a jaw): no board, it stays where it starts
    }
    const bool position_only =
      joint.command_interfaces.size() == 1 && joint.command_interfaces[0].name == HW_IF_POSITION;
    const bool reports = joint.state_interfaces.size() == 2 &&
                         joint.state_interfaces[0].name == HW_IF_POSITION &&
                         joint.state_interfaces[1].name == HW_IF_VELOCITY;
    if (!position_only || !reports) {
      RCLCPP_ERROR(
        get_logger(),
        "joint '%s': the arm's boards take a position command and report position and velocity - "
        "check the robot description's ros2_control block",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    Joint out;
    if (!parse(joint, out)) {
      return CallbackReturn::ERROR;
    }
    joints_.push_back(out);
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    for (std::size_t j = i + 1; j < joints_.size(); ++j) {
      if (joints_[i].can_id == joints_[j].can_id) {
        RCLCPP_ERROR(
          get_logger(), "joints '%s' and '%s' share board %u", joints_[i].name.c_str(),
          joints_[j].name.c_str(), joints_[i].can_id);
        return CallbackReturn::ERROR;
      }
    }
  }
  return CallbackReturn::SUCCESS;
}

bool MksServoSystem::parse(const hardware_interface::ComponentInfo & joint, Joint & out) const
{
  try {
    const auto & p = joint.parameters;
    out.name = joint.name;
    out.position = joint.name + "/" + hardware_interface::HW_IF_POSITION;
    out.velocity = joint.name + "/" + hardware_interface::HW_IF_VELOCITY;
    const auto id = whole(p, "can_id");
    if (id < 1 || std::cmp_greater(id, mks_servo::kMaxId)) {
      throw std::invalid_argument("can_id " + std::to_string(id) + " outside 1..0x7FF");
    }
    out.can_id = static_cast<std::uint16_t>(id);
    out.counts_per_rad = number(p, "counts_per_rad");
    out.counts_at_zero = number(p, "counts_at_zero");
    out.expect_counts = whole(p, "expect_counts");
    out.max_rpm = static_cast<int>(whole(p, "max_rpm"));
    out.acc = static_cast<int>(whole(p, "acc"));
    if (!std::isfinite(out.counts_per_rad) || out.counts_per_rad == 0.0) {
      throw std::invalid_argument("counts_per_rad must be a non-zero number");
    }
    if (out.max_rpm < 1 || out.max_rpm > mks_servo::kMaxSpeedRpm) {
      throw std::invalid_argument("max_rpm " + std::to_string(out.max_rpm) + " outside 1..3000");
    }
    if (out.acc < 0 || out.acc > kAccMax) {
      throw std::invalid_argument("acc " + std::to_string(out.acc) + " outside 0..255");
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "joint '%s': %s", joint.name.c_str(), e.what());
    return false;
  }
  const auto limits = info_.limits.find(joint.name);
  const bool limited = limits != info_.limits.end() && limits->second.has_position_limits;
  out.min_rad = limited ? limits->second.min_position : std::numeric_limits<double>::quiet_NaN();
  out.max_rad = limited ? limits->second.max_position : std::numeric_limits<double>::quiet_NaN();
  return true;
}

void MksServoSystem::send(Joint & joint, const mks_servo::Frame & frame)
{
  std::this_thread::sleep_until(joint.last_tx + kTxGap);
  bus_->send(frame);
  joint.last_tx = std::chrono::steady_clock::now();
}

bool MksServoSystem::collect(std::uint8_t code, milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  auto waiting = std::count_if(
    joints_.begin(), joints_.end(), [](const Joint & joint) { return !joint.reply.has_value(); });
  while (waiting > 0) {
    const auto left =
      std::chrono::duration_cast<milliseconds>(deadline - std::chrono::steady_clock::now());
    const auto frame = bus_->receive(std::max(left, milliseconds(0)));
    if (!frame) {
      return false;
    }
    for (auto & joint : joints_) {
      if (frame->id() != joint.can_id) {
        continue;
      }
      const auto reply = mks_servo::parse(*frame, joint.can_id, mks_servo::Checksum::Sum8);
      if (!reply) {
        break;
      }
      if (reply->code() == code && !joint.reply) {
        joint.reply = reply;
        --waiting;
      } else if (reply->code() == mks_servo::code::kMoveToAxis) {
        const auto status = reply->status();
        if (status == 0 || status == 3) {  // refused, or stopped at a limit
          refused_ = joint.name;
        }
      }
      break;
    }
  }
  return true;
}

template <typename Make>
bool MksServoSystem::confirm_all(std::uint8_t code, Make make, milliseconds timeout)
{
  for (auto & joint : joints_) {
    joint.reply.reset();
    send(joint, make(joint));
  }
  collect(code, timeout);
  bool all = true;
  for (const auto & joint : joints_) {
    if (!joint.reply || joint.reply->status() != 1) {
      RCLCPP_ERROR(
        get_logger(), "%s's board (%u) did not confirm 0x%02X", joint.name.c_str(), joint.can_id,
        code);
      all = false;
    }
  }
  return all;
}

bool MksServoSystem::read_encoders(milliseconds timeout)
{
  for (auto & joint : joints_) {
    joint.reply.reset();
    send(joint, mks_servo::read_encoder(joint.can_id, mks_servo::Checksum::Sum8));
  }
  collect(mks_servo::code::kReadEncoder, timeout);
  bool all = true;
  for (auto & joint : joints_) {
    const auto counts = joint.reply ? mks_servo::encoder(*joint.reply) : std::nullopt;
    if (counts) {
      joint.counts = *counts;
      joint.misses = 0;
      joint.last_answer = std::chrono::steady_clock::now();
    } else {
      ++joint.misses;
      all = false;
    }
  }
  return all;
}

double MksServoSystem::radians(const Joint & joint)
{
  return (static_cast<double>(joint.counts) - joint.counts_at_zero) / joint.counts_per_rad;
}

hardware_interface::CallbackReturn MksServoSystem::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  try {
    bus_ = std::make_unique<mks_servo::SlcanBus>(port_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  read_encoders(kSetupTimeout);
  std::string problems;
  for (const auto & joint : joints_) {
    if (joint.misses > 0) {
      problems +=
        "\n  " + joint.name + ": its board (" + std::to_string(joint.can_id) + ") does not answer";
    } else if (std::llabs(joint.counts - joint.expect_counts) > match_counts_) {
      problems += "\n  " + joint.name + ": its encoder reads " + std::to_string(joint.counts) +
                  " counts, " + std::to_string(joint.counts - joint.expect_counts) +
                  " from where it was left (" + std::to_string(joint.expect_counts) +
                  "): it moved, or lost power";
    }
  }
  if (!problems.empty()) {
    RCLCPP_ERROR(
      get_logger(), "the arm is not homed - home it in the dashboard:%s", problems.c_str());
    bus_.reset();
    return CallbackReturn::ERROR;
  }
  for (const auto & joint : joints_) {
    set_state(joint.position, radians(joint));
    set_state(joint.velocity, 0.0);
  }
  RCLCPP_INFO(get_logger(), "on %s: every board answers and the homing holds", port_.c_str());
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MksServoSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const auto beat = static_cast<std::uint32_t>(heartbeat_ms_);
  const bool beating = confirm_all(
    mks_servo::code::kSetHeartbeat,
    [beat](const Joint & joint) {
      return mks_servo::set_heartbeat(joint.can_id, mks_servo::Checksum::Sum8, beat);
    },
    kSetupTimeout);
  const bool enabled =
    beating && confirm_all(
                 mks_servo::code::kEnable,
                 [](const Joint & joint) {
                   return mks_servo::enable(joint.can_id, mks_servo::Checksum::Sum8, true);
                 },
                 kSetupTimeout);
  if (!enabled || !read_encoders(kSetupTimeout)) {
    stop_boards();
    return CallbackReturn::ERROR;
  }
  for (auto & joint : joints_) {
    set_state(joint.position, radians(joint));
    set_state(joint.velocity, 0.0);
    set_command(joint.position, radians(joint));  // a controller taking over moves nothing
    // the board holds where it stands: no target goes out until a command differs from it (an F5 to
    // "here" would move a board whose F5 coordinate has drifted from its encoder: open_issues.md)
    joint.sent = static_cast<std::int32_t>(joint.counts);
  }
  refused_.clear();
  live_ = true;
  RCLCPP_INFO(get_logger(), "live: heartbeat %d ms, every board enabled", heartbeat_ms_);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MksServoSystem::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  stop_boards();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MksServoSystem::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  release();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MksServoSystem::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (live_) {
    stop_boards();
  }
  release();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MksServoSystem::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  stop_boards();
  release();
  return CallbackReturn::SUCCESS;
}

void MksServoSystem::stop_boards()
{
  if (!bus_) {
    return;
  }
  live_ = false;
  try {
    const bool stopped = confirm_all(
      mks_servo::code::kEmergencyStop,
      [](const Joint & joint) {
        return mks_servo::emergency_stop(joint.can_id, mks_servo::Checksum::Sum8, false);
      },
      kSetupTimeout);
    confirm_all(
      mks_servo::code::kSetHeartbeat,
      [](const Joint & joint) {
        return mks_servo::set_heartbeat(joint.can_id, mks_servo::Checksum::Sum8, 0);
      },
      kSetupTimeout);
    if (stopped) {
      RCLCPP_INFO(get_logger(), "stopped: every board confirmed F7");
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "stopping the boards: %s", e.what());
  }
}

void MksServoSystem::release()
{
  if (!bus_) {
    return;
  }
  try {
    read_encoders(kSetupTimeout);  // where each stands now, stopped
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "the last readings: %s", e.what());
  }
  bus_.reset();
  if (last_counts_file_.empty()) {
    return;
  }
  // only what this plugin read while it held the adapter throughout: arm_driver's real_arm.py
  // writes it into the homing record, so the dashboard started next finds the homing holds
  std::ofstream out(last_counts_file_);
  for (const auto & joint : joints_) {
    out << joint.name << ' ' << joint.counts << '\n';
  }
  if (!out) {
    RCLCPP_ERROR(get_logger(), "cannot write %s", last_counts_file_.c_str());
  }
}

hardware_interface::return_type MksServoSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!bus_) {
    return hardware_interface::return_type::ERROR;
  }
  try {
    read_encoders(kReadTimeout);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    return hardware_interface::return_type::ERROR;
  }
  const double dt = period.seconds();
  const auto now = std::chrono::steady_clock::now();
  for (const auto & joint : joints_) {
    // silent as long as the heartbeat lets a board go unheard: as good as gone (the board itself
    // has stopped by then if it heard nothing either)
    if (now - joint.last_answer > std::chrono::milliseconds(heartbeat_ms_)) {
      RCLCPP_ERROR(
        get_logger(), "%s's board (%u) stopped answering", joint.name.c_str(), joint.can_id);
      return hardware_interface::return_type::ERROR;
    }
    if (joint.misses > 0) {
      continue;  // keeps its last state this tick
    }
    const double was = get_state(joint.position);
    const double now = radians(joint);
    set_state(joint.position, now);
    set_state(joint.velocity, dt > 0.0 ? (now - was) / dt : 0.0);
  }
  if (!refused_.empty()) {
    RCLCPP_ERROR(get_logger(), "%s's board refused or ended a move", refused_.c_str());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MksServoSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!bus_ || !live_) {
    return hardware_interface::return_type::OK;
  }
  const double dt = std::max(period.seconds(), 1e-3);
  try {
    for (auto & joint : joints_) {
      const double target = get_command(joint.position);
      if (std::isnan(target)) {
        continue;
      }
      if (
        !std::isfinite(target) ||
        (std::isfinite(joint.min_rad) && target < joint.min_rad - kLimitSlack) ||
        (std::isfinite(joint.max_rad) && target > joint.max_rad + kLimitSlack)) {
        RCLCPP_ERROR(
          get_logger(), "%s: a target of %f rad, outside its saved limits %f..%f",
          joint.name.c_str(), target, joint.min_rad, joint.max_rad);
        return hardware_interface::return_type::ERROR;
      }
      const double counts = std::round(joint.counts_at_zero + (target * joint.counts_per_rad));
      if (std::fabs(counts) > mks_servo::kInt24Max) {
        RCLCPP_ERROR(
          get_logger(), "%s: %f rad is past the board's range", joint.name.c_str(), target);
        return hardware_interface::return_type::ERROR;
      }
      const auto goal = static_cast<std::int32_t>(counts);
      if (joint.sent == goal) {
        continue;  // no new target: the board is on its way to it, or there
      }
      // the speed that reaches the target by the next tick, no faster than the saved top speed
      const auto from =
        joint.sent ? static_cast<double>(*joint.sent) : static_cast<double>(joint.counts);
      const double rpm = std::fabs(counts - from) / kCountsPerTurn / dt * 60.0;
      const int speed = std::clamp(static_cast<int>(std::ceil(rpm)), 1, joint.max_rpm);
      send(
        joint,
        mks_servo::move_to_axis(joint.can_id, mks_servo::Checksum::Sum8, goal, speed, joint.acc));
      joint.sent = goal;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "%s", e.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace arm_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(arm_hardware::MksServoSystem, hardware_interface::SystemInterface)
