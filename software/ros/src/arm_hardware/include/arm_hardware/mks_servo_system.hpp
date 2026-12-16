// The real arm's ros2_control hardware plugin (software/ros/plan.md step 4.5): the six SERVO42D
// boards on the CANable, through mks_servo (step 4.4) - thin, as robot makers' plugins are on their
// driver libraries. Its life follows the arm's:
//
//   configure   open the CAN adapter (refused while another program holds it) and check the user's
//               homing still holds: every board's encoder where the homing record left it
//   activate    the boards' heartbeat on (each stops by itself if no frame reaches it for
//               heartbeat_ms: a frozen computer or a pulled cable), every board enabled, each
//               command starting where its joint stands
//   read        every board's encoder, each tick, as the joints' positions and velocities
//   write       each joint's new target to its board (F5), no faster than its saved top speed,
//               with its saved ramp, inside its saved limits
//   deactivate  F7 - the emergency stop - to every board, the heartbeat off
//   cleanup     the encoders' last readings out (last_counts_file), the adapter let go
//
// What it is given (the robot description's ros2_control block, which arm_driver's real_arm.py
// fills in from the arm's saved settings and the homing record before ROS starts): the port, and
// per arm joint its board's CAN id, the straight line from the URDF angle to board counts
// (counts_per_rad, counts_at_zero), the reading the homing expects (expect_counts), the top speed
// (max_rpm) and the ramp (acc); the URDF's limits are the saved ones. It never homes, zeroes or
// sets up a board: the dashboard's, the user's.
//
//   ros2 launch arm_bringup moveit.launch.py hardware:=real port:=...   (`pixi run drive-fake`)

#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "mks_servo/protocol.hpp"
#include "mks_servo/slcan_bus.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace arm_hardware
{

class MksServoSystem : public hardware_interface::SystemInterface
{
public:
  MksServoSystem() = default;
  // A plugin dropped while the arm is live (the control node ending without deactivating it)
  // stops every board first.
  ~MksServoSystem() override;
  MksServoSystem(const MksServoSystem &) = delete;
  MksServoSystem & operator=(const MksServoSystem &) = delete;
  MksServoSystem(MksServoSystem &&) = delete;
  MksServoSystem & operator=(MksServoSystem &&) = delete;

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Joint
  {
    std::string name;
    std::string position;  // "<joint>/position": its command, and its position state
    std::string velocity;  // "<joint>/velocity": its velocity state
    std::uint16_t can_id = 0;
    double counts_per_rad = 0.0;     // board counts per URDF radian, signed
    double counts_at_zero = 0.0;     // board counts at the URDF's 0
    std::int64_t expect_counts = 0;  // the encoder's reading the homing record left
    int max_rpm = 0;                 // the saved top speed, as the motor's RPM
    int acc = 0;                     // the saved board ramp
    double min_rad = 0.0;            // the URDF's limits (the saved ones); NaN: none
    double max_rad = 0.0;
    std::int64_t counts = 0;                            // the encoder's last reading
    std::optional<mks_servo::Reply> reply;              // this round's reply
    int misses = 0;                                     // reads in a row with no reply
    std::chrono::steady_clock::time_point last_answer;  // its encoder's last reply
    std::optional<std::int32_t> sent;                   // the last target sent, counts
    std::chrono::steady_clock::time_point last_tx;
  };

  // Each joint's numbers from its <param>s; false (logged) for one missing or unreadable.
  bool parse(const hardware_interface::ComponentInfo & joint, Joint & out) const;
  // `frame` to `joint`'s board, at least kTxGap after the last one to it.
  void send(Joint & joint, const mks_servo::Frame & frame);
  // Every board's reply with `code` into its joint's `reply`, until all have one or `timeout`;
  // returns whether all did. A move's reply on the way - 0 (refused) or 3 (stopped at a limit) -
  // fails the move: refused_ names the joint.
  bool collect(std::uint8_t code, std::chrono::milliseconds timeout);
  // Sends each board `make(joint)` and collects; true when every board answered status 1.
  template <typename Make>
  bool confirm_all(std::uint8_t code, Make make, std::chrono::milliseconds timeout);
  // Every board's encoder into its joint's counts; returns whether all answered.
  bool read_encoders(std::chrono::milliseconds timeout);
  static double radians(const Joint & joint);
  // F7 to every board and the heartbeat off - best effort, whatever answers.
  void stop_boards();
  // The encoders' last readings out to last_counts_file_, the adapter let go.
  void release();

  std::vector<Joint> joints_;  // the arm's joints, in the block's order
  std::string port_;
  int heartbeat_ms_ = 0;
  std::int64_t match_counts_ = 0;
  std::string last_counts_file_;
  std::unique_ptr<mks_servo::SlcanBus> bus_;
  bool live_ = false;    // activated: boards may move
  std::string refused_;  // a joint whose board refused or ended a move, this round
};

}  // namespace arm_hardware
