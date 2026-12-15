// The arm's first ros2_control hardware plugin (software/ros/plan.md step 4.2): hardware that
// does exactly what it is told. Each tick, read() reports every commanded joint where the last
// command put it, with the speed that took; write() has no device to send to. It is what
// ros2_control's mock hardware does, in code small enough to read whole: the pattern the sim's
// plugin (step 4.3) and the real arm's (step 4.5) follow, with physics or CAN in read() and
// write().
//
//   ros2 launch arm_bringup moveit.launch.py hardware:=echo    (`pixi run moveit-echo`)

#pragma once

#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace arm_hardware
{

class EchoSystem : public hardware_interface::SystemInterface
{
public:
  // Once, as the controller manager loads the plugin: checks the robot description's ros2_control
  // block offers what the plugin serves - a commanded joint takes a position command and reports
  // position and velocity, a joint with no command (a jaw) reports its position alone - and names
  // each interface once, so the control loop never builds a string.
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  // As a controller is about to take over: each command starts where its joint stands.
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  // Every tick, before the controllers: where each joint is now - here, its last command.
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // Every tick, after the controllers: send their commands to the device - here, none.
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Whether the plugin serves `joint` as the block offers it; logs why not.
  bool serves(const hardware_interface::ComponentInfo & joint, bool & commanded) const;

  struct Joint
  {
    std::string position;  // "<joint>/position": its command, and its position state
    std::string velocity;  // "<joint>/velocity": its velocity state
  };
  std::vector<Joint> joints_;  // the commanded joints, in the block's order
};

}  // namespace arm_hardware
