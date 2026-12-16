// The arm simulated in MuJoCo, as a ros2_control hardware plugin (software/ros/plan.md step 4.3):
// the user's first plugin with physics in it. cad/robot/arm.xml (the CAD's links, inertias and
// collision pieces) stands on the table, under gravity, with a stiff position servo on every joint
// that is not an equality's follower (jaw_b follows jaw_a). Each controller tick, read() steps the
// physics on by the tick's length - in real time, as the controller manager keeps time - with
// each servo's target moving from its last command to the newest; write() takes the newest
// commands. MuJoCo is conda-forge's libmujoco.
//
//   ros2 launch arm_bringup moveit.launch.py hardware:=sim    (`pixi run sim`)
//
// The block's hardware parameters: mjcf (arm.xml's path) and table_gap_m (the table's top under
// base_link's bottom face: arm_driver/scene.py's TABLE_GAP_M, where MoveIt's table stands).

#pragma once

#include <memory>
#include <span>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "mujoco/mujoco.h"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace arm_mujoco
{

inline constexpr double kTimestepS =
  0.001;                                  // 1 kHz physics: a 40 Hz servo is well inside its reach
inline constexpr double kServoHz = 40.0;  // each servo's natural frequency: gravity bends a held
                                          // joint by under a tenth of a degree
inline constexpr int kMaxSteps = 100;     // a late tick steps at most 0.1 s: a stalled machine
                                          // skips the backlog, as the Python sim did

class MuJoCoSystem : public hardware_interface::SystemInterface
{
public:
  // Once, as the controller manager loads the plugin: builds the scene from arm.xml, puts every
  // joint at the block's start, and sets each servo's stiffness from the arm's inertia there.
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  // As a controller is about to take over: each command starts where its joint stands.
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  // Every tick, before the controllers: the physics stepped on by the tick, then each joint's place.
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // Every tick, after the controllers: the newest commands become the servos' next targets.
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct ModelDeleter
  {
    void operator()(mjModel * model) const { mj_deleteModel(model); }
  };
  struct DataDeleter
  {
    void operator()(mjData * data) const { mj_deleteData(data); }
  };

  struct Joint
  {
    std::string position;  // "<joint>/position": its command (if commanded), and its position state
    std::string velocity;  // "<joint>/velocity": its velocity state (commanded joints only)
    int qpos = 0;          // its place in MuJoCo's positions
    int qvel = 0;          // ... and velocities
    bool commanded = false;
    double start = 0.0;  // where it starts: its position's initial_value in the block (NaN: none)
  };

  struct Servo
  {
    int actuator = 0;
    const Joint * joint = nullptr;  // the block's commanded joint it serves, or none (it holds)
    double from = 0.0;              // the target at the tick's start
    double to = 0.0;                // ... and at its end: the newest command
    double slope = 0.0;             // the target's speed between them, fed forward
    double lead = 0.0;              // kv / kp: how far ahead of the target a speed puts the servo
  };

  // Whether the plugin serves `joint` as the block offers it; logs why not.
  bool serves(const hardware_interface::ComponentInfo & joint, bool & commanded) const;
  // The scene: arm.xml, the sim's options, the table and the servos; nullptr (logged) on failure.
  std::unique_ptr<mjModel, ModelDeleter> build(const std::string & mjcf, double table_gap) const;
  // Every joint at the block's start, each follower where its equality puts it, the servos tuned.
  void start();

  std::unique_ptr<mjModel, ModelDeleter> model_;
  std::unique_ptr<mjData, DataDeleter> data_;
  std::span<mjtNum> qpos_;
  std::span<mjtNum> qvel_;
  std::span<mjtNum> ctrl_;
  std::vector<Joint> joints_;  // the block's joints, in its order
  std::vector<Servo> servos_;  // every servo, in MuJoCo's order
};

}  // namespace arm_mujoco
