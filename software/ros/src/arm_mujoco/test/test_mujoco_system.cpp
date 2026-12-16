// The MuJoCo plugin, loaded as the controller manager loads it - ros2_control's resource manager
// on the robot description the launch makes for hardware:=sim (xacro, at build) - and driven by
// hand, one controller tick at a time: the commands a trajectory controller would send, write(),
// read(). The physics checks the Python sim had (arm_driver/test/test_physics.py, retired): the
// arm holds its homed pose under gravity, follows a move to its end, stops where its commands stop,
// and meets the table.

#include <gtest/gtest.h>

#include <cmath>
#include <exception>
#include <fstream>
#include <map>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

const std::vector<std::string> kArm{"base_yaw",     "shoulder_pitch", "elbow_pitch",
                                    "forearm_roll", "wrist_pitch",    "wrist_roll"};
constexpr double kHoldDeg = 0.1;  // what gravity may bend a held joint by: the servos are stiff
constexpr double kTickS = 0.01;   // the controller manager's 100 Hz

double deg(double rad) { return rad * 180.0 / std::numbers::pi; }
double rad(double deg) { return deg * std::numbers::pi / 180.0; }

std::string sim_urdf()
{
  const std::ifstream file(ARM_SIM_URDF);
  std::stringstream text;
  text << file.rdbuf();
  return text.str();
}

std::string replaced(std::string text, const std::string & from, const std::string & to)
{
  const auto at = text.find(from);
  EXPECT_NE(at, std::string::npos) << from;
  if (at != std::string::npos) {
    text.replace(at, from.size(), to);
  }
  return text;
}

// The arm in the plugin, ticked as the controller manager ticks it.
class Sim
{
public:
  explicit Sim(const std::string & urdf) : rm_(urdf, clock_, logger_, true)
  {
    for (const auto & name : kArm) {
      commands_.emplace(name, rm_.claim_command_interface(name + "/position"));
      start_[name] = position(name);
    }
  }

  // One tick: the commands set (the others keep theirs), write(), then read() - the physics on.
  void tick(const std::map<std::string, double> & commands = {})
  {
    for (const auto & [name, value] : commands) {
      EXPECT_TRUE(commands_.at(name).set_value(value));
    }
    const auto now = clock_->now();
    rm_.write(now, rclcpp::Duration::from_seconds(kTickS));
    rm_.read(now, rclcpp::Duration::from_seconds(kTickS));
  }

  void hold(double seconds)
  {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / kTickS)); ++i) {
      tick();
    }
  }

  double position(const std::string & joint)
  {
    auto state = rm_.claim_state_interface(joint + "/position");
    return state.get_optional<double>().value_or(std::nan(""));
  }

  double start(const std::string & joint) const { return start_.at(joint); }

  // How far, in degrees, each joint stands from where it should.
  std::map<std::string, double> off_deg(const std::map<std::string, double> & want)
  {
    std::map<std::string, double> off;
    for (const auto & [name, value] : want) {
      off[name] = std::abs(deg(position(name) - value));
    }
    return off;
  }

private:
  rclcpp::Clock::SharedPtr clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  rclcpp::Logger logger_ = rclcpp::get_logger("test_mujoco_system");
  hardware_interface::ResourceManager rm_;
  std::map<std::string, hardware_interface::LoanedCommandInterface> commands_;
  std::map<std::string, double> start_;
};

double worst(const std::map<std::string, double> & off)
{
  double out = 0.0;
  for (const auto & [name, value] : off) {
    out = std::max(out, value);
  }
  return out;
}

}  // namespace

TEST(MuJoCoSystem, HoldsTheHomedPoseUnderGravity)
{
  Sim sim(sim_urdf());
  const double jaw = sim.position("jaw_a");
  sim.hold(2.0);
  std::map<std::string, double> start;
  for (const auto & name : kArm) {
    start[name] = sim.start(name);
  }
  EXPECT_LT(worst(sim.off_deg(start)), kHoldDeg);
  EXPECT_NEAR(sim.position("jaw_a"), jaw, 0.0005);  // metres: the jaws still open
}

TEST(MuJoCoSystem, FollowsAMoveToItsEndWhileTheOthersHold)
{
  // the MoveIt test's move, ramped over 2 s as a trajectory controller sends it
  Sim sim(sim_urdf());
  const std::map<std::string, double> move{
    {"base_yaw", 0.3}, {"elbow_pitch", 0.2}, {"wrist_pitch", -0.2}};
  double lag = 0.0;
  for (int i = 1; i <= 200; ++i) {
    std::map<std::string, double> now;
    for (const auto & [name, delta] : move) {
      now[name] = sim.start(name) + (delta * i / 200.0);
    }
    sim.tick(now);
    lag = std::max(lag, worst(sim.off_deg(now)));
  }
  EXPECT_LT(lag, kHoldDeg) << "lagged its commands";
  sim.hold(1.0);
  std::map<std::string, double> goal;
  std::map<std::string, double> others;
  for (const auto & name : kArm) {
    if (move.contains(name)) {
      goal[name] = sim.start(name) + move.at(name);
    } else {
      others[name] = sim.start(name);
    }
  }
  EXPECT_LT(worst(sim.off_deg(goal)), kHoldDeg);
  EXPECT_LT(worst(sim.off_deg(others)), kHoldDeg);
}

TEST(MuJoCoSystem, StopsWhereItsCommandsStop)
{
  // a 1 rad turn of the base over 2 s, its commands stopping halfway (a cancelled move)
  Sim sim(sim_urdf());
  const double from = sim.start("base_yaw");
  for (int i = 1; i <= 100; ++i) {
    sim.tick({{"base_yaw", from + (1.0 * i / 200.0)}});
  }
  sim.hold(1.5);
  EXPECT_NEAR(deg(sim.position("base_yaw") - (from + 0.5)), 0.0, kHoldDeg);
}

TEST(MuJoCoSystem, MeetsTheTable)
{
  // URDF degrees inside the CAD's limits: the gripper pointing down some 35 mm through the table,
  // the rest of the arm clear of it, approached slowly - the jaws land on the table, and the wrist
  // stops short of its goal
  Sim sim(sim_urdf());
  const std::map<std::string, double> through{
    {"shoulder_pitch", rad(17.6)}, {"elbow_pitch", rad(138.4)}, {"wrist_pitch", rad(18.6)}};
  for (int i = 1; i <= 600; ++i) {
    std::map<std::string, double> now;
    for (const auto & [name, goal] : through) {
      now[name] = sim.start(name) + ((goal - sim.start(name)) * i / 600.0);
    }
    sim.tick(now);
  }
  sim.hold(2.0);
  EXPECT_GT(sim.off_deg(through).at("wrist_pitch"), 3.0) << "the wrist went through the table";
}

TEST(MuJoCoSystem, RefusesAJointWithoutAServo)
{
  const std::string urdf = sim_urdf();
  {  // the plugin loads and serves the arm's own block, so a refusal below is the plugin's own
    const hardware_interface::ResourceManager rm(
      urdf, std::make_shared<rclcpp::Clock>(), rclcpp::get_logger("test"), true);
    ASSERT_EQ(rm.command_interface_keys().size(), kArm.size());
  }
  // jaw_b commanded: it follows jaw_a by an equality and has no servo
  const std::string jaw_b = R"(<joint name="jaw_b">
        <command_interface name="position"/>
        <state_interface name="position"/>
        <state_interface name="velocity"/>
      </joint>
    </ros2_control>)";
  bool offered = true;
  try {
    const hardware_interface::ResourceManager rm(
      replaced(urdf, "</ros2_control>", jaw_b), std::make_shared<rclcpp::Clock>(),
      rclcpp::get_logger("test"), true);
    offered = !rm.command_interface_keys().empty();
  } catch (const std::exception &) {
    offered = false;
  }
  EXPECT_FALSE(offered);
}

TEST(MuJoCoSystem, RefusesAModelItCannotRead)
{
  const std::string urdf = sim_urdf();
  const auto at = urdf.find("arm.xml</param>");
  ASSERT_NE(at, std::string::npos);
  const auto start = urdf.rfind('>', at) + 1;
  bool offered = true;
  try {
    const hardware_interface::ResourceManager rm(
      urdf.substr(0, start) + "/no/such/arm.xml" + urdf.substr(at + 7),
      std::make_shared<rclcpp::Clock>(), rclcpp::get_logger("test"), true);
    offered = !rm.command_interface_keys().empty();
  } catch (const std::exception &) {
    offered = false;
  }
  EXPECT_FALSE(offered);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
