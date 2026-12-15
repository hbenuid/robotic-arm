// The echo hardware, loaded as the controller manager loads it: ros2_control's resource manager
// reads a robot description, finds the plugin its ros2_control block names through pluginlib, and
// drives it - here, by hand, one read() at a time. The block has the shape arm.ros2_control.xacro
// writes, on ros2_control's own test robot.

#include <gtest/gtest.h>

#include <algorithm>
#include <exception>
#include <string>
#include <vector>

#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

namespace
{

// joint1 and joint2 commanded by position, reporting position and velocity (the arm's joints);
// joint3 read only (a jaw's). `joint2_states` replaces joint2's state interfaces.
std::string urdf(
  const std::string & joint2_states =
    R"(<state_interface name="position"><param name="initial_value">-1.0</param></state_interface>
                      <state_interface name="velocity"/>)")
{
  return std::string(ros2_control_test_assets::urdf_head) + R"(
  <ros2_control name="arm" type="system">
    <hardware><plugin>arm_hardware/EchoSystem</plugin></hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.5</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      )" +
         joint2_states + R"(
    </joint>
    <joint name="joint3">
      <state_interface name="position"><param name="initial_value">0.01</param></state_interface>
    </joint>
  </ros2_control>)" +
         std::string(ros2_control_test_assets::urdf_tail);
}

class EchoSystemTest : public ::testing::Test
{
protected:
  rclcpp::Clock::SharedPtr clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  rclcpp::Logger logger_ = rclcpp::get_logger("test_echo_system");
  const rclcpp::Duration tick_ = rclcpp::Duration::from_seconds(0.01);
};

double state(hardware_interface::ResourceManager & rm, const std::string & name)
{
  auto loaned = rm.claim_state_interface(name);
  const auto value = loaned.get_optional<double>();
  EXPECT_TRUE(value.has_value()) << name;
  return value.value_or(0.0);
}

std::vector<std::string> sorted(std::vector<std::string> keys)
{
  std::ranges::sort(keys);
  return keys;
}

}  // namespace

TEST_F(EchoSystemTest, OffersTheBlocksInterfacesFromTheirStartValues)
{
  hardware_interface::ResourceManager rm(urdf(), clock_, logger_, true);
  EXPECT_EQ(
    sorted(rm.command_interface_keys()),
    (std::vector<std::string>{"joint1/position", "joint2/position"}));
  EXPECT_EQ(
    sorted(rm.state_interface_keys()), (std::vector<std::string>{
                                         "joint1/position", "joint1/velocity", "joint2/position",
                                         "joint2/velocity", "joint3/position"}));
  EXPECT_DOUBLE_EQ(state(rm, "joint1/position"), 0.5);
  EXPECT_DOUBLE_EQ(state(rm, "joint2/position"), -1.0);
  EXPECT_DOUBLE_EQ(state(rm, "joint3/position"), 0.01);
}

TEST_F(EchoSystemTest, EachCommandStartsWhereItsJointStands)
{
  hardware_interface::ResourceManager rm(urdf(), clock_, logger_, true);
  auto command = rm.claim_command_interface("joint1/position");
  EXPECT_DOUBLE_EQ(command.get_optional<double>().value_or(0.0), 0.5);
  rm.read(clock_->now(), tick_);  // a controller that sends nothing moves nothing
  EXPECT_DOUBLE_EQ(state(rm, "joint1/position"), 0.5);
  EXPECT_DOUBLE_EQ(state(rm, "joint1/velocity"), 0.0);
}

TEST_F(EchoSystemTest, ReadReportsTheLastCommandAndTheSpeedThatTook)
{
  hardware_interface::ResourceManager rm(urdf(), clock_, logger_, true);
  {
    auto command = rm.claim_command_interface("joint1/position");
    ASSERT_TRUE(command.set_value(0.8));
  }
  rm.read(clock_->now(), tick_);
  EXPECT_DOUBLE_EQ(state(rm, "joint1/position"), 0.8);
  EXPECT_NEAR(state(rm, "joint1/velocity"), (0.8 - 0.5) / 0.01, 1e-9);
  EXPECT_DOUBLE_EQ(state(rm, "joint2/position"), -1.0);  // not commanded: where it started
  rm.read(clock_->now(), tick_);                         // the same command again: there, and still
  EXPECT_DOUBLE_EQ(state(rm, "joint1/position"), 0.8);
  EXPECT_DOUBLE_EQ(state(rm, "joint1/velocity"), 0.0);
}

TEST_F(EchoSystemTest, AJointWithNoCommandHoldsItsStart)
{
  hardware_interface::ResourceManager rm(urdf(), clock_, logger_, true);
  for (int i = 0; i < 3; ++i) {
    rm.read(clock_->now(), tick_);
  }
  EXPECT_DOUBLE_EQ(state(rm, "joint3/position"), 0.01);
}

TEST_F(EchoSystemTest, RefusesAJointItCannotServe)
{
  {  // the plugin loads and serves the block as it should, so a refusal below is the plugin's own
    const hardware_interface::ResourceManager rm(urdf(), clock_, logger_, true);
    ASSERT_FALSE(rm.command_interface_keys().empty());
  }
  // joint2 commanded by position but reporting no velocity: on_init refuses, so nothing of the
  // block is offered
  bool offered = true;
  try {
    const hardware_interface::ResourceManager rm(
      urdf(R"(<state_interface name="position"/>)"), clock_, logger_, true);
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
