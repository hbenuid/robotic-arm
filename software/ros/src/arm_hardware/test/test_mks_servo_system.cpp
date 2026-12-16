// The real arm's plugin, loaded as the controller manager loads it - by name, from a robot
// description, through ros2_control's resource manager - and driven by hand: configure, activate,
// read, write, deactivate, cleanup. Its CANable is a pseudo-terminal; behind it, stand-in boards
// written here answer as the SERVO42D does (a move lands at once) and record every frame. No
// hardware: arm_driver's fake CANable plays the arm in time for the MoveIt test.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/resource_manager.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "mks_servo/protocol.hpp"
#include "mks_servo/slcan_bus.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

namespace
{

using mks_servo::Checksum;
using mks_servo::Frame;

// Boards 1 and 2 on a pseudo-terminal standing in for the CANable.
class Boards
{
public:
  Boards() : fd_(::posix_openpt(O_RDWR | O_NOCTTY))
  {
    if (fd_ < 0 || ::grantpt(fd_) != 0 || ::unlockpt(fd_) != 0) {
      throw std::runtime_error("no pseudo-terminal");
    }
    path_ = ::ptsname(fd_);
    thread_ = std::jthread([this](const std::stop_token & stop) { run(stop); });
  }
  ~Boards()
  {
    thread_.request_stop();
    thread_.join();
    ::close(fd_);
  }
  Boards(const Boards &) = delete;
  Boards & operator=(const Boards &) = delete;
  Boards(Boards &&) = delete;
  Boards & operator=(Boards &&) = delete;

  [[nodiscard]] const std::string & path() const { return path_; }

  void set_counts(std::uint16_t id, std::int64_t counts)
  {
    const std::scoped_lock lock(mutex_);
    counts_[id] = counts;
  }
  [[nodiscard]] std::int64_t counts(std::uint16_t id)
  {
    const std::scoped_lock lock(mutex_);
    return counts_[id];
  }
  void silence(std::uint16_t id)
  {
    const std::scoped_lock lock(mutex_);
    silent_.insert(id);
  }
  // the frames board `id` got with `code`, in order
  [[nodiscard]] std::vector<Frame> got(std::uint16_t id, std::uint8_t code)
  {
    const std::scoped_lock lock(mutex_);
    std::vector<Frame> out;
    std::ranges::copy_if(received_, std::back_inserter(out), [id, code](const Frame & f) {
      return f.id() == id && !f.data().empty() && f.data()[0] == code;
    });
    return out;
  }
  void forget()
  {
    const std::scoped_lock lock(mutex_);
    received_.clear();
  }

private:
  void run(const std::stop_token & stop)
  {
    std::string pending;
    std::array<char, 256> chunk{};
    while (!stop.stop_requested()) {
      pollfd ready{.fd = fd_, .events = POLLIN, .revents = 0};
      if (::poll(&ready, 1, 5) <= 0) {
        continue;
      }
      const auto n = ::read(fd_, chunk.data(), chunk.size());
      if (n <= 0) {
        continue;
      }
      pending.append(chunk.data(), static_cast<std::size_t>(n));
      for (auto end = pending.find('\r'); end != std::string::npos; end = pending.find('\r')) {
        const auto line = pending.substr(0, end);
        pending.erase(0, end + 1);
        answer(line);
      }
    }
  }

  void answer(const std::string & line)
  {
    const auto frame = mks_servo::slcan_frame(line);
    if (!frame) {
      reply_text("\r");  // C, S6, O: acknowledged
      return;
    }
    std::vector<std::uint8_t> out;
    {
      const std::scoped_lock lock(mutex_);
      received_.push_back(*frame);
      const auto id = frame->id();
      const auto request = mks_servo::parse(*frame, id, Checksum::Sum8);
      if (!request || silent_.contains(id)) {
        return;
      }
      const auto d = request->data();
      const auto code = d[0];
      if (code == mks_servo::code::kReadEncoder) {
        out = {code};
        const auto value = counts_[id];
        for (int shift = 40; shift >= 0; shift -= 8) {
          out.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFF));
        }
      } else if (code == mks_servo::code::kMoveToAxis && d.size() == 7) {
        auto position = static_cast<std::int32_t>((d[4] << 16U) | (d[5] << 8U) | d[6]);
        if ((position & 0x800000) != 0) {
          position -= 0x1000000;
        }
        counts_[id] = position;  // a move lands at once
        out = {code, 1};
      } else {
        out = {code, 1};  // enable, the heartbeat, the stop: done
      }
    }
    reply_text(mks_servo::slcan_text(mks_servo::command(frame->id(), out, Checksum::Sum8)) + "\r");
  }

  void reply_text(const std::string & text) const
  {
    if (::write(fd_, text.data(), text.size()) < 0) {
      return;  // the test then sees no reply
    }
  }

  int fd_;
  std::string path_;
  std::mutex mutex_;
  std::map<std::uint16_t, std::int64_t> counts_;
  std::set<std::uint16_t> silent_;
  std::vector<Frame> received_;
  std::jthread thread_;
};

// joint1 on board 1: 1000 counts a radian, 500 at the URDF's 0, homed where it reads 1500 (1 rad);
// joint2 on board 2, reversed: -2000 a radian, 0 at 0, homed at -1000 (0.5 rad); joint3 read only.
std::string urdf(const std::string & port, const std::string & last_counts_file)
{
  return std::string(ros2_control_test_assets::urdf_head) + R"(
  <ros2_control name="arm" type="system">
    <hardware>
      <plugin>arm_hardware/MksServoSystem</plugin>
      <param name="port">)" +
         port + R"(</param>
      <param name="heartbeat_ms">250</param>
      <param name="match_counts">40</param>
      <param name="last_counts_file">)" +
         last_counts_file + R"(</param>
    </hardware>
    <joint name="joint1">
      <param name="can_id">1</param>
      <param name="counts_per_rad">1000</param>
      <param name="counts_at_zero">500</param>
      <param name="expect_counts">1500</param>
      <param name="max_rpm">100</param>
      <param name="acc">2</param>
      <command_interface name="position"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="joint2">
      <param name="can_id">2</param>
      <param name="counts_per_rad">-2000</param>
      <param name="counts_at_zero">0</param>
      <param name="expect_counts">-1000</param>
      <param name="max_rpm">50</param>
      <param name="acc">0</param>
      <command_interface name="position"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="joint3">
      <state_interface name="position"><param name="initial_value">0.01</param></state_interface>
    </joint>
  </ros2_control>)" +
         std::string(ros2_control_test_assets::urdf_tail);
}

rclcpp_lifecycle::State state_of(std::uint8_t id, const char * label) { return {id, label}; }
const auto kInactive = state_of(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive");
const auto kActive = state_of(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
const auto kUnconfigured =
  state_of(lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, "unconfigured");

class MksServoSystemTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    boards_.set_counts(1, 1500);  // homed, resting where the record left them
    boards_.set_counts(2, -1000);
    file_ = std::filesystem::temp_directory_path() /
            ("mks_servo_system_" + std::to_string(::getpid()) + ".txt");
    std::filesystem::remove(file_);
  }
  void TearDown() override { std::filesystem::remove(file_); }

  std::unique_ptr<hardware_interface::ResourceManager> load()
  {
    return std::make_unique<hardware_interface::ResourceManager>(
      urdf(boards_.path(), file_.string()), clock_, logger_, false);
  }
  static bool to(hardware_interface::ResourceManager & rm, rclcpp_lifecycle::State state)
  {
    return rm.set_component_state("arm", state) == hardware_interface::return_type::OK;
  }
  bool read(hardware_interface::ResourceManager & rm)
  {
    return rm.read(clock_->now(), tick_).result == hardware_interface::return_type::OK;
  }
  bool write(hardware_interface::ResourceManager & rm)
  {
    return rm.write(clock_->now(), tick_).result == hardware_interface::return_type::OK;
  }
  static double state(hardware_interface::ResourceManager & rm, const std::string & name)
  {
    auto loaned = rm.claim_state_interface(name);
    return loaned.get_optional<double>().value_or(-99.0);
  }
  static void command(
    hardware_interface::ResourceManager & rm, const std::string & name, double value)
  {
    auto loaned = rm.claim_command_interface(name);
    ASSERT_TRUE(loaned.set_value(value));
  }
  static std::int32_t target(const Frame & f)  // an F5 frame's position
  {
    const auto d = f.data();
    auto position = static_cast<std::int32_t>((d[4] << 16U) | (d[5] << 8U) | d[6]);
    return (position & 0x800000) != 0 ? position - 0x1000000 : position;
  }
  static int speed(const Frame & f) { return (f.data()[1] << 8U) | f.data()[2]; }

  Boards & boards() { return boards_; }
  [[nodiscard]] const std::filesystem::path & file() const { return file_; }

private:
  Boards boards_;
  std::filesystem::path file_;
  rclcpp::Clock::SharedPtr clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  rclcpp::Logger logger_ = rclcpp::get_logger("test_mks_servo_system");
  const rclcpp::Duration tick_ = rclcpp::Duration::from_seconds(0.02);
};

}  // namespace

TEST_F(MksServoSystemTest, ConfiguresWhenTheHomingHoldsAndReportsWhereEachJointIs)
{
  auto rm = load();
  ASSERT_TRUE(to(*rm, kInactive));
  EXPECT_NEAR(state(*rm, "joint1/position"), 1.0, 1e-9);               // (1500 - 500) / 1000
  EXPECT_NEAR(state(*rm, "joint2/position"), 0.5, 1e-9);               // (-1000 - 0) / -2000
  EXPECT_DOUBLE_EQ(state(*rm, "joint3/position"), 0.01);               // no board: where it starts
  EXPECT_TRUE(boards().got(1, mks_servo::code::kMoveToAxis).empty());  // configuring moves nothing
}

TEST_F(MksServoSystemTest, RefusesAnEncoderOffWhereTheHomingLeftIt)
{
  boards().set_counts(2, -1000 + 41);  // one count past the 40 a holding board stays within
  auto rm = load();
  EXPECT_FALSE(to(*rm, kInactive));
  boards().set_counts(2, -1000 + 40);
  auto again = load();
  EXPECT_TRUE(to(*again, kInactive));
}

TEST_F(MksServoSystemTest, RefusesABoardThatDoesNotAnswer)
{
  boards().silence(2);
  auto rm = load();
  EXPECT_FALSE(to(*rm, kInactive));
}

TEST_F(MksServoSystemTest, RefusesAnAdapterAnotherProgramHolds)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): POSIX open() is variadic
  const int fd = ::open(boards().path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  ASSERT_EQ(::flock(fd, LOCK_EX | LOCK_NB), 0);  // the dashboard's lock
  auto rm = load();
  EXPECT_FALSE(to(*rm, kInactive));
  ::close(fd);
}

TEST_F(MksServoSystemTest, ActivatingTurnsTheHeartbeatOnAndEnablesEveryBoardMovingNothing)
{
  auto rm = load();
  ASSERT_TRUE(to(*rm, kInactive));
  ASSERT_TRUE(to(*rm, kActive));
  for (const std::uint16_t id : {1, 2}) {
    const auto beat = boards().got(id, mks_servo::code::kSetHeartbeat);
    ASSERT_EQ(beat.size(), 1U) << id;
    EXPECT_EQ(beat[0], mks_servo::set_heartbeat(id, Checksum::Sum8, 250));
    EXPECT_EQ(boards().got(id, mks_servo::code::kEnable).size(), 1U);
  }
  ASSERT_TRUE(read(*rm));
  ASSERT_TRUE(write(*rm));  // the commands start where the joints stand: no move goes out
  ASSERT_TRUE(read(*rm));   // its replies back: the boards have every frame sent before
  EXPECT_TRUE(boards().got(1, mks_servo::code::kMoveToAxis).empty());
  EXPECT_TRUE(boards().got(2, mks_servo::code::kMoveToAxis).empty());
}

TEST_F(MksServoSystemTest, WriteSendsEachNewTargetOnceAtTheSpeedThatReachesItNextTick)
{
  auto rm = load();
  ASSERT_TRUE(to(*rm, kInactive));
  ASSERT_TRUE(to(*rm, kActive));
  command(*rm, "joint1/position", 1.05);  // 50 counts on
  ASSERT_TRUE(write(*rm));
  ASSERT_TRUE(write(*rm));  // the same target again: not sent again
  ASSERT_TRUE(read(*rm));   // its replies back: the boards have every frame sent before
  const auto moves = boards().got(1, mks_servo::code::kMoveToAxis);
  ASSERT_EQ(moves.size(), 1U);
  EXPECT_EQ(target(moves[0]), 1550);
  // 50 counts in 20 ms: 50 / 16384 turns / 0.02 s * 60 = 9.2 RPM, rounded up
  EXPECT_EQ(speed(moves[0]), 10);
  EXPECT_EQ(moves[0].data()[3], 2);                        // the saved ramp
  EXPECT_NEAR(state(*rm, "joint1/position"), 1.05, 1e-9);  // read back from the board
  EXPECT_NEAR(state(*rm, "joint1/velocity"), 0.05 / 0.02, 1e-6);
}

TEST_F(MksServoSystemTest, NoMoveIsFasterThanTheSavedTopSpeed)
{
  auto rm = load();
  ASSERT_TRUE(to(*rm, kInactive));
  ASSERT_TRUE(to(*rm, kActive));
  command(*rm, "joint2/position", 0.4);  // 200 counts in a tick: 36.6 RPM, inside joint2's 50
  ASSERT_TRUE(write(*rm));
  command(*rm, "joint2/position", -0.5);  // 1800 counts in a tick: 330 RPM, held to 50
  ASSERT_TRUE(write(*rm));
  ASSERT_TRUE(read(*rm));  // its replies back: the boards have every frame sent before
  const auto moves = boards().got(2, mks_servo::code::kMoveToAxis);
  ASSERT_EQ(moves.size(), 2U);
  EXPECT_EQ(target(moves[0]), -800);
  EXPECT_EQ(speed(moves[0]), 37);
  EXPECT_EQ(target(moves[1]), 1000);
  EXPECT_EQ(speed(moves[1]), 50);
  EXPECT_EQ(moves[1].data()[3], 0);
}

TEST_F(MksServoSystemTest, DeactivatingStopsEveryBoardAndTurnsTheHeartbeatOff)
{
  auto rm = load();
  ASSERT_TRUE(to(*rm, kInactive));
  ASSERT_TRUE(to(*rm, kActive));
  boards().forget();
  ASSERT_TRUE(to(*rm, kInactive));
  for (const std::uint16_t id : {1, 2}) {
    EXPECT_EQ(boards().got(id, mks_servo::code::kEmergencyStop).size(), 1U) << id;
    const auto beat = boards().got(id, mks_servo::code::kSetHeartbeat);
    ASSERT_EQ(beat.size(), 1U);
    EXPECT_EQ(beat[0], mks_servo::set_heartbeat(id, Checksum::Sum8, 0));
  }
  command(*rm, "joint1/position", 1.2);  // a stopped arm takes no new target
  ASSERT_TRUE(write(*rm));
  ASSERT_TRUE(read(*rm));  // its replies back: the boards have every frame sent before
  EXPECT_TRUE(boards().got(1, mks_servo::code::kMoveToAxis).empty());
}

TEST_F(MksServoSystemTest, CleanupWritesTheLastReadingsAndLetsTheAdapterGo)
{
  auto rm = load();
  ASSERT_TRUE(to(*rm, kInactive));
  ASSERT_TRUE(to(*rm, kActive));
  command(*rm, "joint1/position", 1.05);
  ASSERT_TRUE(write(*rm));
  ASSERT_TRUE(to(*rm, kInactive));
  ASSERT_TRUE(to(*rm, kUnconfigured));
  const std::ifstream in(file());
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_EQ(text.str(), "joint1 1550\njoint2 -1000\n");
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): POSIX open() is variadic
  const int fd = ::open(boards().path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  EXPECT_EQ(::flock(fd, LOCK_EX | LOCK_NB), 0);  // free for the dashboard
  ::close(fd);
}

TEST_F(MksServoSystemTest, ABoardThatStopsAnsweringStopsTheArm)
{
  auto rm = load();
  ASSERT_TRUE(to(*rm, kInactive));
  ASSERT_TRUE(to(*rm, kActive));
  boards().silence(2);
  EXPECT_TRUE(read(*rm));  // a missed reply is no stop: the board may answer next tick
  const auto start = std::chrono::steady_clock::now();
  bool ok = true;
  while (ok && std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
    ok = read(*rm);
  }
  EXPECT_FALSE(ok);
  // silent for the heartbeat's 250 ms, as long as the board itself would wait, then gone
  EXPECT_GE(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(200));
  EXPECT_FALSE(
    boards().got(1, mks_servo::code::kEmergencyStop).empty());  // the other board stopped
}

TEST_F(MksServoSystemTest, DroppedWhileLiveItStopsTheBoardsFirst)
{
  {
    auto rm = load();
    ASSERT_TRUE(to(*rm, kInactive));
    ASSERT_TRUE(to(*rm, kActive));
    boards().forget();
  }  // the control node ending without deactivating: the plugin goes with the resource manager
  EXPECT_EQ(boards().got(1, mks_servo::code::kEmergencyStop).size(), 1U);
  EXPECT_EQ(boards().got(2, mks_servo::code::kEmergencyStop).size(), 1U);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
