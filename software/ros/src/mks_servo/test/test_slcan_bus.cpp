// SlcanBus on a pseudo-terminal standing in for the CANable: the test holds the far end, reads
// what the bus writes and writes what a CANable would answer. Its opening sequence, a frame as
// slcan text, frames read back past acknowledgements and noise, silence, and the adapter taken
// for one program alone. Then slcan's text alone.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/file.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <string_view>

#include "mks_servo/protocol.hpp"
#include "mks_servo/slcan_bus.hpp"

namespace
{

using mks_servo::Checksum;
using mks_servo::Frame;
using mks_servo::SlcanBus;

// A pseudo-terminal: the test's end (`fd`) and the device path the bus opens.
class Pty
{
public:
  Pty() : fd_(::posix_openpt(O_RDWR | O_NOCTTY))
  {
    if (fd_ < 0 || ::grantpt(fd_) != 0 || ::unlockpt(fd_) != 0) {
      throw std::runtime_error("no pseudo-terminal");
    }
    path_ = ::ptsname(fd_);
  }
  ~Pty() { ::close(fd_); }
  Pty(const Pty &) = delete;
  Pty & operator=(const Pty &) = delete;
  Pty(Pty &&) = delete;
  Pty & operator=(Pty &&) = delete;

  [[nodiscard]] const std::string & path() const { return path_; }

  // What the bus wrote, read until nothing more comes for `quiet`.
  [[nodiscard]] std::string take(
    std::chrono::milliseconds quiet = std::chrono::milliseconds(100)) const
  {
    std::string out;
    std::array<char, 256> chunk{};
    pollfd ready{.fd = fd_, .events = POLLIN, .revents = 0};
    while (::poll(&ready, 1, static_cast<int>(quiet.count())) > 0) {
      const auto n = ::read(fd_, chunk.data(), chunk.size());
      if (n <= 0) {
        break;
      }
      out.append(chunk.data(), static_cast<std::size_t>(n));
    }
    return out;
  }

  void give(std::string_view text) const
  {
    ASSERT_EQ(::write(fd_, text.data(), text.size()), static_cast<ssize_t>(text.size()));
  }

private:
  int fd_;
  std::string path_;
};

}  // namespace

TEST(SlcanBus, OpensTheChannelAt500kbits)
{
  const Pty pty;
  const SlcanBus bus(pty.path());
  EXPECT_EQ(pty.take(), "C\rS6\rO\r");
}

TEST(SlcanBus, SendsAFrameAsSlcanText)
{
  const Pty pty;
  SlcanBus bus(pty.path());
  ASSERT_EQ(pty.take(), "C\rS6\rO\r");
  bus.send(mks_servo::read_encoder(1, Checksum::Sum8));
  EXPECT_EQ(pty.take(), "t00123132\r");  // id 001, 2 bytes: 31 and its check byte 32
  bus.send(mks_servo::move_to_axis(0x7FF, Checksum::Sum8, -12345, 3000, 255));
  EXPECT_EQ(pty.take(), "t7FF8F50BB8FFFFCFC74B\r");
}

TEST(SlcanBus, ReceivesFramesPastAcknowledgementsAndNoise)
{
  const Pty pty;
  SlcanBus bus(pty.path());
  ASSERT_EQ(pty.take(), "C\rS6\rO\r");
  const auto frame = mks_servo::command(
    2, std::array<std::uint8_t, 7>{0x31, 0, 0, 0, 0, 0x12, 0x34}, Checksum::Sum8);
  // an acknowledgement, an extended frame, noise, an error (BEL, no "\r" after it), then the frame
  pty.give("z\rT123456781AA\rnoise\r\a" + mks_servo::slcan_text(frame) + "\r");
  EXPECT_EQ(bus.receive(std::chrono::milliseconds(500)), frame);
}

TEST(SlcanBus, SilenceIsNoneAfterTheTimeout)
{
  const Pty pty;
  SlcanBus bus(pty.path());
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(bus.receive(std::chrono::milliseconds(60)).has_value());
  EXPECT_GE(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(50));
}

TEST(SlcanBus, IsTakenForOneProgramAlone)
{
  const Pty pty;
  {
    const SlcanBus first(pty.path());
    try {
      const SlcanBus second(pty.path());
      FAIL() << "a second bus took the adapter";
    } catch (const std::runtime_error & e) {
      EXPECT_NE(std::string(e.what()).find("in use by another program"), std::string::npos)
        << e.what();
    }
  }
  EXPECT_NO_THROW(const SlcanBus again(pty.path()));  // let go when the first closed
}

TEST(SlcanBus, IsKeptOutByTheDashboardsLock)
{
  // robotic_arm takes the adapter the same way (can_interface.take_adapter: flock(2)), so neither
  // program opens it while the other has it
  const Pty pty;
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): POSIX open() is variadic
  const int fd = ::open(pty.path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  ASSERT_GE(fd, 0);
  ASSERT_EQ(::flock(fd, LOCK_EX | LOCK_NB), 0);
  EXPECT_THROW(SlcanBus(pty.path()), std::runtime_error);
  EXPECT_EQ(pty.take(), "");  // refused before a byte: its "C" would close the dashboard's channel
  ::close(fd);
  EXPECT_NO_THROW(const SlcanBus bus(pty.path()));
}

TEST(SlcanBus, SaysWhyItCannotOpen)
{
  try {
    const SlcanBus bus("/dev/no-such-canable");
    FAIL() << "opened a device that does not exist";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("/dev/no-such-canable"), std::string::npos) << e.what();
  }
  const Pty pty;
  EXPECT_THROW(SlcanBus(pty.path(), 300'000), std::runtime_error);  // no such slcan bitrate
}

TEST(SlcanText, ReadsOnlyWholeStandardDataFrames)
{
  const auto frame = mks_servo::read_status(0x123, Checksum::Sum8);
  EXPECT_EQ(mks_servo::slcan_frame(mks_servo::slcan_text(frame)), frame);
  // a timestamp after the bytes is passed over
  EXPECT_EQ(
    mks_servo::slcan_frame("t12320011ABCD"), Frame(0x123, std::array<std::uint8_t, 2>{0x00, 0x11}));
  EXPECT_FALSE(mks_servo::slcan_frame("t12").has_value());         // cut short
  EXPECT_FALSE(mks_servo::slcan_frame("t1239").has_value());       // 9 bytes
  EXPECT_FALSE(mks_servo::slcan_frame("t1232F").has_value());      // bytes missing
  EXPECT_FALSE(mks_servo::slcan_frame("tXYZ0").has_value());       // not hex
  EXPECT_FALSE(mks_servo::slcan_frame("T123456780").has_value());  // extended: not the boards'
}
