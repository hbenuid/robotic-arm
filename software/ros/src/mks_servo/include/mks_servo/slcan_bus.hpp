// The CANable on its slcan firmware, as both of the user's machines drive it (the user's choice,
// software/ros/plan.md step 4.4): a USB serial port that speaks CAN as lines of text - "t", the
// 3-digit hex id, the length, the bytes in hex, "\r" - opened with "C" (close), "S6" (500 kbit/s)
// and "O" (open), as python-can's slcan does for robotic_arm. POSIX serial, so the Mac and Linux
// alike; socketcan can join later behind the same Bus.
//
// The adapter is taken for this program alone (flock), as robotic_arm takes it: the dashboard and
// ROS can never both hold it, and the second to try is told which is in the way.

#pragma once

#include <chrono>
#include <optional>
#include <string>
#include <string_view>

#include "mks_servo/bus.hpp"
#include "mks_servo/protocol.hpp"

namespace mks_servo
{

class SlcanBus final : public Bus
{
public:
  // Opens the serial device `path` (macOS: /dev/cu.usbmodem..., Linux: /dev/ttyACM0), takes it,
  // sets `bitrate` and opens the channel. Throws std::runtime_error saying why not: no such
  // device, in use by another program, or a bitrate slcan does not have.
  explicit SlcanBus(const std::string & path, int bitrate = 500'000);
  // Closes the channel and lets the device go.
  ~SlcanBus() override;
  SlcanBus(const SlcanBus &) = delete;
  SlcanBus & operator=(const SlcanBus &) = delete;
  SlcanBus(SlcanBus &&) = delete;
  SlcanBus & operator=(SlcanBus &&) = delete;

  void send(const Frame & frame) override;
  std::optional<Frame> receive(std::chrono::milliseconds timeout) override;

private:
  void write(std::string_view text);

  char rate_;            // slcan's code for the bitrate: checked first, before the device opens
  int fd_;               // the device, taken
  std::string pending_;  // read, not yet a whole line
};

// A frame as slcan's text, without the "\r"; and slcan's text (one line, no "\r") as a frame, if
// it is a standard data frame ("t"): an extended frame, an acknowledgement or noise is none.
std::string slcan_text(const Frame & frame);
std::optional<Frame> slcan_frame(std::string_view line);

}  // namespace mks_servo
