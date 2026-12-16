// A CAN bus as mks_servo sees one: frames out, frames in. SlcanBus is the CANable's; the tests
// stand in a bus of their own.

#pragma once

#include <chrono>
#include <optional>

#include "mks_servo/protocol.hpp"

namespace mks_servo
{

class Bus
{
public:
  Bus() = default;
  virtual ~Bus() = default;
  Bus(const Bus &) = delete;
  Bus & operator=(const Bus &) = delete;
  Bus(Bus &&) = delete;
  Bus & operator=(Bus &&) = delete;

  // Puts `frame` on the bus; throws std::runtime_error when the bus is gone.
  virtual void send(const Frame & frame) = 0;
  // The next frame off the bus, or none after `timeout`.
  virtual std::optional<Frame> receive(std::chrono::milliseconds timeout) = 0;
};

}  // namespace mks_servo
