// One SERVO42D board on a bus: a command sent, its reply waited for and judged as robotic_arm's
// MotorDriver judges it. One request at a time: the frames that come while it waits and are not
// its reply are dropped (the real arm's plugin, step 4.5, sends to all six boards first and
// collects their replies after).

#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "mks_servo/bus.hpp"
#include "mks_servo/protocol.hpp"

namespace mks_servo
{

inline constexpr std::chrono::milliseconds kReplyTimeout{1000};  // robotic_arm's REPLY_TIMEOUT_S

class Board
{
public:
  // Board `id` on `bus` (which must outlive it), its checks made the `method` way.
  Board(Bus & bus, std::uint16_t id, Checksum method = Checksum::Sum8);

  [[nodiscard]] std::uint16_t id() const { return id_; }
  [[nodiscard]] Checksum method() const { return method_; }

  // Sends `frame` (one of protocol.hpp's, to this board) and returns this board's reply with the
  // same code, or none after `timeout`.
  std::optional<Reply> request(const Frame & frame, std::chrono::milliseconds timeout);

  // Reads: none when no checked reply comes.
  std::optional<std::int64_t> read_encoder(std::chrono::milliseconds timeout = kReplyTimeout);
  std::optional<std::uint8_t> read_status(std::chrono::milliseconds timeout = kReplyTimeout);
  std::optional<bool> read_enabled(std::chrono::milliseconds timeout = kReplyTimeout);
  std::optional<Version> read_version(std::chrono::milliseconds timeout = kReplyTimeout);

  // Commands: whether the board confirmed. A move counts when it answers 1 (started) or 2
  // (complete); the others when it answers 1.
  bool move_to_axis(
    std::int32_t position, int speed, int acc, std::chrono::milliseconds timeout = kReplyTimeout);
  bool enable(bool on, std::chrono::milliseconds timeout = kReplyTimeout);
  bool emergency_stop(bool priority, std::chrono::milliseconds timeout = kReplyTimeout);
  bool set_heartbeat(std::uint32_t period_ms, std::chrono::milliseconds timeout = kReplyTimeout);

private:
  std::optional<std::uint8_t> status_of(const Frame & frame, std::chrono::milliseconds timeout);

  Bus * bus_;  // never null: the constructor's reference
  std::uint16_t id_;
  Checksum method_;
};

}  // namespace mks_servo
