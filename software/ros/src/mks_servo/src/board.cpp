#include "mks_servo/board.hpp"

#include <chrono>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

#include "mks_servo/protocol.hpp"

namespace mks_servo
{

Board::Board(Bus & bus, std::uint16_t id, Checksum method) : bus_(&bus), id_(id), method_(method)
{
  if (id == 0 || id > kMaxId) {  // 0 is the broadcast id, which no board answers (Part 5 note 1)
    throw std::out_of_range("a board's CAN id is 1-0x7FF, got " + std::to_string(id));
  }
}

std::optional<Reply> Board::request(const Frame & frame, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  if (frame.id() != id_ || frame.data().empty()) {
    throw std::invalid_argument("not a command to board " + std::to_string(id_));
  }
  const auto code = frame.data().front();
  bus_->send(frame);
  while (true) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (left.count() < 0) {
      return std::nullopt;
    }
    const auto received = bus_->receive(left);
    if (!received) {
      return std::nullopt;
    }
    const auto reply = parse(*received, id_, method_);
    if (reply && reply->code() == code) {
      return reply;
    }
  }
}

std::optional<std::uint8_t> Board::status_of(const Frame & frame, std::chrono::milliseconds timeout)
{
  const auto reply = request(frame, timeout);
  return reply ? reply->status() : std::nullopt;
}

std::optional<std::int64_t> Board::read_encoder(std::chrono::milliseconds timeout)
{
  const auto reply = request(mks_servo::read_encoder(id_, method_), timeout);
  return reply ? encoder(*reply) : std::nullopt;
}

std::optional<std::uint8_t> Board::read_status(std::chrono::milliseconds timeout)
{
  return status_of(mks_servo::read_status(id_, method_), timeout);
}

std::optional<bool> Board::read_enabled(std::chrono::milliseconds timeout)
{
  const auto status = status_of(mks_servo::read_enabled(id_, method_), timeout);
  return status ? std::optional<bool>(*status == 1) : std::nullopt;
}

std::optional<Version> Board::read_version(std::chrono::milliseconds timeout)
{
  const auto reply = request(mks_servo::read_version(id_, method_), timeout);
  return reply ? version(*reply) : std::nullopt;
}

bool Board::move_to_axis(
  std::int32_t position, int speed, int acc, std::chrono::milliseconds timeout)
{
  const auto status =
    status_of(mks_servo::move_to_axis(id_, method_, position, speed, acc), timeout);
  return status == 1 || status == 2;
}

bool Board::enable(bool on, std::chrono::milliseconds timeout)
{
  return status_of(mks_servo::enable(id_, method_, on), timeout) == 1;
}

bool Board::emergency_stop(bool priority, std::chrono::milliseconds timeout)
{
  return status_of(mks_servo::emergency_stop(id_, method_, priority), timeout) == 1;
}

bool Board::set_heartbeat(std::uint32_t period_ms, std::chrono::milliseconds timeout)
{
  return status_of(mks_servo::set_heartbeat(id_, method_, period_ms), timeout) == 1;
}

}  // namespace mks_servo
