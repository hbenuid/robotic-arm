#include "mks_servo/protocol.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>

namespace mks_servo
{

namespace
{

void check_range(const char * name, std::int64_t value, std::int64_t lo, std::int64_t hi)
{
  if (value < lo || value > hi) {
    throw std::out_of_range(
      std::string(name) + " " + std::to_string(value) + " outside " + std::to_string(lo) + ".." +
      std::to_string(hi));
  }
}

std::uint8_t byte(std::int64_t value, int shift)
{
  return static_cast<std::uint8_t>((value >> shift) & 0xFF);
}

}  // namespace

Frame::Frame(std::uint16_t id, std::span<const std::uint8_t> data) : id_(id), size_(data.size())
{
  if (data.size() > bytes_.size()) {
    throw std::length_error("a CAN frame holds 8 bytes, not " + std::to_string(data.size()));
  }
  std::ranges::copy(data, bytes_.begin());
}

bool Frame::operator==(const Frame & other) const
{
  return id_ == other.id_ && std::ranges::equal(data(), other.data());
}

Reply::Reply(std::uint16_t id, std::span<const std::uint8_t> data) : id_(id), size_(data.size())
{
  if (data.empty() || data.size() > bytes_.size()) {
    throw std::length_error("a reply is 1-7 bytes, not " + std::to_string(data.size()));
  }
  std::ranges::copy(data, bytes_.begin());
}

std::optional<std::uint8_t> Reply::status() const
{
  return size_ > 1 ? std::optional<std::uint8_t>(bytes_[1]) : std::nullopt;
}

std::uint8_t checksum(std::uint16_t id, std::span<const std::uint8_t> data, Checksum method)
{
  if (method == Checksum::Fixed) {
    return kFixedCheck;
  }
  unsigned sum = id;
  for (const auto value : data) {
    sum += value;
  }
  return static_cast<std::uint8_t>(sum & 0xFFU);
}

Frame command(std::uint16_t id, std::span<const std::uint8_t> body, Checksum method)
{
  check_range("CAN id", id, 1, kMaxId);
  if (body.empty() || body.size() > 7) {
    throw std::out_of_range(
      "an MKS command is 1-7 bytes before its checksum, got " + std::to_string(body.size()));
  }
  std::array<std::uint8_t, 8> bytes{};
  std::ranges::copy(body, bytes.begin());
  bytes.at(body.size()) = checksum(id, body, method);
  return {id, std::span(bytes).first(body.size() + 1)};
}

Frame move_to_axis(std::uint16_t id, Checksum method, std::int32_t position, int speed, int acc)
{
  check_range("speed", speed, 0, kMaxSpeedRpm);
  check_range("acc", acc, 0, kMaxAcc);
  check_range("position", position, -kInt24Max, kInt24Max);
  const std::array<std::uint8_t, 7> body{
    code::kMoveToAxis,  byte(speed, 8),    byte(speed, 0),   static_cast<std::uint8_t>(acc),
    byte(position, 16), byte(position, 8), byte(position, 0)};
  return command(id, body, method);
}

Frame read_encoder(std::uint16_t id, Checksum method)
{
  return command(id, std::array{code::kReadEncoder}, method);
}

Frame read_status(std::uint16_t id, Checksum method)
{
  return command(id, std::array{code::kReadStatus}, method);
}

Frame read_enabled(std::uint16_t id, Checksum method)
{
  return command(id, std::array{code::kReadEnabled}, method);
}

Frame read_version(std::uint16_t id, Checksum method)
{
  return command(id, std::array{code::kReadVersion}, method);
}

Frame enable(std::uint16_t id, Checksum method, bool on)
{
  return command(id, std::array{code::kEnable, static_cast<std::uint8_t>(on ? 1 : 0)}, method);
}

Frame emergency_stop(std::uint16_t id, Checksum method, bool priority)
{
  // V1.0.9's 01 byte: "shuts down immediately, regardless of current magnitude" (robotic_arm's
  // emergency_stop_request)
  if (priority) {
    return command(id, std::array<std::uint8_t, 2>{code::kEmergencyStop, 0x01}, method);
  }
  return command(id, std::array{code::kEmergencyStop}, method);
}

Frame set_heartbeat(std::uint16_t id, Checksum method, std::uint32_t period_ms)
{
  const std::array<std::uint8_t, 5> body{
    code::kSetHeartbeat, byte(period_ms, 24), byte(period_ms, 16), byte(period_ms, 8),
    byte(period_ms, 0)};
  return command(id, body, method);
}

std::optional<Reply> parse(const Frame & frame, std::uint16_t id, Checksum method)
{
  const auto data = frame.data();
  if (frame.id() != id || data.size() < 2) {
    return std::nullopt;
  }
  const auto body = data.first(data.size() - 1);
  if (data.back() != checksum(id, body, method)) {
    return std::nullopt;
  }
  return Reply(id, body);
}

std::optional<std::int64_t> encoder(const Reply & reply)
{
  if (reply.data().size() < 7) {
    return std::nullopt;
  }
  std::int64_t value = 0;
  for (const auto b : reply.data().subspan(1, 6)) {
    value = (value << 8) | b;
  }
  if ((value & (std::int64_t{1} << 47)) != 0) {  // int48's sign
    value -= std::int64_t{1} << 48;
  }
  return value;
}

std::optional<Version> version(const Reply & reply)
{
  // The boards measured send three firmware bytes, and the boot byte only from V1.0.9:
  // V1.0.6 answers 40 12 01 00 06, V1.0.9 40 12 01 00 09 20 (robotic_arm's decode_version)
  const auto d = reply.data();
  if (d.size() < 3) {
    return std::nullopt;
  }
  Version out;
  out.calibrated = (d[1] >> 4) != 0;
  out.hardware = d[1] & 0x0F;
  for (std::size_t i = 0; i < out.firmware.size() && 2 + i < d.size(); ++i) {
    out.firmware.at(i) = d[2 + i];
  }
  if (d.size() > 5) {
    out.bootloader = d[5];
  }
  return out;
}

}  // namespace mks_servo
