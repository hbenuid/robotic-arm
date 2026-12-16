// The MKS SERVO42D/57D CAN protocol's frames, byte for byte as robotic_arm's motor_driver.py
// builds and reads them (the MKS SERVO42D/57D CAN manual V1.0.9, its section numbers below;
// software/control/docs/mks_can_protocol.md): plain functions, no bus, no ROS. Only what ROS
// drives the arm with (the user's choice, software/ros/plan.md step 4.4): moving to a position,
// reading the encoder, the status, the enable and the version, enabling, the emergency stop and the
// heartbeat - no homing, zeroing, calibration or board settings, which stay the dashboard's.
//
// A command is its code and arguments (big-endian), then a check byte: the CAN id plus every byte
// before it, mod 256 (Sum8, the factory default), or always 0x6B (Fixed).

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace mks_servo
{

inline constexpr std::uint16_t kMaxId = 0x7FF;        // standard CAN: 11-bit ids
inline constexpr int kMaxSpeedRpm = 3000;             // 9.1
inline constexpr int kMaxAcc = 255;                   // 9.1: 0 = no ramp, straight to the speed
inline constexpr std::int32_t kInt24Max = 8'388'607;  // 11.4: the axis coordinate's range, +/-
inline constexpr std::uint8_t kFixedCheck = 0x6B;     // Part 4 / 5.2.13

enum class Checksum : std::uint8_t {
  Sum8 = 0,   // (CAN id + every byte before it) & 0xFF
  Fixed = 1,  // always 0x6B
};

namespace code
{
inline constexpr std::uint8_t kReadEncoder = 0x31;    // 5.1.2
inline constexpr std::uint8_t kReadEnabled = 0x3A;    // 5.1.7
inline constexpr std::uint8_t kReadVersion = 0x40;    // 5.1.11
inline constexpr std::uint8_t kSetHeartbeat = 0x98;   // 5.2.16
inline constexpr std::uint8_t kReadStatus = 0xF1;     // 9.2.1
inline constexpr std::uint8_t kEnable = 0xF3;         // 9.2.2
inline constexpr std::uint8_t kMoveToAxis = 0xF5;     // 11.4
inline constexpr std::uint8_t kEmergencyStop = 0xF7;  // 9.2.3
}  // namespace code

// A standard CAN frame: an 11-bit id and up to 8 data bytes. Held in place, no allocation: the
// real arm's plugin builds them in the control loop.
class Frame
{
public:
  Frame() = default;
  // Throws std::length_error for more than 8 bytes.
  Frame(std::uint16_t id, std::span<const std::uint8_t> data);

  [[nodiscard]] std::uint16_t id() const { return id_; }
  [[nodiscard]] std::span<const std::uint8_t> data() const
  {
    return std::span(bytes_).first(size_);
  }
  [[nodiscard]] bool operator==(const Frame & other) const;

private:
  std::uint16_t id_ = 0;
  std::array<std::uint8_t, 8> bytes_{};
  std::size_t size_ = 0;
};

// A board's checked reply: the frame without its check byte, its first byte the command's code.
class Reply
{
public:
  // Throws std::length_error for none or more than 7 bytes.
  Reply(std::uint16_t id, std::span<const std::uint8_t> data);

  [[nodiscard]] std::uint16_t id() const { return id_; }
  [[nodiscard]] std::span<const std::uint8_t> data() const
  {
    return std::span(bytes_).first(size_);
  }
  [[nodiscard]] std::uint8_t code() const { return bytes_[0]; }
  // The byte after the code - most commands' status - if the reply has one.
  [[nodiscard]] std::optional<std::uint8_t> status() const;

private:
  std::uint16_t id_;
  std::array<std::uint8_t, 7> bytes_{};
  std::size_t size_;
};

// 0x40's reply (5.1.11).
struct Version
{
  bool calibrated = false;
  std::uint8_t hardware = 0;               // 2 = S42D_CAN
  std::array<std::uint8_t, 3> firmware{};  // major, minor, patch
  std::optional<std::uint8_t> bootloader;  // not sent by V1.0.6
};

// The check byte for `data` (a command's code and arguments) sent to or from `id`.
std::uint8_t checksum(std::uint16_t id, std::span<const std::uint8_t> data, Checksum method);

// `body` (1-7 bytes: a code and its arguments) as a frame to `id`, its check byte appended. Throws
// std::out_of_range for an id past 0x7FF or a body of the wrong size.
Frame command(std::uint16_t id, std::span<const std::uint8_t> body, Checksum method);

// The commands, as frames to board `id`. Each throws std::out_of_range for an argument outside the
// manual's range, as robotic_arm raises ValueError.
Frame move_to_axis(std::uint16_t id, Checksum method, std::int32_t position, int speed, int acc);
Frame read_encoder(std::uint16_t id, Checksum method);
Frame read_status(std::uint16_t id, Checksum method);
Frame read_enabled(std::uint16_t id, Checksum method);
Frame read_version(std::uint16_t id, Checksum method);
Frame enable(std::uint16_t id, Checksum method, bool on);
Frame emergency_stop(std::uint16_t id, Checksum method, bool priority);
Frame set_heartbeat(std::uint16_t id, Checksum method, std::uint32_t period_ms);

// `frame` as board `id`'s reply, if it is one: none for another id, a frame too short, or a wrong
// check byte.
std::optional<Reply> parse(const Frame & frame, std::uint16_t id, Checksum method);

// 0x31's encoder value (int48, 0x4000 a motor turn), 0x40's version, if the reply holds them.
std::optional<std::int64_t> encoder(const Reply & reply);
std::optional<Version> version(const Reply & reply);

}  // namespace mks_servo
