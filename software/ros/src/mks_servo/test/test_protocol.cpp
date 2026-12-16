// mks_servo's frames against robotic_arm's, byte for byte: the golden frames
// scripts/make_golden_frames.py writes at build from robotic_arm's own request builders and
// checksum, and the replies with what robotic_arm decodes from them. Then what the protocol
// refuses, as robotic_arm raises ValueError.

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "mks_servo/protocol.hpp"

namespace
{

using mks_servo::Checksum;
using mks_servo::Frame;

struct Case
{
  std::string command;
  std::uint16_t id = 0;
  Checksum method = Checksum::Sum8;
  std::vector<std::int64_t> args;
  std::string hex;  // robotic_arm's frame bytes
};

std::vector<Case> golden()
{
  std::ifstream file(GOLDEN_FRAMES);
  std::vector<Case> cases;
  for (std::string line; std::getline(file, line);) {
    std::istringstream words(line);
    Case c;
    std::string method;
    words >> c.command >> c.id >> method;
    c.method = method == "fixed" ? Checksum::Fixed : Checksum::Sum8;
    for (std::string word; words >> word && word != "|";) {
      c.args.push_back(std::stoll(word));
    }
    words >> c.hex;
    cases.push_back(c);
  }
  return cases;
}

std::string hex(const Frame & frame)
{
  std::ostringstream out;
  for (const auto value : frame.data()) {
    out << std::hex << (value >> 4U) << (value & 0xFU);
  }
  return out.str();
}

Frame from_hex(std::uint16_t id, const std::string & text)
{
  std::vector<std::uint8_t> bytes;
  for (std::size_t i = 0; i + 1 < text.size(); i += 2) {
    bytes.push_back(static_cast<std::uint8_t>(std::stoul(text.substr(i, 2), nullptr, 16)));
  }
  return {id, bytes};
}

Frame make(const Case & c)
{
  const auto & a = c.args;
  if (c.command == "move_to_axis") {
    return mks_servo::move_to_axis(
      c.id, c.method, static_cast<std::int32_t>(a.at(0)), static_cast<int>(a.at(1)),
      static_cast<int>(a.at(2)));
  }
  if (c.command == "read_encoder") {
    return mks_servo::read_encoder(c.id, c.method);
  }
  if (c.command == "read_status") {
    return mks_servo::read_status(c.id, c.method);
  }
  if (c.command == "read_enabled") {
    return mks_servo::read_enabled(c.id, c.method);
  }
  if (c.command == "read_version") {
    return mks_servo::read_version(c.id, c.method);
  }
  if (c.command == "enable") {
    return mks_servo::enable(c.id, c.method, a.at(0) != 0);
  }
  if (c.command == "emergency_stop") {
    return mks_servo::emergency_stop(c.id, c.method, a.at(0) != 0);
  }
  if (c.command == "set_heartbeat") {
    return mks_servo::set_heartbeat(c.id, c.method, static_cast<std::uint32_t>(a.at(0)));
  }
  throw std::invalid_argument("a golden case mks_servo has no command for: " + c.command);
}

}  // namespace

TEST(Protocol, EveryCommandIsRoboticArmsBytes)
{
  std::map<std::string, int> seen;
  for (const auto & c : golden()) {
    if (c.command.starts_with("reply_")) {
      continue;
    }
    EXPECT_EQ(hex(make(c)), c.hex) << c.command << " to " << c.id;
    ++seen[c.command];
  }
  EXPECT_EQ(seen.size(), 8U) << "every command mks_servo sends has golden cases";
}

TEST(Protocol, RepliesReadAsRoboticArmReadsThem)
{
  int encoders = 0;
  int versions = 0;
  for (const auto & c : golden()) {
    if (!c.command.starts_with("reply_")) {
      continue;
    }
    const auto reply = mks_servo::parse(from_hex(c.id, c.hex), c.id, c.method);
    if (!reply) {
      ADD_FAILURE() << c.command << " " << c.hex << " is no checked reply";
      continue;
    }
    if (c.command == "reply_encoder") {
      EXPECT_EQ(mks_servo::encoder(*reply), c.args.at(0)) << c.hex;
      ++encoders;
    } else {
      const auto version = mks_servo::version(*reply);
      if (!version) {
        ADD_FAILURE() << c.hex << " read no version";
        continue;
      }
      const auto & v = *version;
      EXPECT_EQ(v.calibrated, c.args.at(0) != 0);
      EXPECT_EQ(v.hardware, c.args.at(1));
      EXPECT_EQ(v.firmware.at(0), c.args.at(2));
      EXPECT_EQ(v.firmware.at(1), c.args.at(3));
      EXPECT_EQ(v.firmware.at(2), c.args.at(4));
      EXPECT_EQ(v.bootloader.has_value(), c.args.at(5) >= 0);
      ++versions;
    }
  }
  EXPECT_GT(encoders, 0);
  EXPECT_GT(versions, 0);
}

TEST(Protocol, ArgumentsOutsideTheManualsRangesAreRefused)
{
  using mks_servo::kInt24Max;
  EXPECT_THROW(mks_servo::move_to_axis(1, Checksum::Sum8, 0, 3001, 0), std::out_of_range);
  EXPECT_THROW(mks_servo::move_to_axis(1, Checksum::Sum8, 0, -1, 0), std::out_of_range);
  EXPECT_THROW(mks_servo::move_to_axis(1, Checksum::Sum8, 0, 0, 256), std::out_of_range);
  EXPECT_THROW(mks_servo::move_to_axis(1, Checksum::Sum8, kInt24Max + 1, 0, 0), std::out_of_range);
  EXPECT_THROW(mks_servo::move_to_axis(1, Checksum::Sum8, -kInt24Max - 1, 0, 0), std::out_of_range);
  EXPECT_THROW(mks_servo::read_encoder(0, Checksum::Sum8), std::out_of_range);
  EXPECT_THROW(mks_servo::read_encoder(0x800, Checksum::Sum8), std::out_of_range);
  EXPECT_THROW(Frame(1, std::array<std::uint8_t, 9>{}), std::length_error);  // CAN carries 8
}

TEST(Protocol, AFrameThatIsNotThisBoardsReplyIsNone)
{
  const auto reply = mks_servo::read_encoder(3, Checksum::Sum8);  // any checked frame from board 3
  EXPECT_TRUE(mks_servo::parse(reply, 3, Checksum::Sum8).has_value());
  EXPECT_FALSE(mks_servo::parse(reply, 4, Checksum::Sum8).has_value());   // another board
  EXPECT_FALSE(mks_servo::parse(reply, 3, Checksum::Fixed).has_value());  // the other check
  std::vector<std::uint8_t> bytes(reply.data().begin(), reply.data().end());
  bytes.at(1) ^= 0xFFU;
  EXPECT_FALSE(mks_servo::parse(Frame(3, bytes), 3, Checksum::Sum8).has_value());  // a wrong check
  EXPECT_FALSE(mks_servo::parse(Frame(3, std::array<std::uint8_t, 1>{0x31}), 3, Checksum::Sum8));
}
