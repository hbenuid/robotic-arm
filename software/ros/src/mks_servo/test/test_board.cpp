// A board's requests on a stand-in bus whose replies the test writes: each answered, waited for
// and judged as robotic_arm's MotorDriver judges it - other boards' frames, other codes and wrong
// check bytes passed over, silence timed out.

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <initializer_list>
#include <optional>
#include <stdexcept>
#include <vector>

#include "mks_servo/board.hpp"
#include "mks_servo/bus.hpp"
#include "mks_servo/protocol.hpp"

namespace
{

using mks_servo::Checksum;
using mks_servo::Frame;
using std::chrono::milliseconds;

class FakeBus final : public mks_servo::Bus
{
public:
  void send(const Frame & frame) override { sent_.push_back(frame); }
  std::optional<Frame> receive(milliseconds /*timeout*/) override
  {
    if (incoming_.empty()) {
      return std::nullopt;
    }
    const auto frame = incoming_.front();
    incoming_.pop_front();
    return frame;
  }

  // The frames the bus hands out next, in order: the boards' replies, and what else is on it.
  void answer(std::initializer_list<Frame> frames) { incoming_.insert(incoming_.end(), frames); }
  [[nodiscard]] const std::vector<Frame> & sent() const { return sent_; }

private:
  std::vector<Frame> sent_;
  std::deque<Frame> incoming_;
};

// A board's reply: its code and data, and the check byte, as a board sends it.
template <std::size_t N>
Frame reply(
  std::uint16_t id, const std::array<std::uint8_t, N> & body, Checksum method = Checksum::Sum8)
{
  return mks_servo::command(id, body, method);
}

constexpr milliseconds kShort{50};

}  // namespace

TEST(Board, ReadsTheEncoder)
{
  FakeBus bus;
  mks_servo::Board board(bus, 2);
  bus.answer({reply<7>(2, {0x31, 0x00, 0x00, 0x01, 0x00, 0x40, 0x00})});
  EXPECT_EQ(board.read_encoder(kShort), 0x1004000);
  ASSERT_EQ(bus.sent().size(), 1U);
  EXPECT_EQ(bus.sent()[0], mks_servo::read_encoder(2, Checksum::Sum8));
}

TEST(Board, PassesOverWhatIsNotItsReply)
{
  FakeBus bus;
  mks_servo::Board board(bus, 2);
  const auto good = reply<7>(2, {0x31, 0, 0, 0, 0, 0, 9});
  std::vector<std::uint8_t> bytes(good.data().begin(), good.data().end());
  bytes.back() ^= 0xFFU;
  const Frame broken(2, bytes);
  bus.answer(
    {reply<7>(3, {0x31, 0, 0, 0, 0, 0, 7}),  // another board
     reply<2>(2, {0xF1, 1}),                 // another code
     broken,                                 // a wrong check byte
     reply<7>(2, {0x31, 0, 0, 0, 0, 0, 5})});
  EXPECT_EQ(board.read_encoder(kShort), 5);
}

TEST(Board, SilenceIsNone)
{
  FakeBus bus;
  mks_servo::Board board(bus, 2);
  EXPECT_FALSE(board.read_encoder(kShort).has_value());
  EXPECT_FALSE(board.read_enabled(kShort).has_value());
  EXPECT_FALSE(board.enable(true, kShort));
}

TEST(Board, AMoveCountsWhenStartedOrComplete)
{
  FakeBus bus;
  mks_servo::Board board(bus, 1);
  for (const std::uint8_t status : {1, 2}) {
    bus.answer({reply<2>(1, {0xF5, status})});
    EXPECT_TRUE(board.move_to_axis(1000, 600, 2, kShort)) << int{status};
  }
  for (const std::uint8_t status : {0, 3}) {  // failed, stopped at a limit
    bus.answer({reply<2>(1, {0xF5, status})});
    EXPECT_FALSE(board.move_to_axis(1000, 600, 2, kShort)) << int{status};
  }
}

TEST(Board, EnableStopAndHeartbeatNeedAOne)
{
  FakeBus bus;
  mks_servo::Board board(bus, 1);
  bus.answer({reply<2>(1, {0xF3, 1}), reply<2>(1, {0xF7, 1}), reply<2>(1, {0x98, 1})});
  EXPECT_TRUE(board.enable(true, kShort));
  EXPECT_TRUE(board.emergency_stop(true, kShort));
  EXPECT_TRUE(board.set_heartbeat(200, kShort));
  bus.answer({reply<2>(1, {0xF3, 0}), reply<2>(1, {0xF7, 0})});
  EXPECT_FALSE(board.enable(false, kShort));
  EXPECT_FALSE(board.emergency_stop(false, kShort));
}

TEST(Board, ABoardOnTheFixedCheckByte)
{
  FakeBus bus;
  mks_servo::Board board(bus, 4, Checksum::Fixed);
  bus.answer({reply<2>(4, {0x3A, 1}), reply<2>(4, {0x3A, 1}, Checksum::Fixed)});
  EXPECT_EQ(board.read_enabled(kShort), true);  // the Sum8 reply passed over, the Fixed one taken
  EXPECT_EQ(bus.sent().at(0).data().back(), mks_servo::kFixedCheck);
}

TEST(Board, AnIdOutsideStandardCanIsRefused)
{
  FakeBus bus;
  EXPECT_THROW(mks_servo::Board(bus, 0), std::out_of_range);
  EXPECT_THROW(mks_servo::Board(bus, 0x800), std::out_of_range);
}

TEST(Board, RefusesACommandForAnotherBoard)
{
  FakeBus bus;
  mks_servo::Board board(bus, 1);
  EXPECT_THROW(
    board.request(mks_servo::read_status(2, Checksum::Sum8), kShort), std::invalid_argument);
  EXPECT_TRUE(bus.sent().empty());
}
