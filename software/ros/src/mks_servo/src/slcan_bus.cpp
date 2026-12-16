#include "mks_servo/slcan_bus.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>

namespace mks_servo
{

namespace
{

constexpr std::size_t kMaxLine = 22;       // "t", 3 of id, 1 of length, 16 of bytes, "\r"
constexpr std::size_t kMaxPending = 4096;  // text this long with no "\r" in it is noise: dropped
constexpr std::size_t kChunk = 256;        // read at once
constexpr std::string_view kHex = "0123456789ABCDEF";
constexpr std::string_view kLineEnds = "\r\a";

char bitrate_code(int bitrate)
{
  switch (bitrate) {
    case 10'000:
      return '0';
    case 20'000:
      return '1';
    case 50'000:
      return '2';
    case 100'000:
      return '3';
    case 125'000:
      return '4';
    case 250'000:
      return '5';
    case 500'000:
      return '6';
    case 800'000:
      return '7';
    case 1'000'000:
      return '8';
    default:
      throw std::runtime_error("slcan has no bitrate " + std::to_string(bitrate));
  }
}

std::string failed(const std::string & what)
{
  return what + ": " + std::system_category().message(errno);
}

std::optional<unsigned> hex(std::string_view digits)
{
  if (digits.empty()) {
    return std::nullopt;
  }
  unsigned value = 0;
  for (const char c : digits) {
    const auto digit = kHex.find(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    if (digit == std::string_view::npos) {
      return std::nullopt;
    }
    value = (value * 16U) + static_cast<unsigned>(digit);
  }
  return value;
}

// `path` opened and taken for this program alone, in raw mode; throws saying why not.
int take(const std::string & path)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): POSIX open() is variadic
  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    throw std::runtime_error(failed("cannot open the CAN adapter " + path));
  }
  if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
    const bool busy = errno == EWOULDBLOCK;
    const auto why = failed("cannot take the CAN adapter " + path);
    ::close(fd);
    throw std::runtime_error(
      busy
        ? "the CAN adapter " + path +
            " is in use by another program (the dashboard, or another ROS launch?): close it first"
        : why);
  }
  termios tty{};
  if (::tcgetattr(fd, &tty) != 0) {
    const auto why = failed(path + " is not a serial port");
    ::close(fd);
    throw std::runtime_error(why);
  }
  ::cfmakeraw(&tty);
  ::cfsetspeed(&tty, B115200);  // a USB serial port ignores it; a real one wants one
  ::tcsetattr(fd, TCSANOW, &tty);
  return fd;
}

// `frame` as slcan's text in `line`, without its "\r"; returns the length. In place: the plugin sends
// frames from the control loop, which allocates nothing.
std::size_t encode(const Frame & frame, std::array<char, kMaxLine> & line)
{
  std::size_t n = 0;
  line.at(n++) = 't';
  line.at(n++) = kHex[(frame.id() >> 8U) & 0xFU];
  line.at(n++) = kHex[(frame.id() >> 4U) & 0xFU];
  line.at(n++) = kHex[frame.id() & 0xFU];
  line.at(n++) = static_cast<char>('0' + frame.data().size());
  for (const auto value : frame.data()) {
    line.at(n++) = kHex[value >> 4U];
    line.at(n++) = kHex[value & 0xFU];
  }
  return n;
}

}  // namespace

std::string slcan_text(const Frame & frame)
{
  std::array<char, kMaxLine> line{};
  return {line.data(), encode(frame, line)};
}

std::optional<Frame> slcan_frame(std::string_view line)
{
  if (line.size() < 5 || line[0] != 't') {
    return std::nullopt;  // an extended or remote frame, an acknowledgement ("z"), an error (BEL)
  }
  const auto id = hex(line.substr(1, 3));
  const auto size = hex(line.substr(4, 1));
  if (!id || !size || *size > 8 || line.size() < 5 + (2 * *size)) {
    return std::nullopt;
  }
  std::array<std::uint8_t, 8> bytes{};
  for (std::size_t i = 0; i < *size; ++i) {
    const auto value = hex(line.substr(5 + (2 * i), 2));
    if (!value) {
      return std::nullopt;
    }
    bytes.at(i) = static_cast<std::uint8_t>(*value);
  }
  const Frame frame(static_cast<std::uint16_t>(*id), std::span(bytes).first(*size));
  return frame;  // anything after the bytes (a timestamp) is passed over
}

SlcanBus::SlcanBus(const std::string & path, int bitrate)
: rate_(bitrate_code(bitrate)), fd_(take(path))
{
  pending_.reserve(kMaxPending + kChunk);  // read() then appends without allocating
  try {
    write("C\r");                            // closed, whatever state it was left in
    write(std::string("S") + rate_ + "\r");  // the bitrate
    write("O\r");                            // open
  } catch (...) {
    ::close(fd_);  // the destructor does not run for a constructor that throws
    throw;
  }
}

SlcanBus::~SlcanBus()
{
  try {
    write("C\r");
  } catch (...) {  // NOLINT(bugprone-empty-catch): a device already gone is closed all the same
  }
  ::close(fd_);  // lets the device go for the next program
}

void SlcanBus::send(const Frame & frame)
{
  std::array<char, kMaxLine> line{};
  const auto n = encode(frame, line);
  line.at(n) = '\r';
  write(std::string_view(line.data(), n + 1));
}

void SlcanBus::write(std::string_view text)
{
  while (!text.empty()) {
    const auto n = ::write(fd_, text.data(), text.size());
    if (n > 0) {
      text.remove_prefix(static_cast<std::size_t>(n));
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
      pollfd ready{.fd = fd_, .events = POLLOUT, .revents = 0};
      if (::poll(&ready, 1, 100) > 0) {
        continue;
      }
    }
    throw std::runtime_error(failed("the CAN adapter is gone"));
  }
}

std::optional<Frame> SlcanBus::receive(std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (true) {
    // a line ends at "\r", or at BEL: slcan's error answer, which has no "\r" after it
    for (auto end = pending_.find_first_of(kLineEnds); end != std::string::npos;
         end = pending_.find_first_of(kLineEnds)) {
      const auto frame = slcan_frame(std::string_view(pending_).substr(0, end));
      pending_.erase(0, end + 1);
      if (frame) {
        return frame;
      }
    }
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    pollfd ready{.fd = fd_, .events = POLLIN, .revents = 0};
    const int events = ::poll(&ready, 1, static_cast<int>(std::max<std::int64_t>(0, left.count())));
    if (events < 0 && errno == EINTR) {
      continue;
    }
    if (events < 0) {
      throw std::runtime_error(failed("the CAN adapter"));
    }
    if (events == 0) {
      return std::nullopt;
    }
    std::array<char, kChunk> chunk{};
    const auto n = ::read(fd_, chunk.data(), chunk.size());
    if (n > 0) {
      pending_.append(chunk.data(), static_cast<std::size_t>(n));
      if (pending_.size() > kMaxPending) {
        pending_.clear();
      }
    } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
      throw std::runtime_error("the CAN adapter is gone (unplugged?)");
    }
  }
}

}  // namespace mks_servo
