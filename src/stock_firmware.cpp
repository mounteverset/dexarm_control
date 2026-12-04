#include "stock_firmware.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <poll.h>
#include <regex>
#include <stdexcept>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <system_error>
#include <unistd.h>

namespace dexarm
{
namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

const std::regex calibration_report(
  R"(echo:\s+M889 X([0-9]{1,4}) Y([0-9]{1,4}) Z([0-9]{1,4})\s*)");
const std::regex encoder_report(
  R"(M894 X([0-9]{1,4}) Y([0-9]{1,4}) Z([0-9]{1,4})\s*)");

void check(ssize_t result, const char * operation)
{
  if (result < 0) {
    throw std::system_error(errno, std::generic_category(), operation);
  }
}

EncoderTicks parse_ticks(const std::vector<std::string> & lines, const std::regex & pattern)
{
  for (const auto & line : lines) {
    std::smatch match;
    if (std::regex_match(line, match, pattern)) {
      EncoderTicks ticks{std::stoi(match[1]), std::stoi(match[2]), std::stoi(match[3])};
      if (std::ranges::all_of(ticks, [](int value) {return value >= 0 && value < ticks_per_turn;})) {
        return ticks;
      }
      break;
    }
  }
  throw std::runtime_error("missing or out-of-range AS5600 encoder values");
}
}  // namespace

EncoderTicks parse_calibration_ticks(const std::vector<std::string> & lines)
{
  return parse_ticks(lines, calibration_report);
}

EncoderTicks parse_encoder_ticks(const std::vector<std::string> & lines)
{
  return parse_ticks(lines, encoder_report);
}

StockFirmware::~StockFirmware()
{
  close();
}

void StockFirmware::open(const std::string & path)
{
  close();
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  check(fd_, ("open " + path).c_str());
  try {
    check(flock(fd_, LOCK_EX | LOCK_NB), "lock DexArm serial port");
    check(ioctl(fd_, TIOCEXCL), "set exclusive serial access");
    exclusive_ = true;
    check(tcgetattr(fd_, &original_), "read serial settings");
    auto settings = original_;
    cfmakeraw(&settings);
    settings.c_cflag &= ~(CRTSCTS | CSTOPB);
    settings.c_cflag |= CLOCAL | CREAD;
    check(cfsetspeed(&settings, B115200), "set baud rate");
    check(tcsetattr(fd_, TCSANOW, &settings), "configure serial port");
    configured_ = true;
    check(tcflush(fd_, TCIFLUSH), "discard previous serial input");
    rx_buffer_.clear();

    const auto board = exchange("M2011", 1s);
    const auto firmware = exchange("M2010", 1s);
    if (std::ranges::find(board, "Hardware V3.2") == board.end() ||
      std::ranges::find(firmware, "Firmware V2.4.4") == firmware.end())
    {
      throw std::runtime_error("stock backend expects DexArm hardware V3.2 and firmware V2.4.4");
    }
    zero_ = parse_calibration_ticks(exchange("M503", 1s));
  } catch (...) {
    close();
    throw;
  }
}

void StockFirmware::close() noexcept
{
  if (fd_ >= 0) {
    if (configured_) {
      tcsetattr(fd_, TCSANOW, &original_);
    }
    if (exclusive_) {
      ioctl(fd_, TIOCNXCL);
    }
    ::close(fd_);
    fd_ = -1;
    configured_ = false;
    exclusive_ = false;
  }
  rx_buffer_.clear();
}

EncoderTicks StockFirmware::read_encoders(std::stop_token stop)
{
  return parse_encoder_ticks(exchange("M893", 300ms, stop, true));
}

EncoderTicks StockFirmware::move_to_encoders(const EncoderTicks & target, std::stop_token stop)
{
  // Marlin runs the encoder poll after the blocking move, even if the move's ok gets lost.
  return parse_encoder_ticks(exchange(
    "M894 X" + std::to_string(target[0]) + " Y" + std::to_string(target[1]) +
    " Z" + std::to_string(target[2]) + "\nM893", 1s, stop, true));
}

void StockFirmware::quick_stop() noexcept
{
  if (fd_ < 0) {
    return;
  }
  try {
    std::ignore = exchange("M410", 200ms);
  } catch (...) {
  }
}

JointPositions StockFirmware::to_positions(const EncoderTicks & sample) const
{
  JointPositions result;
  for (size_t i = 0; i < result.size(); ++i) {
    const int delta = (sample[i] - zero_[i] + 3 * ticks_per_turn / 2) % ticks_per_turn -
      ticks_per_turn / 2;
    result[i] = delta * radians_per_tick;
  }
  return result;
}

EncoderTicks StockFirmware::to_ticks(const JointPositions & positions) const
{
  EncoderTicks result;
  for (size_t i = 0; i < result.size(); ++i) {
    const long raw = zero_[i] + std::lround(positions[i] / radians_per_tick);
    const long wrapped = ((raw % ticks_per_turn) + ticks_per_turn) % ticks_per_turn;
    result[i] = static_cast<int>(wrapped);
  }
  return result;
}

std::vector<std::string> StockFirmware::exchange(
  const std::string & command, std::chrono::milliseconds timeout,
  std::stop_token stop, bool require_encoders)
{
  const auto deadline = Clock::now() + timeout;
  const auto wait_for = [&](short events) {
      pollfd descriptor{fd_, events, 0};
      while (Clock::now() < deadline) {
        if (stop.stop_requested()) {
          throw std::runtime_error("DexArm serial transaction interrupted");
        }
        const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
        const auto wait = stop.stop_possible() ? std::min(remaining, 10ms) : remaining;
        const int ready = poll(&descriptor, 1, std::max(0, static_cast<int>(wait.count())));
        if (ready < 0 && errno == EINTR) {
          continue;
        }
        check(ready, "poll DexArm serial port");
        if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
          throw std::runtime_error("DexArm serial port disconnected");
        }
        if (descriptor.revents & events) {
          return;
        }
      }
      throw std::runtime_error(
        command.substr(0, command.find('\n')) +
        (require_encoders ? " timed out waiting for encoder feedback" : " timed out"));
    };

  const std::string payload = command + "\n";
  for (size_t offset = 0; offset < payload.size();) {
    wait_for(POLLOUT);
    const auto written = ::write(fd_, payload.data() + offset, payload.size() - offset);
    if (written < 0 && (errno == EAGAIN || errno == EINTR)) {
      continue;
    }
    check(written, "write DexArm command");
    offset += static_cast<size_t>(written);
  }

  std::vector<std::string> lines;
  size_t received = 0;
  bool got_encoders = false;

  const auto drain_lines = [&]() -> bool {
      size_t newline = std::string::npos;
      while ((newline = rx_buffer_.find('\n')) != std::string::npos) {
        std::string line = rx_buffer_.substr(0, newline);
        rx_buffer_.erase(0, newline + 1);
        if (!line.empty() && line.back() == '\r') {
          line.pop_back();
        }
        if (line == "ok" || line.starts_with("ok ")) {
          if (!require_encoders || got_encoders) {
            return true;
          }
        } else if (line.starts_with("Error:") || line.find("Unknown command") != std::string::npos ||
          line == "start" || line.starts_with("Resend:"))
        {
          throw std::runtime_error(command.substr(0, command.find('\n')) + ": " + line);
        } else if (!line.empty()) {
          if (require_encoders && line.starts_with("M894 ")) {
            got_encoders = true;
          }
          lines.push_back(std::move(line));
        }
      }
      return false;
    };

  if (drain_lines()) {
    return lines;
  }

  while (true) {
    wait_for(POLLIN);
    char buffer[256];
    const auto count = ::read(fd_, buffer, sizeof(buffer));
    if (count < 0 && (errno == EAGAIN || errno == EINTR)) {
      continue;
    }
    check(count, "read DexArm response");
    if (count == 0) {
      throw std::runtime_error("DexArm serial port disconnected (EOF)");
    }
    received += static_cast<size_t>(count);
    if (received > 8192) {
      throw std::runtime_error("oversized DexArm response");
    }
    rx_buffer_.append(buffer, static_cast<size_t>(count));
    if (drain_lines()) {
      return lines;
    }
  }
}
}  // namespace dexarm
