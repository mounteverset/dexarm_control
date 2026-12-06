#include "stock_firmware.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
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
const std::regex module_offset_report(
  R"(echo:\s*FRONT_MODULE_OFFSET\s*([+-]?[0-9]+(?:\.[0-9]+)?)\s*)");
const std::regex m114_report(
  R"(X:([+-]?[0-9]+(?:\.[0-9]+)?)\s+Y:([+-]?[0-9]+(?:\.[0-9]+)?)\s+Z:([+-]?[0-9]+(?:\.[0-9]+)?).*)");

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

std::optional<double> parse_front_module_offset(const std::vector<std::string> & lines)
{
  for (const auto & line : lines) {
    std::smatch match;
    if (std::regex_match(line, match, module_offset_report)) {
      const double value = std::stod(match[1]);
      if (std::isfinite(value) && value >= 0.0 && value <= 250.0) {
        return value;
      }
    }
  }
  return std::nullopt;
}

std::optional<MarlinPoint> parse_m114_position(const std::vector<std::string> & lines)
{
  for (const auto & line : lines) {
    std::smatch match;
    if (std::regex_match(line, match, m114_report)) {
      MarlinPoint pt{std::stod(match[1]), std::stod(match[2]), std::stod(match[3])};
      if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
        return pt;
      }
    }
  }
  return std::nullopt;
}

MarlinPoint marlin_forward_kinematics(
  const JointPositions & encoder_angles_rad, double dexarm_offset_mm)
{
  constexpr double rad_to_deg = 180.0 / std::numbers::pi;
  const double a_deg = encoder_angles_rad[0] * rad_to_deg;
  const double b_deg = encoder_angles_rad[1] * rad_to_deg;
  const double c_deg = encoder_angles_rad[2] * rad_to_deg;

  // Matches Marlin_For_DexArm forward_kinematics_DEXARM_position() exactly.
  const double b_rad = (marlin_start_b_deg - b_deg) / marlin_math_trans;
  const double c_rad = (marlin_start_c_deg + c_deg) / marlin_math_trans;
  const double a_rad = a_deg / marlin_math_trans;

  const double l1 =
    marlin_arm_length_mm * std::cos(b_rad) +
    marlin_arm_length_mm * std::sin(c_rad) +
    dexarm_offset_mm;

  MarlinPoint point;
  point.x = l1 * std::sin(a_rad);
  point.y = l1 * std::cos(a_rad);
  point.z =
    marlin_arm_length_mm * std::sin(b_rad) -
    marlin_arm_length_mm * std::cos(c_rad);
  return point;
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
    z_leveling_offset_mm_ = 0.0;

    const auto board = exchange("M2011", 1s);
    const auto firmware = exchange("M2010", 1s);
    if (std::ranges::find(board, "Hardware V3.2") == board.end() ||
      std::ranges::find(firmware, "Firmware V2.4.4") == firmware.end())
    {
      throw std::runtime_error("stock backend expects DexArm hardware V3.2 and firmware V2.4.4");
    }
    const auto m503 = exchange("M503", 1s);
    zero_ = parse_calibration_ticks(m503);
    const double module_offset =
      parse_front_module_offset(m503).value_or(marlin_default_module_offset_mm);
    dexarm_offset_mm_ = module_offset + marlin_rot_offset_mm;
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

EncoderTicks StockFirmware::move_to_encoders(
  const EncoderTicks & target, std::stop_token stop, std::chrono::milliseconds timeout)
{
  // Marlin runs the encoder poll after the blocking move, even if the move's ok gets lost.
  return parse_encoder_ticks(exchange(
    "M894 X" + std::to_string(target[0]) + " Y" + std::to_string(target[1]) +
    " Z" + std::to_string(target[2]) + "\nM893", timeout, stop, true));
}

void StockFirmware::prepare_g1_mode(
  const EncoderTicks & current_ticks, double acceleration_mm_s2, std::stop_token stop)
{
  std::ignore = exchange("G90", 500ms, stop);
  // M2001 selects FAST_MODE so G0 queues 1 joint-space planner block per command
  // instead of splitting into 0.5 mm sub-blocks that overflow Marlin's 16-block buffer.
  std::ignore = exchange("M2001", 500ms, stop);
  // Raise RAM-only acceleration from Marlin's 60 mm/s^2 default and disable SLOWDOWN
  // (DEFAULT_MINSEGMENTTIME=20000 us), which otherwise throttles short streaming segments.
  char accel_cmd[48];
  const int accel_len = std::snprintf(
    accel_cmd, sizeof(accel_cmd), "M204 P%.1f T%.1f", acceleration_mm_s2, acceleration_mm_s2);
  if (accel_len > 0 && static_cast<size_t>(accel_len) < sizeof(accel_cmd)) {
    std::ignore = exchange(std::string(accel_cmd, static_cast<size_t>(accel_len)), 500ms, stop);
  }
  std::ignore = exchange("M205 B0", 500ms, stop);

  // Sync any active Marlin bed-leveling Z offset against the measured encoder FK.
  const auto m114_lines = exchange("M114", 500ms, stop);
  if (const auto m114 = parse_m114_position(m114_lines)) {
    const auto fk = marlin_forward_kinematics(to_positions(current_ticks), dexarm_offset_mm_);
    const double dz = fk.z - m114->z;
    if (std::isfinite(dz) && std::abs(dz) <= 20.0) {
      z_leveling_offset_mm_ = dz;
    }
  }
}

void StockFirmware::move_g1(
  const MarlinPoint & target, double feedrate_mm_min, std::stop_token stop)
{
  char cmd[96];
  const int len = std::snprintf(
    cmd, sizeof(cmd), "G0 X%.3f Y%.3f Z%.3f F%.1f",
    target.x, target.y, target.z, feedrate_mm_min);
  if (len <= 0 || static_cast<size_t>(len) >= sizeof(cmd)) {
    throw std::runtime_error("failed to format G0 command");
  }
  const auto lines = exchange(std::string(cmd, static_cast<size_t>(len)), 2s, stop);
  for (const auto & line : lines) {
    if (line.find("beyond limit") != std::string::npos) {
      throw FirmwareLimitError("G0 rejected by firmware: " + line);
    }
    if (line.find("Send M1112") != std::string::npos) {
      throw std::runtime_error("G0 rejected by firmware (home arm with M1112 first): " + line);
    }
  }
}

void StockFirmware::release_steppers()
{
  std::ignore = exchange("M18", 500ms);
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

MarlinPoint StockFirmware::to_marlin_point(const JointPositions & encoder_angles_rad) const
{
  auto pt = marlin_forward_kinematics(encoder_angles_rad, dexarm_offset_mm_);
  pt.z -= z_leveling_offset_mm_;
  return pt;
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
