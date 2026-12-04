#pragma once

#include <array>
#include <chrono>
#include <numbers>
#include <stop_token>
#include <string>
#include <termios.h>
#include <vector>

namespace dexarm
{
using EncoderTicks = std::array<int, 3>;
using JointPositions = std::array<double, 3>;
inline constexpr int ticks_per_turn = 4096;
inline constexpr double radians_per_tick = 2 * std::numbers::pi / ticks_per_turn;

class StockFirmware
{
public:
  StockFirmware() = default;
  StockFirmware(const StockFirmware &) = delete;
  StockFirmware & operator=(const StockFirmware &) = delete;
  ~StockFirmware();

  void open(const std::string & path);
  void close() noexcept;
  EncoderTicks read_encoders(std::stop_token stop = {});
  EncoderTicks move_to_encoders(const EncoderTicks & target, std::stop_token stop);
  JointPositions to_positions(const EncoderTicks & sample) const;
  EncoderTicks to_ticks(const JointPositions & positions) const;

private:
  std::vector<std::string> exchange(
    const std::string & command, std::chrono::milliseconds timeout,
    std::stop_token stop = {}, bool require_encoders = false);
  int fd_ = -1;
  bool exclusive_ = false;
  bool configured_ = false;
  termios original_{};
  EncoderTicks zero_{};
};
}  // namespace dexarm
