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

// Pure parsing helpers exposed for unit testing.
EncoderTicks parse_calibration_ticks(const std::vector<std::string> & lines);
EncoderTicks parse_encoder_ticks(const std::vector<std::string> & lines);

class StockFirmware
{
public:
  StockFirmware() = default;
  StockFirmware(const StockFirmware &) = delete;
  StockFirmware & operator=(const StockFirmware &) = delete;
  ~StockFirmware();

  void open(const std::string & path);
  void close() noexcept;
  bool is_open() const noexcept {return fd_ >= 0;}

  EncoderTicks read_encoders(std::stop_token stop = {});
  EncoderTicks move_to_encoders(const EncoderTicks & target, std::stop_token stop);
  void quick_stop() noexcept;

  JointPositions to_positions(const EncoderTicks & sample) const;
  EncoderTicks to_ticks(const JointPositions & positions) const;

  void set_zero_for_testing(const EncoderTicks & zero) noexcept {zero_ = zero;}

private:
  std::vector<std::string> exchange(
    const std::string & command, std::chrono::milliseconds timeout,
    std::stop_token stop = {}, bool require_encoders = false);
  int fd_ = -1;
  bool exclusive_ = false;
  bool configured_ = false;
  termios original_{};
  EncoderTicks zero_{};
  std::string rx_buffer_;
};
}  // namespace dexarm
