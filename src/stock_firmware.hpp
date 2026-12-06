#pragma once

#include <array>
#include <chrono>
#include <numbers>
#include <optional>
#include <stdexcept>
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

// Marlin V2.4.4 DexArm kinematics constants (from Marlin/src/module/dexarm/dexarm_position_config.h).
inline constexpr double marlin_arm_length_mm = 150.0;
inline constexpr double marlin_math_trans = 57.296;
inline constexpr double marlin_start_b_deg = 105.24;
inline constexpr double marlin_start_c_deg = 99.60;
inline constexpr double marlin_rot_offset_mm = 12.5;
inline constexpr double marlin_default_module_offset_mm = 101.5;  // PEN_MODULE_OFFSET

struct MarlinPoint
{
  double x = 0.0;  // mm
  double y = 0.0;  // mm (+Y is forward in Marlin; must stay > 0 for G1)
  double z = 0.0;  // mm
};

// Raised when Marlin rejects a G0 move with a soft workspace "beyond limit" message
// while the serial connection and controller remain healthy.
class FirmwareLimitError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// Pure parsing & Marlin kinematics helpers exposed for unit testing.
EncoderTicks parse_calibration_ticks(const std::vector<std::string> & lines);
EncoderTicks parse_encoder_ticks(const std::vector<std::string> & lines);
std::optional<double> parse_front_module_offset(const std::vector<std::string> & lines);
std::optional<MarlinPoint> parse_m114_position(const std::vector<std::string> & lines);

// Exact Marlin V2.4.4 forward_kinematics_DEXARM_position() from encoder-relative angles (rad).
MarlinPoint marlin_forward_kinematics(
  const JointPositions & encoder_angles_rad, double dexarm_offset_mm);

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
  EncoderTicks move_to_encoders(
    const EncoderTicks & target, std::stop_token stop,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(1000));

  // Prepare non-blocking buffered streaming (G90 + M2001 fast 1-block mode +
  // M204 acceleration + M205 B0 disable slowdown + M114 Z leveling sync).
  void prepare_g1_mode(
    const EncoderTicks & current_ticks, double acceleration_mm_s2 = 250.0,
    std::stop_token stop = {});
  // Queue a single-block non-blocking G0 move into Marlin's lookahead planner.
  void move_g1(const MarlinPoint & target, double feedrate_mm_min, std::stop_token stop);

  void release_steppers();
  void quick_stop() noexcept;

  JointPositions to_positions(const EncoderTicks & sample) const;
  EncoderTicks to_ticks(const JointPositions & positions) const;
  MarlinPoint to_marlin_point(const JointPositions & encoder_angles_rad) const;
  double dexarm_offset_mm() const noexcept {return dexarm_offset_mm_;}

  void set_zero_for_testing(const EncoderTicks & zero) noexcept {zero_ = zero;}
  void set_dexarm_offset_for_testing(double offset_mm) noexcept {dexarm_offset_mm_ = offset_mm;}

private:
  std::vector<std::string> exchange(
    const std::string & command, std::chrono::milliseconds timeout,
    std::stop_token stop = {}, bool require_encoders = false);
  int fd_ = -1;
  bool exclusive_ = false;
  bool configured_ = false;
  termios original_{};
  EncoderTicks zero_{};
  double dexarm_offset_mm_ = marlin_default_module_offset_mm + marlin_rot_offset_mm;
  double z_leveling_offset_mm_ = 0.0;
  std::string rx_buffer_;
};
}  // namespace dexarm
