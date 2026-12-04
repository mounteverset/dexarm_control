#include "stock_firmware.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <locale>
#include <mutex>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace dexarm
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace
{
double parse_double_param(const std::string & raw, const std::string & name)
{
  std::istringstream input(raw);
  input.imbue(std::locale::classic());
  double value = 0.0;
  std::string extra;
  if (!(input >> value) || input >> extra || !std::isfinite(value)) {
    throw std::runtime_error("invalid numeric parameter " + name);
  }
  return value;
}

size_t parse_encoder_axis(const std::string & raw, const std::string & joint_name)
{
  if (raw == "X" || raw == "x" || raw == "0") {
    return 0;
  }
  if (raw == "Y" || raw == "y" || raw == "1") {
    return 1;
  }
  if (raw == "Z" || raw == "z" || raw == "2") {
    return 2;
  }
  throw std::runtime_error("invalid encoder_axis '" + raw + "' for " + joint_name);
}
}  // namespace

class DexArmSystem : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }

    try {
      const auto & info = get_hardware_info();
      const auto & options = info.hardware_parameters;
      port_ = options.at("port");
      const auto & mode = options.at("allow_motion");
      if (mode != "true" && mode != "false") {
        throw std::runtime_error("allow_motion must be true or false");
      }
      allow_motion_ = mode == "true";
      if (const auto stop_opt = options.find("quick_stop_on_deactivate");
        stop_opt != options.end())
      {
        if (stop_opt->second != "true" && stop_opt->second != "false") {
          throw std::runtime_error("quick_stop_on_deactivate must be true or false");
        }
        quick_stop_on_deactivate_ = stop_opt->second == "true";
      }
      if (const auto margin_opt = options.find("measured_limit_margin");
        margin_opt != options.end())
      {
        measured_limit_margin_ = parse_double_param(margin_opt->second, "measured_limit_margin");
        if (measured_limit_margin_ < 0.0 || measured_limit_margin_ > 0.25) {
          throw std::runtime_error("measured_limit_margin must be in [0.0, 0.25] rad");
        }
      }

      const auto elbow_min_opt = options.find("elbow_min_angle");
      const auto elbow_max_opt = options.find("elbow_max_angle");
      const auto l1_zero_opt = options.find("lower_arm_zero_angle");
      const auto l2_zero_opt = options.find("upper_arm_zero_angle");
      const int elbow_param_count =
        (elbow_min_opt != options.end()) + (elbow_max_opt != options.end()) +
        (l1_zero_opt != options.end()) + (l2_zero_opt != options.end());
      if (elbow_param_count != 0 && elbow_param_count != 4) {
        throw std::runtime_error(
          "elbow_min_angle, elbow_max_angle, lower_arm_zero_angle, and upper_arm_zero_angle "
          "must all be provided together");
      }
      if (elbow_param_count == 4) {
        elbow_limits_enabled_ = true;
        elbow_min_angle_ = parse_double_param(elbow_min_opt->second, "elbow_min_angle");
        elbow_max_angle_ = parse_double_param(elbow_max_opt->second, "elbow_max_angle");
        lower_arm_zero_angle_ = parse_double_param(l1_zero_opt->second, "lower_arm_zero_angle");
        upper_arm_zero_angle_ = parse_double_param(l2_zero_opt->second, "upper_arm_zero_angle");
        if (elbow_min_angle_ <= 0.0 || elbow_max_angle_ >= std::numbers::pi ||
          elbow_min_angle_ >= elbow_max_angle_)
        {
          throw std::runtime_error("invalid coupled elbow angle limits");
        }
      }

      if (port_.empty() || info.joints.size() != names_.size()) {
        throw std::runtime_error("expected a serial port and three joints");
      }

      bool any_axis_param = false;
      bool all_axis_params = true;
      for (const auto & joint : info.joints) {
        const bool has_axis = joint.parameters.contains("encoder_axis");
        any_axis_param = any_axis_param || has_axis;
        all_axis_params = all_axis_params && has_axis;
      }
      if (any_axis_param && !all_axis_params) {
        throw std::runtime_error("encoder_axis must be specified on all joints or none");
      }

      std::array<bool, 3> axis_used{false, false, false};
      const auto motion_center = options.find("motion_center");
      for (size_t i = 0; i < names_.size(); ++i) {
        const auto & joint = info.joints[i];
        if (joint.state_interfaces.size() != 1 || joint.state_interfaces[0].name != "position" ||
          joint.command_interfaces.size() != static_cast<size_t>(allow_motion_) ||
          (allow_motion_ && joint.command_interfaces[0].name != "position"))
        {
          throw std::runtime_error("unexpected state or command interface for " + joint.name);
        }
        names_[i] = joint.name + "/position";
        const size_t axis = all_axis_params ?
          parse_encoder_axis(joint.parameters.at("encoder_axis"), joint.name) : i;
        if (axis_used[axis]) {
          throw std::runtime_error("duplicate encoder_axis mapping for " + joint.name);
        }
        axis_used[axis] = true;
        joint_to_axis_[i] = axis;
        axis_to_joint_[axis] = i;

        const auto sign = joint.parameters.find("encoder_sign");
        const auto offset = joint.parameters.find("encoder_offset");
        if (sign != joint.parameters.end() || offset != joint.parameters.end()) {
          if (sign == joint.parameters.end() || offset == joint.parameters.end()) {
            throw std::runtime_error(
              "both encoder_sign and encoder_offset must be set for " + joint.name);
          }
          encoder_sign_[i] = parse_double_param(sign->second, joint.name + ".encoder_sign");
          encoder_offset_[i] = parse_double_param(offset->second, joint.name + ".encoder_offset");
          if (std::abs(encoder_sign_[i]) != 1.0 || std::abs(encoder_offset_[i]) > std::numbers::pi) {
            throw std::runtime_error("invalid encoder sign or zero offset for " + joint.name);
          }
        }
        if (allow_motion_ && motion_center == options.end()) {
          const auto & limits = info.limits.at(joint.name);
          const double lower = limits.min_position;
          const double upper = limits.max_position;
          if (!limits.has_position_limits || !std::isfinite(lower) || !std::isfinite(upper) ||
            upper - lower < radians_per_tick ||
            std::abs(lower - encoder_offset_[i]) >= std::numbers::pi ||
            std::abs(upper - encoder_offset_[i]) >= std::numbers::pi)
          {
            throw std::runtime_error("invalid model joint limits for " + joint.name);
          }
          lower_limits_[i] = lower;
          upper_limits_[i] = upper;
        }
      }
      if (allow_motion_ && motion_center != options.end()) {
        std::istringstream input(motion_center->second);
        input.imbue(std::locale::classic());
        JointPositions center;
        std::string extra;
        if (!(input >> center[0] >> center[1] >> center[2]) || input >> extra ||
          std::ranges::any_of(center, [](double value) {
            return !std::isfinite(value) || std::abs(value) >= std::numbers::pi - bench_radius;
          }))
        {
          throw std::runtime_error("motion needs three finite motion_center angles in radians");
        }
        for (size_t i = 0; i < center.size(); ++i) {
          lower_limits_[i] = center[i] - bench_radius;
          upper_limits_[i] = center[i] + bench_radius;
        }
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "%s", error.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    try {
      firmware_.open(port_);
      sample_ = joint_positions(firmware_.read_encoders());
      sampled_at_ = Clock::now();
    } catch (const std::exception & error) {
      firmware_.close();
      RCLCPP_ERROR(get_logger(), "%s", error.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    stop_worker(false);
    firmware_.close();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    try {
      if (!firmware_.is_open()) {
        firmware_.open(port_);
      }
      sample_ = joint_positions(firmware_.read_encoders());
      sampled_at_ = Clock::now();
      if (allow_motion_ && !within_position_limits(sample_, measured_limit_margin_)) {
        throw std::runtime_error("measured pose is outside the configured joint limits");
      }
      failed_ = false;
      awaiting_move_feedback_ = false;
      pending_.reset();
      last_rejected_log_ = Clock::time_point{};
      for (size_t i = 0; i < names_.size(); ++i) {
        states_[i] = get_state_interface_handle(names_[i]);
        std::ignore = states_[i]->set_value(sample_[i]);
        if (allow_motion_) {
          commands_[i] = get_command_interface_handle(names_[i]);
          std::ignore = commands_[i]->set_value(unknown);
        }
      }
      worker_ = std::jthread([this](std::stop_token stop) {run_serial(stop);});
    } catch (const std::exception & error) {
      stop_worker(false);
      firmware_.close();
      RCLCPP_ERROR(get_logger(), "%s", error.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    stop_worker(allow_motion_ && quick_stop_on_deactivate_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {
    stop_worker(false);
    firmware_.close();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    stop_worker(allow_motion_ && quick_stop_on_deactivate_);
    firmware_.close();
    return CallbackReturn::SUCCESS;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!worker_.joinable()) {
      return return_type::OK;
    }
    std::unique_lock lock(mailbox_, std::try_to_lock);
    if (!lock.owns_lock()) {
      return return_type::OK;
    }
    // Stock Marlin cannot report a new position until the in-flight move completes.
    const bool usable = !failed_ && (awaiting_move_feedback_ || Clock::now() - sampled_at_ <= 200ms);
    for (size_t i = 0; i < states_.size(); ++i) {
      std::ignore = states_[i]->set_value(usable ? sample_[i] : unknown, false);
    }
    return failed_ || (allow_motion_ && !usable) ? return_type::ERROR : return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!allow_motion_ || !worker_.joinable()) {
      return return_type::OK;
    }
    JointPositions target;
    bool all_finite = true;
    for (size_t i = 0; i < commands_.size(); ++i) {
      target[i] = commands_[i]->get_optional<double>().value_or(unknown);
      all_finite = all_finite && std::isfinite(target[i]);
    }
    std::unique_lock lock(mailbox_, std::try_to_lock);
    if (lock.owns_lock()) {
      if (failed_) {
        return return_type::ERROR;
      }
      pending_.reset();
      if (within_position_limits(target, 0.0)) {
        pending_ = target;
        requested_at_ = Clock::now();
      } else if (all_finite) {
        const auto now = Clock::now();
        if (now - last_rejected_log_ >= 1s) {
          last_rejected_log_ = now;
          RCLCPP_WARN(
            get_logger(),
            "Rejected out-of-limits joint target [%.4f, %.4f, %.4f]",
            target[0], target[1], target[2]);
        }
      }
    }
    return return_type::OK;
  }

private:
  static constexpr double unknown = std::numeric_limits<double>::quiet_NaN();
  // The standalone encoder-only URDF has no calibrated arm geometry.
  static constexpr double bench_radius = 0.035;
  static constexpr int retry_deadband_ticks = 2;

  bool within_position_limits(const JointPositions & values, double margin) const
  {
    for (size_t i = 0; i < values.size(); ++i) {
      if (!std::isfinite(values[i]) || values[i] < lower_limits_[i] - margin ||
        values[i] > upper_limits_[i] + margin)
      {
        return false;
      }
    }
    if (elbow_limits_enabled_) {
      // Axis Y (1) is lower arm (B_Rot-In_1), Axis Z (2) is upper arm (Join-In_2).
      const double q1 = values[axis_to_joint_[1]];
      const double q2 = values[axis_to_joint_[2]];
      const double theta1 = lower_arm_zero_angle_ - q1;
      const double theta2 = upper_arm_zero_angle_ - q2;
      const double gamma = std::numbers::pi - (theta1 - theta2);
      if (!std::isfinite(gamma) || gamma < elbow_min_angle_ - margin ||
        gamma > elbow_max_angle_ + margin)
      {
        return false;
      }
    }
    return true;
  }

  JointPositions joint_positions(const EncoderTicks & ticks) const
  {
    const auto raw_angles = firmware_.to_positions(ticks);
    JointPositions result{};
    for (size_t i = 0; i < result.size(); ++i) {
      const size_t axis = joint_to_axis_[i];
      result[i] = encoder_sign_[i] * raw_angles[axis] + encoder_offset_[i];
    }
    return result;
  }

  EncoderTicks to_encoder_ticks(const JointPositions & joint_angles) const
  {
    JointPositions axis_angles{};
    for (size_t i = 0; i < joint_angles.size(); ++i) {
      const double clamped = std::clamp(
        joint_angles[i], lower_limits_[i] + radians_per_tick / 2,
        upper_limits_[i] - radians_per_tick / 2);
      axis_angles[joint_to_axis_[i]] = encoder_sign_[i] * (clamped - encoder_offset_[i]);
    }
    return firmware_.to_ticks(axis_angles);
  }

  static int max_tick_distance(const EncoderTicks & a, const EncoderTicks & b)
  {
    int worst = 0;
    for (size_t i = 0; i < a.size(); ++i) {
      int diff = std::abs(a[i] - b[i]) % ticks_per_turn;
      diff = std::min(diff, ticks_per_turn - diff);
      worst = std::max(worst, diff);
    }
    return worst;
  }

  void run_serial(std::stop_token stop)
  {
    std::optional<EncoderTicks> last_target;
    int retries_for_target = 0;
    std::optional<EncoderTicks> move_feedback;
    std::mutex sleep_mutex;
    std::condition_variable_any sleep_cv;

    try {
      while (!stop.stop_requested()) {
        const auto next_poll = Clock::now() + 33ms;
        const auto measured_ticks = move_feedback ? *move_feedback : firmware_.read_encoders(stop);
        move_feedback.reset();
        const auto measured = joint_positions(measured_ticks);
        std::optional<JointPositions> desired;
        {
          std::lock_guard lock(mailbox_);
          sample_ = measured;
          sampled_at_ = Clock::now();
          awaiting_move_feedback_ = false;
          if (sampled_at_ - requested_at_ <= 150ms) {
            desired = pending_;
          }
          pending_.reset();
        }
        if (allow_motion_ && !within_position_limits(measured, measured_limit_margin_)) {
          throw std::runtime_error("measured pose left the configured joint limits");
        }
        if (desired && !stop.stop_requested()) {
          const auto target = to_encoder_ticks(*desired);
          const auto quantized = joint_positions(target);
          const bool is_new_target = target != last_target;
          const bool needs_settle_retry =
            !is_new_target && retries_for_target < 1 &&
            max_tick_distance(target, measured_ticks) > retry_deadband_ticks;

          if ((is_new_target || needs_settle_retry) && within_position_limits(quantized, 0.0)) {
            for (size_t i = 0; i < quantized.size(); ++i) {
              // M894 takes the shorter encoder arc, which can cross a joint limit.
              if (std::abs(quantized[i] - measured[i]) >= std::numbers::pi) {
                throw std::runtime_error(
                  "encoder target is at least half a turn from the measured pose");
              }
            }
            if (target != measured_ticks) {
              {
                std::lock_guard lock(mailbox_);
                awaiting_move_feedback_ = true;
              }
              move_feedback = firmware_.move_to_encoders(target, stop);
            }
            if (is_new_target) {
              last_target = target;
              retries_for_target = 0;
            } else {
              ++retries_for_target;
            }
          }
        }
        std::unique_lock sleep_lock(sleep_mutex);
        sleep_cv.wait_until(sleep_lock, stop, next_poll, []() {return false;});
      }
    } catch (const std::exception & error) {
      if (stop.stop_requested()) {
        return;
      }
      {
        std::lock_guard lock(mailbox_);
        failed_ = true;
        awaiting_move_feedback_ = false;
        pending_.reset();
      }
      RCLCPP_ERROR(get_logger(), "DexArm serial loop stopped: %s", error.what());
    }
  }

  void stop_worker(bool send_stop)
  {
    if (worker_.joinable()) {
      worker_.request_stop();
      worker_.join();
      for (const auto & state : states_) {
        if (state) {
          std::ignore = state->set_value(unknown);
        }
      }
    }
    if (send_stop && firmware_.is_open()) {
      firmware_.quick_stop();
    }
  }

  std::array<std::string, 3> names_;
  std::array<size_t, 3> joint_to_axis_{0, 1, 2};
  std::array<size_t, 3> axis_to_joint_{0, 1, 2};
  std::array<hardware_interface::StateInterface::SharedPtr, 3> states_;
  std::array<hardware_interface::CommandInterface::SharedPtr, 3> commands_;
  std::string port_;
  bool allow_motion_ = false;
  bool quick_stop_on_deactivate_ = false;
  double measured_limit_margin_ = 0.0;
  bool elbow_limits_enabled_ = false;
  double elbow_min_angle_ = 0.0;
  double elbow_max_angle_ = std::numbers::pi;
  double lower_arm_zero_angle_ = 0.0;
  double upper_arm_zero_angle_ = 0.0;
  JointPositions lower_limits_{};
  JointPositions upper_limits_{};
  JointPositions encoder_sign_{1.0, 1.0, 1.0};
  JointPositions encoder_offset_{};
  StockFirmware firmware_;

  std::mutex mailbox_;
  JointPositions sample_{};
  Clock::time_point sampled_at_{};
  std::optional<JointPositions> pending_;
  Clock::time_point requested_at_{};
  Clock::time_point last_rejected_log_{};
  bool awaiting_move_feedback_ = false;
  bool failed_ = false;
  std::jthread worker_;
};
}  // namespace dexarm

PLUGINLIB_EXPORT_CLASS(dexarm::DexArmSystem, hardware_interface::SystemInterface)
