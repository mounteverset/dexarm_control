#include "stock_firmware.hpp"

#include <algorithm>
#include <cmath>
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
      if (port_.empty() || info.joints.size() != names_.size()) {
        throw std::runtime_error("expected a serial port and three joints in encoder order");
      }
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
        const auto sign = joint.parameters.find("encoder_sign");
        const auto offset = joint.parameters.find("encoder_offset");
        if (sign != joint.parameters.end() || offset != joint.parameters.end()) {
          std::istringstream input(
            joint.parameters.at("encoder_sign") + " " + joint.parameters.at("encoder_offset"));
          input.imbue(std::locale::classic());
          std::string extra;
          if (!(input >> encoder_sign_[i] >> encoder_offset_[i]) || input >> extra ||
            std::abs(encoder_sign_[i]) != 1.0 || !std::isfinite(encoder_offset_[i]) ||
            std::abs(encoder_offset_[i]) > std::numbers::pi)
          {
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

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    try {
      firmware_.open(port_);
      sample_ = joint_positions(firmware_.read_encoders());
      sampled_at_ = Clock::now();
      if (allow_motion_ && !within_position_limits(sample_)) {
        throw std::runtime_error("measured pose is outside the configured joint limits");
      }
      failed_ = false;
      awaiting_move_feedback_ = false;
      pending_.reset();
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
      firmware_.close();
      RCLCPP_ERROR(get_logger(), "%s", error.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {return disconnect();}
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override {return disconnect();}
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override {return disconnect();}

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
    for (size_t i = 0; i < commands_.size(); ++i) {
      target[i] = commands_[i]->get_optional<double>().value_or(unknown);
    }
    std::unique_lock lock(mailbox_, std::try_to_lock);
    if (lock.owns_lock()) {
      if (failed_) {
        return return_type::ERROR;
      }
      pending_.reset();
      if (within_position_limits(target)) {
        pending_ = target;
        requested_at_ = Clock::now();
      }
    }
    return return_type::OK;
  }

private:
  static constexpr double unknown = std::numeric_limits<double>::quiet_NaN();
  // The standalone encoder-only URDF has no calibrated arm geometry.
  static constexpr double bench_radius = 0.035;

  bool within_position_limits(const JointPositions & values) const
  {
    for (size_t i = 0; i < values.size(); ++i) {
      if (!std::isfinite(values[i]) || values[i] < lower_limits_[i] ||
        values[i] > upper_limits_[i])
      {
        return false;
      }
    }
    return true;
  }

  JointPositions joint_positions(const EncoderTicks & ticks) const
  {
    auto angles = firmware_.to_positions(ticks);
    for (size_t i = 0; i < angles.size(); ++i) {
      angles[i] = encoder_sign_[i] * angles[i] + encoder_offset_[i];
    }
    return angles;
  }

  void run_serial(std::stop_token stop)
  {
    std::optional<EncoderTicks> last_target;
    std::optional<EncoderTicks> move_feedback;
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
        if (allow_motion_ && !within_position_limits(measured)) {
          throw std::runtime_error("measured pose left the configured joint limits");
        }
        if (desired && !stop.stop_requested()) {
          for (size_t i = 0; i < desired->size(); ++i) {
            // Round joint-limit endpoints to an encoder tick inside the model range.
            const double position = std::clamp(
              (*desired)[i], lower_limits_[i] + radians_per_tick / 2,
              upper_limits_[i] - radians_per_tick / 2);
            (*desired)[i] = encoder_sign_[i] * (position - encoder_offset_[i]);
          }
          const auto target = firmware_.to_ticks(*desired);
          const auto quantized = joint_positions(target);
          if (target != last_target && within_position_limits(quantized)) {
            for (size_t i = 0; i < quantized.size(); ++i) {
              // M894 takes the shorter encoder arc, which can cross a joint limit.
              if (std::abs(quantized[i] - measured[i]) >= std::numbers::pi) {
                throw std::runtime_error("encoder target is at least half a turn from the measured pose");
              }
            }
            if (target != measured_ticks) {
              {
                std::lock_guard lock(mailbox_);
                awaiting_move_feedback_ = true;
              }
              move_feedback = firmware_.move_to_encoders(target, stop);
            }
            last_target = target;
          }
        }
        std::this_thread::sleep_until(next_poll);
      }
    } catch (const std::exception & error) {
      if (stop.stop_requested()) {
        return;
      }
      {
        std::lock_guard lock(mailbox_);
        failed_ = true;
        pending_.reset();
      }
      RCLCPP_ERROR(get_logger(), "DexArm serial loop stopped: %s", error.what());
    }
  }

  CallbackReturn disconnect()
  {
    if (worker_.joinable()) {
      worker_.request_stop();
      worker_.join();
      for (const auto & state : states_) {
        std::ignore = state->set_value(unknown);
      }
    }
    firmware_.close();
    return CallbackReturn::SUCCESS;
  }

  std::array<std::string, 3> names_;
  std::array<hardware_interface::StateInterface::SharedPtr, 3> states_;
  std::array<hardware_interface::CommandInterface::SharedPtr, 3> commands_;
  std::string port_;
  bool allow_motion_ = false;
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
  bool awaiting_move_feedback_ = false;
  bool failed_ = false;
  std::jthread worker_;
};
}  // namespace dexarm

PLUGINLIB_EXPORT_CLASS(dexarm::DexArmSystem, hardware_interface::SystemInterface)
