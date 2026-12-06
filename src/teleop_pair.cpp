#include "stock_firmware.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace dexarm
{
using namespace std::chrono_literals;

// Bench bridge, not a safety controller. No queued trajectories: each move
// returns measured follower feedback before another target can be issued.
class TeleopPair final : public rclcpp::Node
{
public:
  TeleopPair() : Node("teleop_pair")
  {
    const auto leader_port = declare_parameter<std::string>("leader_port", "");
    const auto follower_port = declare_parameter<std::string>("follower_port", "");
    enable_motion_ = declare_parameter<bool>("enable_motion", false);
    const bool release_leader = declare_parameter<bool>("release_leader", false);
    if (leader_port.empty() || follower_port.empty() ||
      std::filesystem::canonical(leader_port) == std::filesystem::canonical(follower_port))
    {
      throw std::runtime_error("Specify separate leader_port and follower_port devices");
    }
    if (release_leader && !enable_motion_) {
      throw std::runtime_error("release_leader requires enable_motion:=true");
    }

    // Validate both ports and obtain real encoder replies before changing anything.
    leader_.open(leader_port);
    follower_.open(follower_port);
    static_cast<void>(leader_.read_encoders());
    static_cast<void>(follower_.read_encoders());

    leader_pub_ = create_publisher<sensor_msgs::msg::JointState>("leader/joint_states", 10);
    follower_pub_ = create_publisher<sensor_msgs::msg::JointState>("follower/joint_states", 10);
    target_pub_ = create_publisher<sensor_msgs::msg::JointState>("follower/teleop_target", 10);
    if (release_leader) {
      RCLCPP_WARN(get_logger(), "Releasing LEADER only; keep it physically supported");
      leader_.release_steppers();
    }
    if (enable_motion_) {
      arm_ = create_service<std_srvs::srv::Trigger>(
        "~/arm", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> reply) {
          if (armed_) {
            reply->message = "Already armed; disarm before capturing a new reference";
            return;
          }
          if (faulted_) {
            reply->message = "Serial fault latched; inspect and restart";
            return;
          }
          try {
            follower_start_ = follower_.to_positions(follower_.read_encoders());
            leader_start_ = leader_.to_positions(leader_.read_encoders());
            armed_ = true;
            reply->success = true;
            reply->message = "Relative references captured; bench following armed";
          } catch (const std::exception & error) {
            fail(error);
            reply->message = error.what();
          }
        });
      disarm_ = create_service<std_srvs::srv::Trigger>(
        "~/disarm", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> reply) {
          armed_ = false;
          reply->success = true;
          reply->message = "Disarmed; no new follower moves will be sent";
        });
    }
    timer_ = create_wall_timer(50ms, [this]() {tick();});
    RCLCPP_INFO(get_logger(), "%s", enable_motion_ ?
      "Motion permitted but DISARMED; use ~/arm after the workspace is clear" :
      "Read-only; no motion or stepper release");
  }

private:
  using JointState = sensor_msgs::msg::JointState;
  using Publisher = rclcpp::Publisher<JointState>;
  using Trigger = std_srvs::srv::Trigger;
  static constexpr double max_excursion = 0.035;  // radians per axis, from armed reference
  static constexpr double max_step = 5 * radians_per_tick;  // per axis, per move

  void publish(const Publisher::SharedPtr & publisher, const JointPositions & values)
  {
    JointState msg;
    msg.header.stamp = now();
    msg.name = {"axis_a", "axis_b", "axis_c"};
    msg.position.assign(values.begin(), values.end());
    publisher->publish(msg);
  }

  static double relative(double value, double origin)
  {
    return std::remainder(value - origin, 2 * std::numbers::pi);
  }

  void tick()
  {
    if (faulted_) {
      return;
    }
    try {
      // Read the follower first. A follower write is only possible after a fresh
      // physical leader response on this same iteration, never a repeated ROS sample.
      const auto follower_ticks = follower_.read_encoders();
      const auto follower_now = follower_.to_positions(follower_ticks);
      publish(follower_pub_, follower_now);
      const auto leader_now = leader_.to_positions(leader_.read_encoders());
      publish(leader_pub_, leader_now);
      if (!armed_ || !rclcpp::ok()) {
        return;
      }

      JointPositions target{};
      for (size_t i = 0; i < target.size(); ++i) {
        const double leader_delta = relative(leader_now[i], leader_start_[i]);
        const double follower_delta = relative(follower_now[i], follower_start_[i]);
        if (std::abs(leader_delta) > max_excursion ||
          std::abs(follower_delta) > max_excursion + radians_per_tick)
        {
          armed_ = false;
          RCLCPP_WARN(get_logger(), "Joint left bench envelope; disarmed without sending a move");
          return;
        }
        target[i] = follower_start_[i] + std::clamp(
          follower_delta + std::clamp(leader_delta - follower_delta, -max_step, max_step),
          -max_excursion + radians_per_tick / 2, max_excursion - radians_per_tick / 2);
      }

      const auto target_ticks = follower_.to_ticks(target);
      bool move = false;
      for (size_t i = 0; i < target_ticks.size(); ++i) {
        const int distance = std::abs(target_ticks[i] - follower_ticks[i]);
        move = move || std::min(distance, ticks_per_turn - distance) >= 2;
      }
      if (move) {
        // A timeout/fault is latched. Never retry a move whose outcome is unknown.
        publish(target_pub_, follower_.to_positions(target_ticks));
        const auto actual = follower_.move_to_encoders(target_ticks, {}, 700ms);
        publish(follower_pub_, follower_.to_positions(actual));
      }
    } catch (const std::exception & error) {
      fail(error);
    }
  }

  void fail(const std::exception & error)
  {
    armed_ = false;
    faulted_ = true;
    RCLCPP_ERROR(get_logger(), "Serial fault; following disabled until restart: %s", error.what());
  }

  StockFirmware leader_;
  StockFirmware follower_;
  JointPositions leader_start_{};
  JointPositions follower_start_{};
  bool enable_motion_ = false;
  bool armed_ = false;
  bool faulted_ = false;
  Publisher::SharedPtr leader_pub_, follower_pub_, target_pub_;
  rclcpp::Service<Trigger>::SharedPtr arm_, disarm_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace dexarm

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<dexarm::TeleopPair>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("teleop_pair"), "%s", error.what());
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
