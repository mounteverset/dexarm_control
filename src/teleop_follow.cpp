#include "teleop_math.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace dexarm
{
namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

const std::array<std::string, 3> kJointNames{"bases", "B_Rot-In_1", "Join-In_2"};

bool extract_joints(const sensor_msgs::msg::JointState & msg, JointPositions & out)
{
  if (msg.name.size() != msg.position.size()) {
    return false;
  }
  std::array<bool, 3> found{false, false, false};
  for (size_t i = 0; i < msg.name.size(); ++i) {
    for (size_t j = 0; j < kJointNames.size(); ++j) {
      if (msg.name[i] == kJointNames[j]) {
        const double value = msg.position[i];
        if (!std::isfinite(value)) {
          return false;
        }
        out[j] = value;
        found[j] = true;
      }
    }
  }
  return found[0] && found[1] && found[2];
}
}  // namespace

// Lightweight calibrated joint-space teleop node bridging two independent
// ros2_control DexArmSystem drivers (leader read-only, follower position-controlled).
class TeleopFollowNode final : public rclcpp::Node
{
public:
  TeleopFollowNode() : Node("teleop_follow")
  {
    const auto leader_topic =
      declare_parameter<std::string>("leader_joint_states_topic", "leader/joint_states");
    const auto follower_topic =
      declare_parameter<std::string>("follower_joint_states_topic", "follower/joint_states");
    const auto command_topic = declare_parameter<std::string>(
      "follower_command_topic", "follower/joint_position_controller/commands");
    const auto target_topic =
      declare_parameter<std::string>("follower_target_topic", "follower/teleop_target");

    enable_motion_ = declare_parameter<bool>("enable_motion", true);
    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 33.333);
    leader_timeout_sec_ = declare_parameter<double>("leader_timeout_sec", 0.5);
    follower_timeout_sec_ = declare_parameter<double>("follower_timeout_sec", 1.0);

    config_.align_max_velocity = declare_parameter<double>("align_max_velocity", 0.6);
    config_.track_max_velocity = declare_parameter<double>("track_max_velocity", 1.2);
    config_.max_acceleration = declare_parameter<double>("max_acceleration", 2.5);
    config_.align_tolerance = declare_parameter<double>("align_tolerance", 0.05);
    config_.max_lead = declare_parameter<double>("max_lead", 0.35);
    config_.deadband = declare_parameter<double>("deadband", 0.002);

    if (control_rate_hz_ <= 0.0 || leader_timeout_sec_ <= 0.0 || follower_timeout_sec_ <= 0.0 ||
      config_.align_max_velocity <= 0.0 || config_.track_max_velocity <= 0.0 ||
      config_.max_acceleration <= 0.0 || config_.align_tolerance <= 0.0 ||
      config_.max_lead <= 0.0 || config_.deadband < 0.0)
    {
      throw std::runtime_error("teleop_follow parameters must be positive");
    }

    leader_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      leader_topic, rclcpp::QoS(10),
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {on_leader(*msg);});
    follower_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      follower_topic, rclcpp::QoS(10),
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {on_follower(*msg);});

    cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(command_topic, 10);
    target_pub_ = create_publisher<sensor_msgs::msg::JointState>(target_topic, 10);

    const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(1.0 / control_rate_hz_));
    timer_ = create_wall_timer(
      std::max(period, 5ms), [this]() {tick();});

    RCLCPP_INFO(
      get_logger(),
      "teleop_follow ready (enable_motion=%s, align_vel=%.2f rad/s, track_vel=%.2f rad/s, "
      "max_lead=%.2f rad)",
      enable_motion_ ? "true" : "false",
      config_.align_max_velocity, config_.track_max_velocity, config_.max_lead);
  }

private:
  void on_leader(const sensor_msgs::msg::JointState & msg)
  {
    JointPositions parsed{};
    if (extract_joints(msg, parsed)) {
      leader_pos_ = parsed;
      leader_rx_time_ = Clock::now();
      leader_valid_ = true;
      leader_ever_seen_ = true;
    } else {
      // Non-finite values signal stale or faulted hardware from DexArmSystem::read().
      leader_valid_ = false;
    }
  }

  void on_follower(const sensor_msgs::msg::JointState & msg)
  {
    JointPositions parsed{};
    if (extract_joints(msg, parsed)) {
      follower_pos_ = parsed;
      follower_rx_time_ = Clock::now();
      follower_valid_ = true;
      follower_ever_seen_ = true;
    } else {
      follower_valid_ = false;
    }
  }

  void latch_fault(const std::string & reason)
  {
    if (!faulted_) {
      faulted_ = true;
      RCLCPP_ERROR(
        get_logger(),
        "Teleop fault latched (%s); stopping follower commands until restart",
        reason.c_str());
    }
  }

  void tick()
  {
    if (faulted_ || !enable_motion_ || !rclcpp::ok()) {
      return;
    }

    const auto now = Clock::now();

    if (!leader_ever_seen_ || !follower_ever_seen_ || cmd_pub_->get_subscription_count() == 0) {
      if (now - last_wait_log_ >= 2s) {
        last_wait_log_ = now;
        RCLCPP_INFO(
          get_logger(),
          "Waiting for bring-up (leader=%s, follower=%s, follower_controller_subs=%zu)",
          leader_ever_seen_ ? "ok" : "pending",
          follower_ever_seen_ ? "ok" : "pending",
          cmd_pub_->get_subscription_count());
      }
      return;
    }

    const double leader_age = std::chrono::duration<double>(now - leader_rx_time_).count();
    if (leader_age > leader_timeout_sec_) {
      latch_fault("leader joint state stale/lost for " + std::to_string(leader_age) + " s");
      return;
    }
    const double follower_age = std::chrono::duration<double>(now - follower_rx_time_).count();
    if (follower_age > follower_timeout_sec_) {
      latch_fault("follower joint state stale/lost for " + std::to_string(follower_age) + " s");
      return;
    }

    if (!leader_valid_ || !follower_valid_) {
      return;
    }

    const double dt = (last_step_time_ == Clock::time_point{}) ?
      (1.0 / control_rate_hz_) :
      std::chrono::duration<double>(now - last_step_time_).count();
    last_step_time_ = now;

    const bool was_initialized = state_.initialized;
    const bool was_converged = state_.converged;
    const auto target = step_teleop(state_, leader_pos_, follower_pos_, dt, config_);

    if (!was_initialized) {
      RCLCPP_INFO(
        get_logger(),
        "Teleop active (%s): leader=[%.3f, %.3f, %.3f], follower=[%.3f, %.3f, %.3f]",
        state_.converged ? "already converged; tracking" : "converging to leader",
        leader_pos_[0], leader_pos_[1], leader_pos_[2],
        follower_pos_[0], follower_pos_[1], follower_pos_[2]);
    } else if (!was_converged && state_.converged) {
      RCLCPP_INFO(
        get_logger(),
        "Follower converged to leader pose; live joint tracking active");
    }

    std_msgs::msg::Float64MultiArray cmd_msg;
    cmd_msg.data.assign(target.begin(), target.end());
    cmd_pub_->publish(cmd_msg);

    sensor_msgs::msg::JointState target_msg;
    target_msg.header.stamp = this->now();
    target_msg.name.assign(kJointNames.begin(), kJointNames.end());
    target_msg.position.assign(target.begin(), target.end());
    target_pub_->publish(target_msg);
  }

  TeleopConfig config_{};
  TeleopState state_{};
  bool enable_motion_ = true;
  bool faulted_ = false;
  double control_rate_hz_ = 33.333;
  double leader_timeout_sec_ = 0.5;
  double follower_timeout_sec_ = 1.0;

  JointPositions leader_pos_{};
  JointPositions follower_pos_{};
  Clock::time_point leader_rx_time_{};
  Clock::time_point follower_rx_time_{};
  Clock::time_point last_step_time_{};
  Clock::time_point last_wait_log_{};
  bool leader_valid_ = false;
  bool follower_valid_ = false;
  bool leader_ever_seen_ = false;
  bool follower_ever_seen_ = false;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr leader_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr follower_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr target_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace dexarm

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<dexarm::TeleopFollowNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("teleop_follow"), "%s", error.what());
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
