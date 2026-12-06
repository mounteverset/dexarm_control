#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace dexarm
{
using JointPositions = std::array<double, 3>;

struct JointLimits
{
  // Factory calibrated URDF limits for [bases, B_Rot-In_1, Join-In_2] (rad).
  JointPositions lower{-1.91986, -0.36, -0.60};
  JointPositions upper{1.91986, 1.50, 1.20};
  // Coupled elbow angle bounds matching dexarm_description/config/encoder_calibration.yaml.
  double elbow_min_angle = 0.6108652381980153;   // 35 deg
  double elbow_max_angle = 2.705260340591211;    // 155 deg
  double lower_arm_zero_angle = 1.496267580945714;
  double upper_arm_zero_angle = -0.3978742544234389;
  // Inward margin (~2.0 deg) so commanded targets stay comfortably inside DexArmSystem limits
  // even with real-arm encoder/stepper offset, gravity droop, or G0 chord deviation.
  double inward_margin = 0.035;
};

struct TeleopConfig
{
  JointLimits limits{};
  double align_max_velocity = 0.6;   // rad/s during initial convergence
  double track_max_velocity = 1.2;   // rad/s during live tracking
  double max_acceleration = 2.5;     // rad/s^2 smooth ramp limit
  double align_tolerance = 0.05;     // rad (~2.9 deg) measured convergence threshold
  double max_lead = 0.35;            // rad (~20 deg) anti-windup leash ahead of follower
  double deadband = 0.002;           // rad (~1.3 ticks) encoder jitter deadband
};

struct TeleopState
{
  bool initialized = false;
  bool converged = false;
  JointPositions command{};
  double current_speed = 0.0;
};

inline double elbow_angle(const JointPositions & q, const JointLimits & limits)
{
  const double theta1 = limits.lower_arm_zero_angle - q[1];
  const double theta2 = limits.upper_arm_zero_angle - q[2];
  return std::numbers::pi - (theta1 - theta2);
}

inline bool within_limits(
  const JointPositions & q, const JointLimits & limits, double margin = 0.0)
{
  for (size_t i = 0; i < q.size(); ++i) {
    if (!std::isfinite(q[i]) || q[i] < limits.lower[i] - margin || q[i] > limits.upper[i] + margin) {
      return false;
    }
  }
  const double gamma = elbow_angle(q, limits);
  return std::isfinite(gamma) &&
         gamma >= limits.elbow_min_angle - margin &&
         gamma <= limits.elbow_max_angle + margin;
}

inline double max_abs_diff(const JointPositions & a, const JointPositions & b)
{
  double worst = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {
    worst = std::max(worst, std::abs(a[i] - b[i]));
  }
  return worst;
}

inline JointPositions project_to_limits(const JointPositions & q, const JointLimits & limits)
{
  const double m = std::max(0.0, limits.inward_margin);
  JointPositions out{};
  for (size_t i = 0; i < out.size(); ++i) {
    const double lo = limits.lower[i] + m;
    const double hi = limits.upper[i] - m;
    const double safe = std::isfinite(q[i]) ? q[i] : 0.5 * (lo + hi);
    out[i] = std::clamp(safe, lo, hi);
  }

  const double lo1 = limits.lower[1] + m;
  const double hi1 = limits.upper[1] - m;
  const double lo2 = limits.lower[2] + m;
  const double hi2 = limits.upper[2] - m;
  const double g_min = limits.elbow_min_angle + m;
  const double g_max = limits.elbow_max_angle - m;
  const double gamma = elbow_angle(out, limits);

  if (gamma < g_min) {
    // gamma = pi - (l_zero - u_zero) + (q1 - q2), so increasing q1 - q2 increases gamma.
    const double need = g_min - gamma;
    const double h1 = std::max(0.0, hi1 - out[1]);
    const double h2 = std::max(0.0, out[2] - lo2);
    double d1 = std::min(0.5 * need, h1);
    double d2 = std::min(0.5 * need, h2);
    const double rem = need - (d1 + d2);
    if (rem > 0.0) {
      const double extra1 = std::min(rem, h1 - d1);
      d1 += extra1;
      d2 += std::min(rem - extra1, h2 - d2);
    }
    out[1] += d1;
    out[2] -= d2;
  } else if (gamma > g_max) {
    // Decreasing q1 - q2 decreases gamma.
    const double excess = gamma - g_max;
    const double h1 = std::max(0.0, out[1] - lo1);
    const double h2 = std::max(0.0, hi2 - out[2]);
    double d1 = std::min(0.5 * excess, h1);
    double d2 = std::min(0.5 * excess, h2);
    const double rem = excess - (d1 + d2);
    if (rem > 0.0) {
      const double extra1 = std::min(rem, h1 - d1);
      d1 += extra1;
      d2 += std::min(rem - extra1, h2 - d2);
    }
    out[1] -= d1;
    out[2] += d2;
  }

  out[1] = std::clamp(out[1], lo1, hi1);
  out[2] = std::clamp(out[2], lo2, hi2);
  return out;
}

inline JointPositions step_teleop(
  TeleopState & state,
  const JointPositions & leader_measured,
  const JointPositions & follower_measured,
  double dt,
  const TeleopConfig & cfg)
{
  const double safe_dt = std::clamp(dt, 0.005, 0.100);
  const auto goal = project_to_limits(leader_measured, cfg.limits);

  if (!state.initialized) {
    state.command = project_to_limits(follower_measured, cfg.limits);
    state.current_speed = 0.0;
    state.converged = max_abs_diff(goal, follower_measured) <= cfg.align_tolerance;
    state.initialized = true;
  } else if (!state.converged && max_abs_diff(goal, follower_measured) <= cfg.align_tolerance) {
    state.converged = true;
  }

  const JointPositions prev_cmd = state.command;
  JointPositions err{};
  double max_err = 0.0;
  for (size_t i = 0; i < err.size(); ++i) {
    err[i] = goal[i] - prev_cmd[i];
    max_err = std::max(max_err, std::abs(err[i]));
  }

  JointPositions next = prev_cmd;
  if (max_err <= cfg.deadband) {
    state.current_speed = std::max(0.0, state.current_speed - cfg.max_acceleration * safe_dt);
  } else {
    const double v_limit = state.converged ? cfg.track_max_velocity : cfg.align_max_velocity;
    const double v_needed = max_err / safe_dt;
    double v_step = 0.0;
    if (!state.converged) {
      // Smooth trapezoidal catch-up ramp so startup convergence has zero jerk or overshoot.
      const double v_accel = std::max(0.05, state.current_speed + cfg.max_acceleration * safe_dt);
      const double v_brake = std::max(0.05, std::sqrt(2.0 * cfg.max_acceleration * max_err));
      v_step = std::min({v_limit, v_needed, v_accel, v_brake});
    } else {
      // Responsive live tracking with bounded speed and gentle ramp on large jumps.
      const double v_accel = std::max(0.35, state.current_speed + cfg.max_acceleration * safe_dt);
      v_step = std::min({v_limit, v_needed, v_accel});
    }
    const double step_mag = std::min(max_err, v_step * safe_dt);
    const double scale = step_mag / max_err;
    for (size_t i = 0; i < next.size(); ++i) {
      next[i] = prev_cmd[i] + err[i] * scale;
    }
  }

  // Anti-windup lead leash: never let commanded setpoint run arbitrarily ahead of measured follower.
  if (cfg.max_lead > 0.0) {
    for (size_t i = 0; i < next.size(); ++i) {
      if (std::isfinite(follower_measured[i])) {
        next[i] = std::clamp(
          next[i], follower_measured[i] - cfg.max_lead, follower_measured[i] + cfg.max_lead);
      }
    }
  }

  state.command = project_to_limits(next, cfg.limits);
  state.current_speed = max_abs_diff(state.command, prev_cmd) / safe_dt;
  return state.command;
}
}  // namespace dexarm
