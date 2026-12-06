#include "teleop_math.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

using dexarm::JointLimits;
using dexarm::JointPositions;
using dexarm::TeleopConfig;
using dexarm::TeleopState;
using dexarm::elbow_angle;
using dexarm::max_abs_diff;
using dexarm::project_to_limits;
using dexarm::step_teleop;
using dexarm::within_limits;

TEST(TeleopMathUnit, ProjectsBoxAndCoupledElbowLimitsCleanly)
{
  const JointLimits limits{};

  // Interior home pose stays unchanged.
  const JointPositions home{0.0, 0.58, 0.51};
  EXPECT_TRUE(within_limits(home, limits));
  const auto p_home = project_to_limits(home, limits);
  EXPECT_NEAR(max_abs_diff(p_home, home), 0.0, 1e-12);

  // Out-of-box limits project strictly inside [lower, upper].
  const auto p_box = project_to_limits({3.0, -1.0, 2.0}, limits);
  EXPECT_TRUE(within_limits(p_box, limits, 0.0));
  EXPECT_LT(p_box[0], limits.upper[0]);

  // Coupled elbow too small (< 35 deg): low B_Rot-In_1 and high Join-In_2.
  const JointPositions tight_elbow{0.2, -0.35, 1.15};
  EXPECT_LT(elbow_angle(tight_elbow, limits), limits.elbow_min_angle);
  const auto p_tight = project_to_limits(tight_elbow, limits);
  EXPECT_TRUE(within_limits(p_tight, limits, 0.0));
  EXPECT_GE(elbow_angle(p_tight, limits), limits.elbow_min_angle + limits.inward_margin - 1e-9);

  // Coupled elbow too large (> 155 deg): high B_Rot-In_1 and low Join-In_2.
  const JointPositions wide_elbow{-0.3, 1.48, -0.58};
  EXPECT_GT(elbow_angle(wide_elbow, limits), limits.elbow_max_angle);
  const auto p_wide = project_to_limits(wide_elbow, limits);
  EXPECT_TRUE(within_limits(p_wide, limits, 0.0));
  EXPECT_LE(elbow_angle(p_wide, limits), limits.elbow_max_angle - limits.inward_margin + 1e-9);

  // Non-finite input produces a finite, valid point.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto p_nan = project_to_limits({nan, 0.5, 0.5}, limits);
  EXPECT_TRUE(within_limits(p_nan, limits, 0.0));
}

TEST(TeleopMathUnit, ConvergesSmoothlyWithLeadLeashAndTracksMovingLeader)
{
  TeleopConfig cfg{};
  TeleopState state{};

  const double dt = 0.03;
  JointPositions leader{1.10, 0.15, 0.75};
  JointPositions follower{-0.30, 0.75, 0.25};

  // First step starts from follower and respects align_max_velocity + lead leash.
  const auto first_cmd = step_teleop(state, leader, follower, dt, cfg);
  EXPECT_FALSE(state.converged);
  EXPECT_LE(max_abs_diff(first_cmd, follower), cfg.align_max_velocity * dt + 1e-9);
  EXPECT_TRUE(within_limits(first_cmd, cfg.limits, 0.0));

  // If follower is frozen/lagging, lead leash prevents unbounded command windup.
  for (int i = 0; i < 60; ++i) {
    const auto cmd = step_teleop(state, leader, follower, dt, cfg);
    EXPECT_LE(max_abs_diff(cmd, follower), cfg.max_lead + 1e-6);
    EXPECT_FALSE(state.converged);
  }

  // Now let follower track commanded pose with slight lag while leader is also moving.
  for (int i = 0; i < 200; ++i) {
    if (i < 40) {
      leader[0] -= 0.005;  // Leader moving during catch-up
    }
    const auto prev = state.command;
    const auto cmd = step_teleop(state, leader, follower, dt, cfg);
    const double max_v = state.converged ? cfg.track_max_velocity : cfg.align_max_velocity;
    EXPECT_LE(max_abs_diff(cmd, prev), max_v * dt + 1e-6);
    EXPECT_TRUE(within_limits(cmd, cfg.limits, 0.0));
    for (size_t j = 0; j < 3; ++j) {
      follower[j] += 0.6 * (cmd[j] - follower[j]);
    }
  }
  EXPECT_TRUE(state.converged);
  EXPECT_LT(max_abs_diff(follower, leader), 0.01);
}

TEST(TeleopMathUnit, DeadbandSuppressesEncoderJitter)
{
  TeleopConfig cfg{};
  TeleopState state{};
  const JointPositions pose{0.2, 0.58, 0.51};
  const auto cmd0 = step_teleop(state, pose, pose, 0.03, cfg);
  EXPECT_TRUE(state.converged);

  // +/- 1 encoder tick (~0.0015 rad < 0.002 rad deadband) must not move command.
  const JointPositions noisy{pose[0] + 0.0015, pose[1] - 0.0015, pose[2] + 0.001};
  const auto cmd1 = step_teleop(state, noisy, pose, 0.03, cfg);
  EXPECT_DOUBLE_EQ(cmd1[0], cmd0[0]);
  EXPECT_DOUBLE_EQ(cmd1[1], cmd0[1]);
  EXPECT_DOUBLE_EQ(cmd1[2], cmd0[2]);
}
