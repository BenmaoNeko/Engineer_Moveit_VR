#include <gtest/gtest.h>

#include "arm_script/vr_joint_trajectory_smoothing.hpp"

using arm_script::vr_joint_trajectory::SmoothCommandConfig;
using arm_script::vr_joint_trajectory::applyJ3Hold;
using arm_script::vr_joint_trajectory::integratePosition;
using arm_script::vr_joint_trajectory::lowPassVelocity;
using arm_script::vr_joint_trajectory::rateLimitVelocity;
using arm_script::vr_redundancy::JointVec7d;
using arm_script::vr_redundancy::SolverConfig;

TEST(VrJointTrajectorySmoothing, RateLimitPreventsSingleCycleWristFlip)
{
  SmoothCommandConfig cfg;
  cfg.dt = 0.02;
  cfg.max_joint_acceleration = 2.0;
  cfg.wrist_max_joint_acceleration = 1.0;
  cfg.max_joint_velocity = 3.0;

  JointVec7d previous = JointVec7d::Zero();
  previous[4] = 1.0;
  JointVec7d desired = JointVec7d::Zero();
  desired[4] = -1.0;

  const JointVec7d limited = rateLimitVelocity(desired, previous, cfg);

  EXPECT_DOUBLE_EQ(limited[4], 0.98);
}

TEST(VrJointTrajectorySmoothing, LowPassVelocityUsesClampedAlpha)
{
  JointVec7d previous = JointVec7d::Zero();
  previous[5] = 1.0;
  JointVec7d desired = JointVec7d::Zero();
  desired[5] = -1.0;

  const JointVec7d filtered = lowPassVelocity(desired, previous, 0.25);

  EXPECT_DOUBLE_EQ(filtered[5], 0.5);
}

TEST(VrJointTrajectorySmoothing, J3HoldOverridesSmallErrorDrift)
{
  SmoothCommandConfig cfg;
  cfg.j3_hold_position_gain = 2.0;
  cfg.j3_hold_max_velocity = 0.2;
  cfg.j3_hold_deadband = 0.01;
  cfg.j3_hold_position_error_threshold = 0.03;
  cfg.j3_hold_rotation_error_threshold = 0.06;

  JointVec7d desired = JointVec7d::Zero();
  desired[2] = -0.4;
  JointVec7d command_position = JointVec7d::Zero();
  command_position[2] = -0.05;

  const JointVec7d held = applyJ3Hold(desired, command_position, 0.0, 0.01, 0.02, cfg);

  EXPECT_DOUBLE_EQ(held[2], 0.1);
}

TEST(VrJointTrajectorySmoothing, J3HoldLeavesLargeTaskMotionAvailable)
{
  SmoothCommandConfig cfg;
  JointVec7d desired = JointVec7d::Zero();
  desired[2] = -0.4;
  JointVec7d command_position = JointVec7d::Zero();
  command_position[2] = -0.05;

  const JointVec7d held = applyJ3Hold(desired, command_position, 0.0, 0.10, 0.20, cfg);

  EXPECT_DOUBLE_EQ(held[2], -0.4);
}

TEST(VrJointTrajectorySmoothing, IntegratePositionRespectsJointLimits)
{
  SolverConfig solver_cfg;
  solver_cfg.joint_lower_limits[2] = -1.0;
  solver_cfg.joint_upper_limits[2] = 0.2;

  JointVec7d command_position = JointVec7d::Zero();
  command_position[2] = 0.19;
  JointVec7d velocity = JointVec7d::Zero();
  velocity[2] = 2.0;

  const JointVec7d next = integratePosition(command_position, velocity, solver_cfg, 0.02);

  EXPECT_DOUBLE_EQ(next[2], 0.2);
}
