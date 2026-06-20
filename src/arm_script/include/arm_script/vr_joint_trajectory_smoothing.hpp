#pragma once

#include "arm_script/vr_redundant_ik.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace arm_script::vr_joint_trajectory
{

struct SmoothCommandConfig
{
  double dt = 0.02;
  double filter_alpha = 0.30;
  double max_joint_velocity = 1.5;
  double max_joint_acceleration = 1.2;
  double wrist_max_joint_acceleration = 0.9;
  double j3_hold_position_gain = 0.8;
  double j3_hold_max_velocity = 0.18;
  double j3_hold_deadband = 0.01;
  double j3_hold_position_error_threshold = 0.025;
  double j3_hold_rotation_error_threshold = 0.05;
};

inline double clampAbs(double value, double limit)
{
  if (limit <= 0.0) return value;
  return std::clamp(value, -limit, limit);
}

inline vr_redundancy::JointVec7d applyJ3Hold(
    const vr_redundancy::JointVec7d& desired_velocity,
    const vr_redundancy::JointVec7d& command_position,
    double j3_hold_position,
    double position_error_norm,
    double rotation_error_norm,
    const SmoothCommandConfig& cfg)
{
  vr_redundancy::JointVec7d out = desired_velocity;
  if (cfg.j3_hold_position_gain <= 0.0 || cfg.j3_hold_max_velocity <= 0.0) {
    return out;
  }

  const bool small_task_error =
      position_error_norm <= cfg.j3_hold_position_error_threshold &&
      rotation_error_norm <= cfg.j3_hold_rotation_error_threshold;
  if (!small_task_error) {
    return out;
  }

  const double error = j3_hold_position - command_position[2];
  if (std::abs(error) <= cfg.j3_hold_deadband) {
    out[2] = 0.0;
    return out;
  }

  out[2] = clampAbs(cfg.j3_hold_position_gain * error, cfg.j3_hold_max_velocity);
  return out;
}

inline vr_redundancy::JointVec7d rateLimitVelocity(
    const vr_redundancy::JointVec7d& desired_velocity,
    const vr_redundancy::JointVec7d& previous_velocity,
    const SmoothCommandConfig& cfg)
{
  vr_redundancy::JointVec7d out = previous_velocity;
  const double dt = cfg.dt > 0.0 ? cfg.dt : 0.02;
  for (int i = 0; i < 7; ++i) {
    const bool wrist = i >= 3;
    const double accel = wrist && cfg.wrist_max_joint_acceleration > 0.0
        ? cfg.wrist_max_joint_acceleration
        : cfg.max_joint_acceleration;
    const double max_delta = accel > 0.0 ? accel * dt : std::numeric_limits<double>::infinity();
    const double delta = std::clamp(desired_velocity[i] - previous_velocity[i], -max_delta, max_delta);
    out[i] = previous_velocity[i] + delta;
    out[i] = clampAbs(out[i], cfg.max_joint_velocity);
  }
  return out;
}

inline vr_redundancy::JointVec7d lowPassVelocity(
    const vr_redundancy::JointVec7d& desired_velocity,
    const vr_redundancy::JointVec7d& previous_velocity,
    double alpha)
{
  const double a = std::clamp(alpha, 0.0, 1.0);
  return previous_velocity + a * (desired_velocity - previous_velocity);
}

inline vr_redundancy::JointVec7d integratePosition(
    const vr_redundancy::JointVec7d& command_position,
    const vr_redundancy::JointVec7d& velocity,
    const vr_redundancy::SolverConfig& solver_cfg,
    double dt)
{
  vr_redundancy::JointVec7d out = command_position + velocity * dt;
  for (int i = 0; i < 7; ++i) {
    const double lower = solver_cfg.joint_lower_limits[i];
    const double upper = solver_cfg.joint_upper_limits[i];
    if (lower < upper) {
      out[i] = std::clamp(out[i], lower, upper);
    }
  }
  return out;
}

}  // namespace arm_script::vr_joint_trajectory
