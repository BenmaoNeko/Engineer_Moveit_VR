#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Geometry>

namespace arm_script::vr_pose_follow
{

inline Eigen::Matrix3d vrTranslationToBaseMatrix()
{
  Eigen::Matrix3d transform;
  transform << 0.0, 1.0, 0.0,
                -1.0, 0.0, 0.0,
                0.0, 0.0, 1.0;
  return transform;
}

inline Eigen::Matrix3d vrOrientationToBaseRotation()
{
  Eigen::Matrix3d rotation;
  rotation << 1.0, 0.0, 0.0,
              0.0, 1.0, 0.0,
              0.0, 0.0, 1.0;
  return rotation;
}

inline Eigen::Vector3d clampNorm(const Eigen::Vector3d& value, const double max_norm)
{
  if (max_norm <= 0.0) {
    return value;
  }

  const double norm = value.norm();
  if (norm <= max_norm || norm < 1e-12) {
    return value;
  }

  return value * (max_norm / norm);
}

inline Eigen::Vector3d applyDeadband(const Eigen::Vector3d& value, const double deadband)
{
  if (deadband > 0.0 && value.norm() < deadband) {
    return Eigen::Vector3d::Zero();
  }
  return value;
}

inline Eigen::Vector3d targetPositionFromVrDelta(
    const Eigen::Vector3d& tcp_start_base,
    const Eigen::Vector3d& vr_start,
    const Eigen::Vector3d& vr_current,
    const double linear_scale,
    const double max_follow_translation)
{
  const Eigen::Vector3d base_delta = vrTranslationToBaseMatrix() * (vr_current - vr_start) * linear_scale;
  return tcp_start_base + clampNorm(base_delta, max_follow_translation);
}

inline Eigen::Quaterniond normalizedShortest(Eigen::Quaterniond quat)
{
  quat.normalize();
  if (quat.w() < 0.0) {
    quat.coeffs() *= -1.0;
  }
  return quat;
}

inline Eigen::Quaterniond baseGripOrientationFromVr(const Eigen::Quaterniond& vr_grip_orientation)
{
  Eigen::Quaterniond grip = vr_grip_orientation;
  grip.normalize();
  return Eigen::Quaterniond(vrOrientationToBaseRotation() * grip.toRotationMatrix()).normalized();
}

inline Eigen::Quaterniond gripToTcpOffset(
    const Eigen::Quaterniond& base_grip_start,
    const Eigen::Quaterniond& base_tcp_start)
{
  return (base_grip_start.normalized().inverse() * base_tcp_start.normalized()).normalized();
}

inline Eigen::Quaterniond targetOrientationFromGrip(
    const Eigen::Quaterniond& base_grip_current,
    const Eigen::Quaterniond& grip_to_tcp_offset)
{
  return (base_grip_current.normalized() * grip_to_tcp_offset.normalized()).normalized();
}

inline Eigen::Vector3d rotationVectorFromOrientationError(
    const Eigen::Quaterniond& target,
    const Eigen::Quaterniond& current)
{
  Eigen::Quaterniond error = target.normalized() * current.normalized().inverse();
  error = normalizedShortest(error);

  const Eigen::Vector3d vec(error.x(), error.y(), error.z());
  const double sin_half = vec.norm();
  if (sin_half < 1e-12) {
    return Eigen::Vector3d::Zero();
  }

  double angle = 2.0 * std::atan2(sin_half, error.w());
  if (angle > M_PI) {
    angle -= 2.0 * M_PI;
  } else if (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }

  return vec.normalized() * angle;
}

inline Eigen::Vector3d linearVelocityFromPositionError(
    const Eigen::Vector3d& target,
    const Eigen::Vector3d& current,
    const double gain,
    const double max_speed,
    const double deadband)
{
  const Eigen::Vector3d error = applyDeadband(target - current, deadband);
  return clampNorm(error * gain, max_speed);
}

inline Eigen::Vector3d angularVelocityFromOrientationError(
    const Eigen::Quaterniond& target,
    const Eigen::Quaterniond& current,
    const double gain,
    const double max_speed,
    const double deadband)
{
  const Eigen::Vector3d error = applyDeadband(rotationVectorFromOrientationError(target, current), deadband);
  return clampNorm(error * gain, max_speed);
}

inline Eigen::Vector3d normalizeToUnitlessServo(
    const Eigen::Vector3d& velocity,
    const double servo_scale,
    const double component_deadband)
{
  if (servo_scale <= 0.0) {
    return Eigen::Vector3d::Zero();
  }

  Eigen::Vector3d normalized = velocity / servo_scale;
  for (Eigen::Index i = 0; i < normalized.size(); ++i) {
    normalized[i] = std::clamp(normalized[i], -1.0, 1.0);
    if (std::abs(normalized[i]) < component_deadband) {
      normalized[i] = 0.0;
    }
  }
  return normalized;
}

inline double angularDistance(const Eigen::Quaterniond& lhs, const Eigen::Quaterniond& rhs)
{
  return rotationVectorFromOrientationError(lhs, rhs).norm();
}

}  // namespace arm_script::vr_pose_follow
