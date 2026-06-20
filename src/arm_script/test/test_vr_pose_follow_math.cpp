#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include "arm_script/vr_pose_follow_math.hpp"

namespace arm_script::vr_pose_follow
{
namespace
{
TEST(VrPoseFollowMath, BuildsScaledTargetPositionInBaseFrame)
{
  const Eigen::Vector3d tcp_start(1.0, 2.0, 3.0);
  const Eigen::Vector3d vr_start(0.0, 0.0, 0.0);
  const Eigen::Vector3d vr_current(0.10, 0.20, -0.05);

  const Eigen::Vector3d target = targetPositionFromVrDelta(
      tcp_start, vr_start, vr_current, 2.0, 10.0);

  // Real Pico calibration from arm-side observation:
  //   Pico +Y (hand forward) -> base +X
  //   Pico +X (hand left)    -> base -Y
  //   Pico +Z (hand up)      -> base +Z
  EXPECT_NEAR(target.x(), 1.40, 1e-9);
  EXPECT_NEAR(target.y(), 1.80, 1e-9);
  EXPECT_NEAR(target.z(), 2.90, 1e-9);
}

TEST(VrPoseFollowMath, MapsObservedPicoRollAndPitchToMatchingBaseAxes)
{
  const Eigen::Quaterniond base_grip_start = baseGripOrientationFromVr(Eigen::Quaterniond::Identity());
  const Eigen::Quaterniond grip_to_tcp = gripToTcpOffset(base_grip_start, Eigen::Quaterniond::Identity());

  // Real Pico observation:
  //   physical hand roll  appears on Pico +X
  //   physical hand pitch appears on Pico +Y
  const Eigen::Quaterniond vr_roll(Eigen::AngleAxisd(M_PI / 6.0, Eigen::Vector3d::UnitX()));
  const Eigen::Quaterniond target_roll = targetOrientationFromGrip(baseGripOrientationFromVr(vr_roll), grip_to_tcp);
  const Eigen::Vector3d roll_vec = rotationVectorFromOrientationError(target_roll, Eigen::Quaterniond::Identity());

  EXPECT_GT(roll_vec.x(), 0.0);
  EXPECT_NEAR(roll_vec.y(), 0.0, 1e-9);
  EXPECT_NEAR(roll_vec.z(), 0.0, 1e-9);

  const Eigen::Quaterniond vr_pitch(Eigen::AngleAxisd(M_PI / 6.0, Eigen::Vector3d::UnitY()));
  const Eigen::Quaterniond target_pitch = targetOrientationFromGrip(baseGripOrientationFromVr(vr_pitch), grip_to_tcp);
  const Eigen::Vector3d pitch_vec = rotationVectorFromOrientationError(target_pitch, Eigen::Quaterniond::Identity());

  EXPECT_NEAR(pitch_vec.x(), 0.0, 1e-9);
  EXPECT_GT(pitch_vec.y(), 0.0);
  EXPECT_NEAR(pitch_vec.z(), 0.0, 1e-9);
}

TEST(VrPoseFollowMath, ClampsTargetPositionDisplacement)
{
  const Eigen::Vector3d tcp_start(0.0, 0.0, 0.0);
  const Eigen::Vector3d vr_start(0.0, 0.0, 0.0);
  const Eigen::Vector3d vr_current(1.0, 0.0, 0.0);

  const Eigen::Vector3d target = targetPositionFromVrDelta(
      tcp_start, vr_start, vr_current, 3.0, 0.2);

  EXPECT_NEAR(target.norm(), 0.2, 1e-9);
}

TEST(VrPoseFollowMath, KeepsTcpOffsetWhenBindingGripOrientation)
{
  const Eigen::Quaterniond grip_start(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()));
  const Eigen::Quaterniond tcp_start(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitX()));
  const Eigen::Quaterniond offset = gripToTcpOffset(grip_start, tcp_start);

  const Eigen::Quaterniond grip_current(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitY()));
  const Eigen::Quaterniond target = targetOrientationFromGrip(grip_current, offset);
  const Eigen::Quaterniond expected = grip_current * grip_start.inverse() * tcp_start;

  EXPECT_NEAR(std::abs(target.dot(expected)), 1.0, 1e-9);
}

TEST(VrPoseFollowMath, ComputesShortestAngularVelocityCommand)
{
  const Eigen::Quaterniond current = Eigen::Quaterniond::Identity();
  const Eigen::Quaterniond target(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()));

  const Eigen::Vector3d command = angularVelocityFromOrientationError(
      target, current, 2.0, 10.0, 0.0);

  EXPECT_NEAR(command.x(), 0.0, 1e-9);
  EXPECT_NEAR(command.y(), 0.0, 1e-9);
  EXPECT_NEAR(command.z(), M_PI, 1e-9);
}

TEST(VrPoseFollowMath, NormalizesAndClampsServoCommand)
{
  const Eigen::Vector3d normalized = normalizeToUnitlessServo(
      Eigen::Vector3d(0.5, -2.0, 0.01), 1.0, 0.02);

  EXPECT_NEAR(normalized.x(), 0.5, 1e-9);
  EXPECT_NEAR(normalized.y(), -1.0, 1e-9);
  EXPECT_NEAR(normalized.z(), 0.0, 1e-9);
}
}  // namespace
}  // namespace arm_script::vr_pose_follow
