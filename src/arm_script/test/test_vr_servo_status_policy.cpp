#include "arm_script/vr_servo_status_policy.hpp"

#include <gtest/gtest.h>

namespace
{

using arm_script::vr_servo::ServoStopAction;
using arm_script::vr_servo::classifyServoStatus;

TEST(VrServoStatusPolicyTest, JointBoundContinuesSoOperatorCanRecover)
{
  EXPECT_EQ(classifyServoStatus(5), ServoStopAction::ContinueTracking);
}

TEST(VrServoStatusPolicyTest, SingularityAndCollisionHaltsStillFaultUntilTriggerRelease)
{
  EXPECT_EQ(classifyServoStatus(2), ServoStopAction::FaultUntilTriggerRelease);
  EXPECT_EQ(classifyServoStatus(4), ServoStopAction::FaultUntilTriggerRelease);
}

TEST(VrServoStatusPolicyTest, NonHaltingStatusesContinueTracking)
{
  EXPECT_EQ(classifyServoStatus(0), ServoStopAction::ContinueTracking);
  EXPECT_EQ(classifyServoStatus(1), ServoStopAction::ContinueTracking);
  EXPECT_EQ(classifyServoStatus(3), ServoStopAction::ContinueTracking);
  EXPECT_EQ(classifyServoStatus(6), ServoStopAction::ContinueTracking);
}

}  // namespace
