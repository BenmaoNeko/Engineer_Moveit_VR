#include <array>
#include <cstdint>
#include <linux/can.h>

#include <gtest/gtest.h>

#include "rcia_engineer_chassis/chassis_control.hpp"

namespace rcia_engineer_chassis
{
namespace
{

TEST(MecanumControl, UsesEmbeddedWheelSignConvention)
{
  const MecanumGeometry geometry{0.274, 0.075};

  const auto forward = computeMecanumTargets(1.0, 0.0, 0.0, geometry);
  EXPECT_LT(forward[0], 0.0);
  EXPECT_GT(forward[1], 0.0);
  EXPECT_GT(forward[2], 0.0);
  EXPECT_LT(forward[3], 0.0);

  const auto left = computeMecanumTargets(0.0, 1.0, 0.0, geometry);
  EXPECT_GT(left[0], 0.0);
  EXPECT_GT(left[1], 0.0);
  EXPECT_LT(left[2], 0.0);
  EXPECT_LT(left[3], 0.0);

  const auto yaw = computeMecanumTargets(0.0, 0.0, 1.0, geometry);
  EXPECT_GT(yaw[0], 0.0);
  EXPECT_GT(yaw[1], 0.0);
  EXPECT_GT(yaw[2], 0.0);
  EXPECT_GT(yaw[3], 0.0);
}

TEST(DjiC620Protocol, PacksCurrentFrameAsBigEndianInt16)
{
  const can_frame frame = packDjiCurrentFrame({100, -100, 800, -800});

  EXPECT_EQ(frame.can_id, 0x200U);
  EXPECT_EQ(frame.can_dlc, 8U);
  const std::array<uint8_t, 8> expected{0x00, 0x64, 0xff, 0x9c, 0x03, 0x20, 0xfc, 0xe0};
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(frame.data[i], expected[i]) << "byte " << i;
  }
}

TEST(DjiC620Protocol, ParsesFeedbackFrame)
{
  can_frame frame{};
  frame.can_id = 0x201;
  frame.can_dlc = 8;
  frame.data[0] = 0x10;
  frame.data[1] = 0x62;
  frame.data[2] = 0x00;
  frame.data[3] = 0x00;
  frame.data[4] = 0x00;
  frame.data[5] = 0x2c;
  frame.data[6] = 0x1a;

  const auto feedback = parseDjiFeedback(frame);
  ASSERT_TRUE(feedback.has_value());
  EXPECT_EQ(feedback->motor_index, 0);
  EXPECT_EQ(feedback->angle_raw, 0x1062);
  EXPECT_EQ(feedback->rpm, 0);
  EXPECT_EQ(feedback->current_raw, 44);
  EXPECT_EQ(feedback->temperature_c, 0x1a);
}

TEST(ControlSafety, AppliesDeadbandAndOutputClamp)
{
  EXPECT_EQ(applyDeadband(0.03, 0.08), 0.0);
  EXPECT_GT(applyDeadband(0.5, 0.08), 0.0);

  PidState state{};
  const PidGains gains{10.0, 0.0, 0.0, 500.0, 1000.0};
  const int16_t output = runPid(500.0, 0.0, 0.01, gains, state);
  EXPECT_EQ(output, 1000);
}

}  // namespace
}  // namespace rcia_engineer_chassis
