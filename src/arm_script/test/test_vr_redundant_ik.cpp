// vr_redundant_ik 单元测试
//
// 覆盖 4 个关键性质：
//   (A) 任务追踪：弱阻尼 + W=I + nullspace=0 时, J·q_dot ≈ x_dot
//   (B) 零空间不干扰任务：开启 nullspace 后, J·q_dot 仍接近 x_dot (阻尼项引入小误差)
//   (C) 居中方向正确：q5 正偏 → gradient[j5] 为负
//   (D) 软限位方向正确：q5 贴近上限 → gradient[j5] 为负

#include <gtest/gtest.h>
#include "arm_script/vr_redundant_ik.hpp"

using arm_script::vr_redundancy::Jacobian67d;
using arm_script::vr_redundancy::JointVec7d;
using arm_script::vr_redundancy::TaskVec6d;
using arm_script::vr_redundancy::SolverConfig;
using arm_script::vr_redundancy::solveRedundantIk;
using arm_script::vr_redundancy::buildNullspaceGradient;
using arm_script::vr_redundancy::applyJointLimitVelocityClamp;
using arm_script::vr_redundancy::normalizeToUnitless;

namespace
{

// 构造一个行满秩 (rank=6) 的 6x7 Jacobian。用确定的"伪随机"数，避免偶然奇异。
Jacobian67d makeFullRankJacobian()
{
  Jacobian67d J;
  J <<
    1.0, 0.2, 0.0, 0.1, 0.0, 0.3, 0.0,
    0.0, 1.0, 0.1, 0.0, 0.2, 0.0, 0.4,
    0.0, 0.0, 1.0, 0.3, 0.0, 0.1, 0.0,
    0.2, 0.0, 0.0, 1.0, 0.0, 0.0, 0.1,
    0.0, 0.3, 0.0, 0.0, 1.0, 0.2, 0.0,
    0.0, 0.0, 0.4, 0.0, 0.0, 1.0, 0.3;
  return J;
}

SolverConfig zeroNullspaceConfig()
{
  SolverConfig c;
  c.damping_lambda = 1e-4;  // 极小阻尼 → 任务追踪精度高
  c.joint_cost_weights.setOnes();
  c.nullspace.j5_center_gain = 0.0;
  c.nullspace.j6_center_gain = 0.0;
  c.nullspace.j5_j6_pair_gain = 0.0;
  c.nullspace.j4_center_gain = 0.0;
  c.nullspace.j7_center_gain = 0.0;
  c.nullspace.j4_j7_pair_gain = 0.0;
  c.nullspace.limit_avoid_gain = 0.0;
  c.max_joint_velocity = 1e9;  // 关闭限幅，避免影响追踪精度
  return c;
}

}  // namespace

// (A) 任务追踪
TEST(VrRedundantIk, TaskTrackingWithoutNullspace)
{
  const Jacobian67d J = makeFullRankJacobian();
  const JointVec7d q  = JointVec7d::Zero();
  TaskVec6d x_dot;
  x_dot << 0.10, -0.05, 0.02, 0.01, -0.02, 0.03;

  const SolverConfig cfg = zeroNullspaceConfig();
  JointVec7d q_dot;
  ASSERT_TRUE(solveRedundantIk(J, q, x_dot, cfg, q_dot));

  const TaskVec6d achieved = J * q_dot;
  EXPECT_LT((achieved - x_dot).norm(), 1e-3)
      << "achieved = " << achieved.transpose()
      << "\nexpected = " << x_dot.transpose();
}

// (B) 零空间项不应显著干扰任务
TEST(VrRedundantIk, NullspaceDoesNotBreakTask)
{
  const Jacobian67d J = makeFullRankJacobian();
  JointVec7d q = JointVec7d::Zero();
  q[4] = 0.6;   // J5 偏置，激活居中项
  q[5] = -0.3;  // J6 偏置
  TaskVec6d x_dot;
  x_dot << 0.05, 0.03, -0.02, 0.01, 0.02, -0.01;

  SolverConfig cfg = zeroNullspaceConfig();
  // 打开 nullspace
  cfg.nullspace.j5_center_gain = 0.5;
  cfg.nullspace.j6_center_gain = 0.5;
  cfg.nullspace.j5_j6_pair_gain = 0.3;
  // 限位避让不开，避免测试对限位值敏感

  JointVec7d q_dot;
  ASSERT_TRUE(solveRedundantIk(J, q, x_dot, cfg, q_dot));

  const TaskVec6d achieved = J * q_dot;
  // 小阻尼下，零空间项理论上不影响任务；实际因 DLS 有 λ²I 耦合，允许小误差
  EXPECT_LT((achieved - x_dot).norm(), 5e-3)
      << "achieved = " << achieved.transpose()
      << "\nexpected = " << x_dot.transpose();
}

// (C) 居中方向：q5=+1 应让 gradient[j5] 为负
TEST(VrRedundantIk, CenterGradientDirection)
{
  SolverConfig cfg;
  cfg.nullspace.j5_center_gain   = 1.0;
  cfg.nullspace.j6_center_gain   = 1.0;
  cfg.nullspace.j5_j6_pair_gain  = 0.0;
  cfg.nullspace.j4_center_gain   = 0.0;
  cfg.nullspace.j7_center_gain   = 0.0;
  cfg.nullspace.j4_j7_pair_gain  = 0.0;
  cfg.nullspace.limit_avoid_gain = 0.0;

  JointVec7d q = JointVec7d::Zero();
  q[cfg.j5_index] = +1.0;
  q[cfg.j6_index] = -0.8;

  const JointVec7d g = buildNullspaceGradient(q, cfg);
  EXPECT_LT(g[cfg.j5_index], 0.0);   // q5 正 → 向负推
  EXPECT_GT(g[cfg.j6_index], 0.0);   // q6 负 → 向正推
  // 其它关节无贡献
  for (int i = 0; i < 7; ++i) {
    if (i == cfg.j5_index || i == cfg.j6_index) continue;
    EXPECT_DOUBLE_EQ(g[i], 0.0);
  }
}

// (D) 软限位避让方向：q5 接近正限位 → gradient 推负
TEST(VrRedundantIk, LimitAvoidGradientDirection)
{
  SolverConfig cfg;
  cfg.j5_limit = 1.57;
  cfg.j6_limit = 1.57;
  cfg.nullspace.j5_center_gain   = 0.0;
  cfg.nullspace.j6_center_gain   = 0.0;
  cfg.nullspace.j5_j6_pair_gain  = 0.0;
  cfg.nullspace.j4_center_gain   = 0.0;
  cfg.nullspace.j7_center_gain   = 0.0;
  cfg.nullspace.j4_j7_pair_gain  = 0.0;
  cfg.nullspace.limit_avoid_gain = 1.0;
  cfg.nullspace.limit_margin     = 0.3;

  // q5 = 1.5，距上限 0.07 < margin 0.3 → 激活
  JointVec7d q_upper = JointVec7d::Zero();
  q_upper[cfg.j5_index] = 1.5;
  JointVec7d g_upper = buildNullspaceGradient(q_upper, cfg);
  EXPECT_LT(g_upper[cfg.j5_index], 0.0);

  // q5 = -1.5，距下限 0.07 < margin 0.3 → 推正
  JointVec7d q_lower = JointVec7d::Zero();
  q_lower[cfg.j5_index] = -1.5;
  JointVec7d g_lower = buildNullspaceGradient(q_lower, cfg);
  EXPECT_GT(g_lower[cfg.j5_index], 0.0);

  // q5 = 0.5，距限位 > margin → 无贡献
  JointVec7d q_mid = JointVec7d::Zero();
  q_mid[cfg.j5_index] = 0.5;
  JointVec7d g_mid = buildNullspaceGradient(q_mid, cfg);
  EXPECT_DOUBLE_EQ(g_mid[cfg.j5_index], 0.0);
}

TEST(VrRedundantIk, ShoulderElbowAsymmetricLimitAvoidGradientDirection)
{
  SolverConfig cfg;
  cfg.nullspace.j5_center_gain   = 0.0;
  cfg.nullspace.j6_center_gain   = 0.0;
  cfg.nullspace.j5_j6_pair_gain  = 0.0;
  cfg.nullspace.j4_center_gain   = 0.0;
  cfg.nullspace.j7_center_gain   = 0.0;
  cfg.nullspace.j4_j7_pair_gain  = 0.0;
  cfg.nullspace.limit_avoid_gain = 1.0;
  cfg.nullspace.limit_margin     = 0.10;

  JointVec7d q_upper = JointVec7d::Zero();
  q_upper[2] = 0.75;  // Joint3 upper limit is +0.785.
  JointVec7d g_upper = buildNullspaceGradient(q_upper, cfg);
  EXPECT_LT(g_upper[2], 0.0);

  JointVec7d q_lower = JointVec7d::Zero();
  q_lower[2] = -1.18;  // Joint3 lower limit is -1.221.
  JointVec7d g_lower = buildNullspaceGradient(q_lower, cfg);
  EXPECT_GT(g_lower[2], 0.0);
}

TEST(VrRedundantIk, Joint3HoldGradientPullsTowardBoundPosition)
{
  SolverConfig cfg;
  cfg.j3_hold_position = 0.0;
  cfg.nullspace.j3_hold_gain = 1.0;
  cfg.nullspace.j3_hold_deadband = 0.01;
  cfg.nullspace.j3_hold_max_velocity = 0.15;
  cfg.nullspace.limit_avoid_gain = 0.0;
  cfg.nullspace.j5_center_gain = 0.0;
  cfg.nullspace.j6_center_gain = 0.0;
  cfg.nullspace.j5_j6_pair_gain = 0.0;
  cfg.nullspace.j4_center_gain = 0.0;
  cfg.nullspace.j7_center_gain = 0.0;
  cfg.nullspace.j4_j7_pair_gain = 0.0;

  JointVec7d q_below = JointVec7d::Zero();
  q_below[2] = -0.20;
  const JointVec7d g_below = buildNullspaceGradient(q_below, cfg);
  EXPECT_DOUBLE_EQ(g_below[2], 0.15);

  JointVec7d q_above = JointVec7d::Zero();
  q_above[2] = 0.20;
  const JointVec7d g_above = buildNullspaceGradient(q_above, cfg);
  EXPECT_DOUBLE_EQ(g_above[2], -0.15);

  JointVec7d q_in_deadband = JointVec7d::Zero();
  q_in_deadband[2] = 0.005;
  const JointVec7d g_deadband = buildNullspaceGradient(q_in_deadband, cfg);
  EXPECT_DOUBLE_EQ(g_deadband[2], 0.0);
}

TEST(VrRedundantIk, JointLimitVelocityClampBlocksOnlyIntoLimitDirection)
{
  SolverConfig cfg;
  cfg.joint_limit_velocity_margin = 0.10;

  JointVec7d q = JointVec7d::Zero();
  JointVec7d q_dot = JointVec7d::Zero();

  q[2] = 0.75;      // Close to Joint3 upper limit +0.785.
  q_dot[2] = 0.40;  // Would move farther into the upper limit.
  applyJointLimitVelocityClamp(q, cfg, q_dot);
  EXPECT_DOUBLE_EQ(q_dot[2], 0.0);

  q_dot[2] = -0.40;  // Moves away from the upper limit and must remain available.
  applyJointLimitVelocityClamp(q, cfg, q_dot);
  EXPECT_DOUBLE_EQ(q_dot[2], -0.40);

  q[2] = -1.18;     // Close to Joint3 lower limit -1.221.
  q_dot[2] = -0.30;
  applyJointLimitVelocityClamp(q, cfg, q_dot);
  EXPECT_DOUBLE_EQ(q_dot[2], 0.0);
}

TEST(VrRedundantIk, RollCenterGradientDirection)
{
  SolverConfig cfg;
  cfg.nullspace.j5_center_gain   = 0.0;
  cfg.nullspace.j6_center_gain   = 0.0;
  cfg.nullspace.j5_j6_pair_gain  = 0.0;
  cfg.nullspace.j4_center_gain   = 1.0;
  cfg.nullspace.j7_center_gain   = 1.0;
  cfg.nullspace.j4_j7_pair_gain  = 0.0;
  cfg.nullspace.limit_avoid_gain = 0.0;

  JointVec7d q = JointVec7d::Zero();
  q[cfg.j4_index] = +0.9;
  q[cfg.j7_index] = -1.1;

  const JointVec7d g = buildNullspaceGradient(q, cfg);
  EXPECT_LT(g[cfg.j4_index], 0.0);   // q4 正 → 向负推
  EXPECT_GT(g[cfg.j7_index], 0.0);   // q7 负 → 向正推
  for (int i = 0; i < 7; ++i) {
    if (i == cfg.j4_index || i == cfg.j7_index) continue;
    EXPECT_DOUBLE_EQ(g[i], 0.0);
  }
}

TEST(VrRedundantIk, RollPairGradientReducesJ4J7Difference)
{
  SolverConfig cfg;
  cfg.nullspace.j5_center_gain   = 0.0;
  cfg.nullspace.j6_center_gain   = 0.0;
  cfg.nullspace.j5_j6_pair_gain  = 0.0;
  cfg.nullspace.j4_center_gain   = 0.0;
  cfg.nullspace.j7_center_gain   = 0.0;
  cfg.nullspace.j4_j7_pair_gain  = 0.5;
  cfg.nullspace.limit_avoid_gain = 0.0;

  JointVec7d q = JointVec7d::Zero();
  q[cfg.j4_index] = +1.0;
  q[cfg.j7_index] = -0.5;

  const JointVec7d g = buildNullspaceGradient(q, cfg);
  EXPECT_LT(g[cfg.j4_index], 0.0);
  EXPECT_GT(g[cfg.j7_index], 0.0);
}

TEST(VrRedundantIk, RollLimitAvoidGradientDirection)
{
  SolverConfig cfg;
  cfg.j4_limit = 2.3555;
  cfg.j7_limit = 2.9655;
  cfg.nullspace.j5_center_gain   = 0.0;
  cfg.nullspace.j6_center_gain   = 0.0;
  cfg.nullspace.j5_j6_pair_gain  = 0.0;
  cfg.nullspace.j4_center_gain   = 0.0;
  cfg.nullspace.j7_center_gain   = 0.0;
  cfg.nullspace.j4_j7_pair_gain  = 0.0;
  cfg.nullspace.limit_avoid_gain = 1.0;
  cfg.nullspace.limit_margin     = 0.3;

  JointVec7d q_upper = JointVec7d::Zero();
  q_upper[cfg.j7_index] = 2.8;
  JointVec7d g_upper = buildNullspaceGradient(q_upper, cfg);
  EXPECT_LT(g_upper[cfg.j7_index], 0.0);

  JointVec7d q_lower = JointVec7d::Zero();
  q_lower[cfg.j4_index] = -2.2;
  JointVec7d g_lower = buildNullspaceGradient(q_lower, cfg);
  EXPECT_GT(g_lower[cfg.j4_index], 0.0);
}

// 辅助：归一化函数行为
TEST(VrRedundantIk, NormalizeClampsAndDeadbands)
{
  JointVec7d q_dot;
  q_dot << 0.25, -1.0, 0.005, 0.6, -0.002, 0.3, 0.0;
  // scale=0.5 → [0.5, -2.0, 0.01, 1.2, -0.004, 0.6, 0.0]
  // clamp   → [0.5, -1.0, 0.01, 1.0, -0.004, 0.6, 0.0]
  // deadband 0.02 (严格小于) → [0.5, -1.0, 0, 1.0, 0, 0.6, 0]
  JointVec7d out = normalizeToUnitless(q_dot, 0.5, 0.02);

  EXPECT_NEAR(out[0], 0.5, 1e-9);
  EXPECT_NEAR(out[1], -1.0, 1e-9);
  EXPECT_DOUBLE_EQ(out[2], 0.0);           // 0.01 < deadband 0.02 → 置零
  EXPECT_NEAR(out[3], 1.0, 1e-9);
  EXPECT_DOUBLE_EQ(out[4], 0.0);
  EXPECT_NEAR(out[5], 0.6, 1e-9);
  EXPECT_DOUBLE_EQ(out[6], 0.0);
}

TEST(VrRedundantIk, SolveRejectsBadWeights)
{
  SolverConfig cfg = zeroNullspaceConfig();
  cfg.joint_cost_weights[2] = -1.0;
  JointVec7d q_dot;
  EXPECT_FALSE(solveRedundantIk(makeFullRankJacobian(),
                                JointVec7d::Zero(),
                                TaskVec6d::Zero(),
                                cfg, q_dot));
}
