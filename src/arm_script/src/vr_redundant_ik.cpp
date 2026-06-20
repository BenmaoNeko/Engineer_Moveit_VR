// 冗余 IK 求解器实现。见头文件顶部数学说明。

#include "arm_script/vr_redundant_ik.hpp"

#include <algorithm>
#include <cmath>

namespace arm_script::vr_redundancy
{

namespace
{

// 软限位斥力：只在 |q| 距离限位小于 margin 时才激活，且方向始终朝中心。
//   q > +lim - margin  → 推负向
//   q < -lim + margin  → 推正向
//   其它区间          → 0
double limitAvoidance(double q, double lim, double margin, double gain)
{
  if (margin <= 0.0 || gain <= 0.0) return 0.0;
  const double upper_gate = +lim - margin;
  const double lower_gate = -lim + margin;
  if (q > upper_gate) return -gain * (q - upper_gate);
  if (q < lower_gate) return -gain * (q - lower_gate);
  return 0.0;
}

double asymmetricLimitAvoidance(double q, double lower, double upper, double margin, double gain)
{
  if (margin <= 0.0 || gain <= 0.0 || !(lower < upper)) return 0.0;
  const double upper_gate = upper - margin;
  const double lower_gate = lower + margin;
  if (q > upper_gate) return -gain * (q - upper_gate);
  if (q < lower_gate) return -gain * (q - lower_gate);
  return 0.0;
}

double holdVelocity(double q, double target, double deadband, double gain, double max_velocity)
{
  if (gain <= 0.0 || max_velocity <= 0.0) return 0.0;
  const double error = target - q;
  if (std::abs(error) <= deadband) return 0.0;
  return std::clamp(gain * error, -max_velocity, max_velocity);
}

}  // namespace

JointVec7d buildNullspaceGradient(const JointVec7d& q, const SolverConfig& cfg)
{
  JointVec7d g = JointVec7d::Zero();

  const auto valid_index = [](int index) {
    return index >= 0 && index <= 6;
  };

  const int i4 = cfg.j4_index;
  const int i5 = cfg.j5_index;
  const int i6 = cfg.j6_index;
  const int i7 = cfg.j7_index;

  g[2] += holdVelocity(q[2],
                       cfg.j3_hold_position,
                       cfg.nullspace.j3_hold_deadband,
                       cfg.nullspace.j3_hold_gain,
                       cfg.nullspace.j3_hold_max_velocity);

  // 防御式检查：索引越界时跳过对应关节对，节点侧会在初始化阶段保证正确。
  if (valid_index(i5) && valid_index(i6)) {
    const double q5 = q[i5];
    const double q6 = q[i6];

    // (1) pitch 居中：把 J5/J6 拉向 0
    g[i5] += -cfg.nullspace.j5_center_gain * q5;
    g[i6] += -cfg.nullspace.j6_center_gain * q6;

    // (2) pitch 均衡：pair_err = q5 - q6，让两个 pitch 关节相互靠拢
    const double pitch_pair_err = q5 - q6;
    g[i5] += -cfg.nullspace.j5_j6_pair_gain * pitch_pair_err;
    g[i6] += +cfg.nullspace.j5_j6_pair_gain * pitch_pair_err;

    // (3) pitch 软限位避让
    g[i5] += limitAvoidance(q5, cfg.j5_limit,
                            cfg.nullspace.limit_margin,
                            cfg.nullspace.limit_avoid_gain);
    g[i6] += limitAvoidance(q6, cfg.j6_limit,
                            cfg.nullspace.limit_margin,
                            cfg.nullspace.limit_avoid_gain);
  }

  if (valid_index(i4) && valid_index(i7)) {
    const double q4 = q[i4];
    const double q7 = q[i7];

    // roll 轴中间隔着 J5/J6，均衡项保持保守；主要目标是回中和离限位。
    g[i4] += -cfg.nullspace.j4_center_gain * q4;
    g[i7] += -cfg.nullspace.j7_center_gain * q7;

    const double roll_pair_err = q4 - q7;
    g[i4] += -cfg.nullspace.j4_j7_pair_gain * roll_pair_err;
    g[i7] += +cfg.nullspace.j4_j7_pair_gain * roll_pair_err;

    g[i4] += limitAvoidance(q4, cfg.j4_limit,
                            cfg.nullspace.limit_margin,
                            cfg.nullspace.limit_avoid_gain);
    g[i7] += limitAvoidance(q7, cfg.j7_limit,
                            cfg.nullspace.limit_margin,
                            cfg.nullspace.limit_avoid_gain);
  }

  // Shoulder/elbow limits are asymmetric in the URDF, especially Joint3
  // (-1.221, +0.785). They need explicit avoidance; wrist-specific terms above
  // only cover the redundant roll/pitch pair behavior.
  for (int i = 0; i < 3; ++i) {
    g[i] += asymmetricLimitAvoidance(q[i],
                                     cfg.joint_lower_limits[i],
                                     cfg.joint_upper_limits[i],
                                     cfg.nullspace.limit_margin,
                                     cfg.nullspace.limit_avoid_gain);
  }

  return g;
}

void applyJointLimitVelocityClamp(const JointVec7d& q,
                                  const SolverConfig& cfg,
                                  JointVec7d& q_dot)
{
  const double margin = cfg.joint_limit_velocity_margin;
  if (margin <= 0.0) return;

  for (int i = 0; i < 7; ++i) {
    const double lower = cfg.joint_lower_limits[i];
    const double upper = cfg.joint_upper_limits[i];
    if (!(lower < upper)) continue;

    if (q[i] >= upper - margin && q_dot[i] > 0.0) {
      q_dot[i] = 0.0;
    } else if (q[i] <= lower + margin && q_dot[i] < 0.0) {
      q_dot[i] = 0.0;
    }
  }
}

bool solveRedundantIk(const Jacobian67d& J,
                     const JointVec7d& q,
                     const TaskVec6d& x_dot,
                     const SolverConfig& cfg,
                     JointVec7d& q_dot)
{
  // 权重合法性：必须全正才有 W^-1
  for (int i = 0; i < 7; ++i) {
    if (!(cfg.joint_cost_weights[i] > 0.0)) return false;
  }
  if (!(cfg.damping_lambda >= 0.0)) return false;

  const JointVec7d w_inv = cfg.joint_cost_weights.cwiseInverse();
  // 直接用对角加权而不构造对角矩阵，更省内存
  Eigen::Matrix<double, 6, 7> JW_inv;
  for (int col = 0; col < 7; ++col) {
    JW_inv.col(col) = J.col(col) * w_inv[col];
  }
  const Eigen::Matrix<double, 6, 6> JWJt = JW_inv * J.transpose();
  const double lam2 = cfg.damping_lambda * cfg.damping_lambda;
  const Eigen::Matrix<double, 6, 6> M =
      JWJt + lam2 * Eigen::Matrix<double, 6, 6>::Identity();

  // LLT (Cholesky) 分解。M 由 JWJt + λ²I 构成，当 λ>0 时一定正定。
  Eigen::LLT<Eigen::Matrix<double, 6, 6>> llt(M);
  if (llt.info() != Eigen::Success) return false;

  // J_wpinv = W^-1 J^T M^-1, 7x6
  const Eigen::Matrix<double, 6, 6> M_inv =
      llt.solve(Eigen::Matrix<double, 6, 6>::Identity());
  Eigen::Matrix<double, 7, 6> J_wpinv;
  for (int row = 0; row < 7; ++row) {
    J_wpinv.row(row) = (J.col(row) * w_inv[row]).transpose() * M_inv;
  }

  const JointVec7d q_dot_task = J_wpinv * x_dot;

  const JointVec7d q_null = buildNullspaceGradient(q, cfg);
  const Eigen::Matrix<double, 7, 7> N =
      Eigen::Matrix<double, 7, 7>::Identity() - J_wpinv * J;

  q_dot = q_dot_task + N * q_null;
  applyJointLimitVelocityClamp(q, cfg, q_dot);

  // 逐关节限幅（不整体缩放，保持 nullspace 方向）
  const double vmax = cfg.max_joint_velocity;
  if (vmax > 0.0) {
    for (int i = 0; i < 7; ++i) {
      q_dot[i] = std::clamp(q_dot[i], -vmax, vmax);
    }
  }
  return true;
}

JointVec7d normalizeToUnitless(const JointVec7d& q_dot,
                              double servo_joint_scale,
                              double component_deadband)
{
  JointVec7d out = JointVec7d::Zero();
  if (servo_joint_scale <= 0.0) return out;

  for (int i = 0; i < 7; ++i) {
    double v = q_dot[i] / servo_joint_scale;
    v = std::clamp(v, -1.0, 1.0);
    if (std::abs(v) < component_deadband) v = 0.0;
    out[i] = v;
  }
  return out;
}

}  // namespace arm_script::vr_redundancy
