// 七轴机械臂冗余 IK 求解器（纯数学层，不依赖 ROS / MoveIt 运行时）
//
// 数学模型：
//   x_dot = J(q) · q_dot                          6 维 TCP 速度 = Jacobian × 7 维关节速度
//   q_dot_task = J_wpinv · x_dot                  加权阻尼伪逆求基础任务速度
//   q_dot      = q_dot_task + (I - J_wpinv·J) q_null   零空间投影叠加内部构型偏好
//
// 设计原则：
//   - 纯 Eigen，便于 gtest 单元覆盖。
//   - 定长矩阵 (6x7 / 7x1)，避免尺寸分支。
//   - 调用方（vr_servo_node）负责从 MoveIt RobotState 取出 J 和 q。

#pragma once

#include <Eigen/Dense>

namespace arm_script::vr_redundancy
{

using Jacobian67d  = Eigen::Matrix<double, 6, 7>;
using JointVec7d   = Eigen::Matrix<double, 7, 1>;
using TaskVec6d    = Eigen::Matrix<double, 6, 1>;

// 三项零空间目标的增益
struct NullspaceGains
{
  double j4_center_gain   = 0.12;   // J4 roll 回中
  double j5_center_gain   = 0.25;   // J5 回中
  double j6_center_gain   = 0.25;   // J6 回中
  double j7_center_gain   = 0.12;   // J7 roll 回中
  double j5_j6_pair_gain  = 0.15;   // J5/J6 均衡（让 q5≈q6）
  double j4_j7_pair_gain  = 0.05;   // J4/J7 roll 粗均衡（保守，避免和 pitch 姿态打架）
  double j3_hold_gain     = 0.0;    // J3 姿态保持；由扳机绑定时的 J3 位置作为目标
  double j3_hold_deadband = 0.01;   // rad，J3 距保持位小于该值时不施加保持项
  double j3_hold_max_velocity = 0.15;  // rad/s，J3 保持项最大速度
  double limit_avoid_gain = 0.40;   // 软限位斥力
  double limit_margin     = 0.25;   // rad，距离限位多近开始施加斥力
};

struct SolverConfig
{
  double damping_lambda     = 0.08;   // DLS 阻尼 λ，越大越稳但跟随变差
  double max_joint_velocity = 0.6;    // rad/s，单关节绝对值限幅
  double joint_limit_velocity_margin = 0.10;  // rad，贴近硬限位时禁止继续朝限位方向运动

  // 关节代价 W 对角元，默认 [J1..J7] = [1, 0.8, 0.8, 1, 1.4, 1.4, 1]
  // 权重越大 → 越"贵"，越少被调用；J5/J6 设高以抑制腕部过度参与。
  JointVec7d joint_cost_weights = (JointVec7d() << 1.0, 0.8, 0.8, 1.0, 1.4, 1.4, 1.0).finished();
  JointVec7d joint_lower_limits =
      (JointVec7d() << -2.355, -1.30, -1.221, -2.3555, -1.57, -1.57, -2.9655).finished();
  JointVec7d joint_upper_limits =
      (JointVec7d() << 2.355, 0.60, 0.785, 2.3555, 1.57, 1.57, 2.9655).finished();
  double j3_hold_position = 0.0;

  NullspaceGains nullspace;

  // 腕部关节在当前 JointModelGroup 中的索引（由节点启动时按名字查到后填入）。
  int j4_index = 3;
  int j5_index = 4;
  int j6_index = 5;
  int j7_index = 6;

  // URDF 给出的硬限位（仅用于 nullspace 软限位判据，不改 URDF）。
  double j4_limit = 2.3555;
  double j5_limit = 1.57;
  double j6_limit = 1.57;
  double j7_limit = 2.9655;
};

// 返回值说明：true=成功；false=输入异常或 M 分解失败。
bool solveRedundantIk(const Jacobian67d& J,
                     const JointVec7d& q,
                     const TaskVec6d& x_dot,
                     const SolverConfig& config,
                     JointVec7d& q_dot);

// 独立导出 nullspace 梯度，方便单元测试验证方向正确性。
JointVec7d buildNullspaceGradient(const JointVec7d& q, const SolverConfig& config);

// 贴近硬限位时，只禁止继续朝限位方向的速度；远离限位的速度保留，用于人工恢复。
void applyJointLimitVelocityClamp(const JointVec7d& q,
                                  const SolverConfig& config,
                                  JointVec7d& q_dot);

// 把 rad/s 的 q_dot 归一化为 MoveIt Servo unitless JointJog 的 velocities 字段。
//   servo_joint_scale: 与 servo_config.yaml 中 scale.joint 一致（当前 0.5）。
//   component_deadband: 每分量绝对值小于此阈值置零，减少抖动。
JointVec7d normalizeToUnitless(const JointVec7d& q_dot,
                              double servo_joint_scale,
                              double component_deadband);

}  // namespace arm_script::vr_redundancy
