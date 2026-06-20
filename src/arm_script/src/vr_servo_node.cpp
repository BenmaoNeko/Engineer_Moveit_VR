/**
 * VR Servo Node — Pico 4 VR 手柄 6DOF → MoveIt Servo 桥接节点
 *
 * 数据流:
 *   Pico 4 (OpenXR App) → UDP → pico4_pose_ros2.py →
 *     /pico4/right_controller (PoseStamped)  ─┐
 *     /pico4/right_joy        (Joy)           ─┤
 *                                              ▼
 *   [本节点] → /delta_twist_cmds (TwistStamped) → MoveIt Servo
 *            → /delta_joint_cmds (JointJog)     → MoveIt Servo
 *            → MoveGroup (预设姿态)
 *            → /arm_controller/joint_trajectory → 硬件
 *
 * 控制逻辑:
 *   - 右手扳机(trigger): 按住=使能6DOF跟踪, 松开=停止 ("抓取式"操作)
 *   - 右手握力(squeeze): 夹爪开合
 *   - 右手摇杆Y轴:      Joint1 底座旋转
 *   - A/B/X/Y:           预设姿态 (right/normal/wait/ready_to_grab)
 *   - Menu:              急停/重置 Servo
 *
 * 目标位姿绑定模式:
 *   按下扳机时绑定当前 VR grip_pose 与当前 TCP(planning_tip_link)。
 *   后续每帧根据“手柄相对位移 + 手腕绝对姿态”生成目标 TCP 位姿，
 *   再用误差速度控制发布受限 TwistStamped 给 MoveIt Servo。
 *   松开扳机或检测到异常后发送零速度并等待重新绑定。
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <control_msgs/msg/joint_jog.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <moveit_servo/servo.h>
#include <moveit_servo/servo_parameters.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <map>
#include <string>
#include <thread>

#include "arm_script/vr_pose_follow_math.hpp"
#include "arm_script/vr_joint_trajectory_smoothing.hpp"
#include "arm_script/vr_redundant_ik.hpp"
#include "arm_script/vr_servo_status_policy.hpp"
#include <atomic>
#include <mutex>
#include <cmath>

namespace arm_script
{

class VrServoNode
{
public:
  VrServoNode(const rclcpp::NodeOptions& options)
    : node_(std::make_shared<rclcpp::Node>("vr_servo_node", options))
  {
    // =============================================
    // 1. 声明参数
    // =============================================
    node_->declare_parameter("move_group_max_velocity_scaling_factor", 0.5);
    node_->declare_parameter("move_group_max_acceleration_scaling_factor", 0.5);
    node_->declare_parameter("vr_linear_scale", 1.0);       // 手柄位移 → TCP目标位移缩放
    node_->declare_parameter("vr_angular_scale", 1.0);      // 兼容旧配置；目标姿态绑定默认 1:1
    node_->declare_parameter("vr_joint_scale", 1.0);        // 摇杆关节控制
    node_->declare_parameter("follow_position_kp", 2.0);    // 位置误差 → 线速度比例
    node_->declare_parameter("follow_orientation_kp", 2.0); // 姿态误差 → 角速度比例
    node_->declare_parameter("max_follow_translation", 0.20);// 单次绑定允许的最大TCP目标位移
    node_->declare_parameter("max_follow_rotation_error", 1.57); // 姿态误差过大则停机等待重绑
    node_->declare_parameter("max_linear_speed", 0.20);     // m/s 线速度限幅
    node_->declare_parameter("max_angular_speed", 0.60);    // rad/s 角速度限幅
    node_->declare_parameter("position_deadband", 0.003);   // 3mm 位置误差死区
    node_->declare_parameter("rotation_deadband", 0.01);    // ~0.6° 姿态误差死区
    node_->declare_parameter("unitless_component_deadband", 0.02);
    node_->declare_parameter("servo_unitless_linear_scale", 0.7);
    node_->declare_parameter("servo_unitless_angular_scale", 8.0);
    node_->declare_parameter("vr_jump_translation_threshold", 0.25);
    node_->declare_parameter("vr_jump_rotation_threshold", 0.75);
    node_->declare_parameter("trigger_threshold", 0.5);     // 扳机激活阈值
    node_->declare_parameter("vr_timeout_ms", 200);         // VR数据超时 ms

    // =============================================
    // 冗余 IK 相关参数 (vr_redundancy.*)
    // =============================================
    // 开关：false=保持原始 /delta_twist_cmds 路径；
    //      true=在节点内部做自定义冗余 IK 并发 /delta_joint_cmds
    node_->declare_parameter("vr_redundancy.use_joint_servo_output", false);
    node_->declare_parameter("vr_redundancy.damping_lambda", 0.08);
    node_->declare_parameter("vr_redundancy.max_joint_velocity", 0.6);
    // 必须与 arm_moveit_config/config/servo_config.yaml 中 scale.joint 保持一致
    node_->declare_parameter("vr_redundancy.servo_joint_scale", 0.5);
    node_->declare_parameter("vr_redundancy.joint_component_deadband", 0.02);
    node_->declare_parameter(
        "vr_redundancy.joint_cost_weights",
        std::vector<double>{1.0, 0.8, 0.8, 1.0, 1.4, 1.4, 1.0});
    node_->declare_parameter("vr_redundancy.nullspace.j4_center_gain", 0.12);
    node_->declare_parameter("vr_redundancy.nullspace.j5_center_gain", 0.25);
    node_->declare_parameter("vr_redundancy.nullspace.j6_center_gain", 0.25);
    node_->declare_parameter("vr_redundancy.nullspace.j7_center_gain", 0.12);
    node_->declare_parameter("vr_redundancy.nullspace.j4_j7_pair_gain", 0.05);
    node_->declare_parameter("vr_redundancy.nullspace.j5_j6_pair_gain", 0.15);
    node_->declare_parameter("vr_redundancy.nullspace.j3_hold_gain", 0.8);
    node_->declare_parameter("vr_redundancy.nullspace.j3_hold_deadband", 0.01);
    node_->declare_parameter("vr_redundancy.nullspace.j3_hold_max_velocity", 0.15);
    node_->declare_parameter("vr_redundancy.nullspace.limit_avoid_gain", 0.40);
    node_->declare_parameter("vr_redundancy.nullspace.limit_margin", 0.25);
    node_->declare_parameter("vr_redundancy.joint_limit_velocity_margin", 0.10);
    node_->declare_parameter("vr_redundancy.direct_trajectory_output", false);
    node_->declare_parameter("vr_redundancy.direct_trajectory_dt", 0.02);
    node_->declare_parameter("vr_redundancy.direct_trajectory_filter_alpha", 0.30);
    node_->declare_parameter("vr_redundancy.direct_trajectory_max_acceleration", 1.2);
    node_->declare_parameter("vr_redundancy.direct_trajectory_wrist_max_acceleration", 0.9);
    node_->declare_parameter("vr_redundancy.j3_hold_position_gain", 0.8);
    node_->declare_parameter("vr_redundancy.j3_hold_max_velocity", 0.18);
    node_->declare_parameter("vr_redundancy.j3_hold_deadband", 0.01);
    node_->declare_parameter("vr_redundancy.j3_hold_position_error_threshold", 0.025);
    node_->declare_parameter("vr_redundancy.j3_hold_rotation_error_threshold", 0.05);

    RCLCPP_INFO(node_->get_logger(), "=== VR Servo Node 初始化 ===");

    // =============================================
    // 2. 加载 Servo 参数 & 初始化 PlanningSceneMonitor
    // =============================================
    auto servo_parameters = moveit_servo::ServoParameters::makeServoParameters(node_);
    if (!servo_parameters)
    {
      RCLCPP_FATAL(node_->get_logger(), "Failed to load servo parameters");
      throw std::runtime_error("Failed to load servo parameters");
    }
    servo_parameters_ = servo_parameters;

    planning_scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
        node_, "robot_description");

    if (planning_scene_monitor_->getPlanningScene())
    {
      planning_scene_monitor_->startStateMonitor(servo_parameters->joint_topic);
      planning_scene_monitor_->startSceneMonitor(servo_parameters->monitored_planning_scene_topic);
      planning_scene_monitor_->setPlanningScenePublishingFrequency(25);
      planning_scene_monitor_->getStateMonitor()->enableCopyDynamics(true);
      planning_scene_monitor_->startPublishingPlanningScene(
          planning_scene_monitor::PlanningSceneMonitor::UPDATE_SCENE,
          "/moveit_servo/publish_planning_scene");
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Planning scene not configured");
    }

    // =============================================
    // 3. 创建并启动 Servo
    // =============================================
    servo_ = std::make_unique<moveit_servo::Servo>(node_, servo_parameters_, planning_scene_monitor_);
    servo_->start();
    servo_enabled_ = true;
    RCLCPP_INFO(node_->get_logger(), "MoveIt Servo started.");

    // 保存命令参考系
    command_frame_id_ = servo_parameters->robot_link_command_frame;

    // =============================================
    // 4. 创建 Publishers
    // =============================================
    std::string twist_topic = servo_parameters->cartesian_command_in_topic;
    std::string joint_topic = servo_parameters->joint_command_in_topic;
    std::string out_topic = servo_parameters->command_out_topic;

    twist_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(twist_topic, 10);
    joint_pub_ = node_->create_publisher<control_msgs::msg::JointJog>(joint_topic, 10);
    direct_trajectory_pub_ =
        node_->create_publisher<trajectory_msgs::msg::JointTrajectory>(out_topic, 10);
    control_debug_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/vr_servo_node/control_debug", 10);

    RCLCPP_INFO(node_->get_logger(), "Publishing Twist to: %s", twist_topic.c_str());
    RCLCPP_INFO(node_->get_logger(), "Publishing JointJog to: %s", joint_topic.c_str());
    RCLCPP_INFO(node_->get_logger(), "Publishing direct JointTrajectory to: %s", out_topic.c_str());
    RCLCPP_INFO(node_->get_logger(), "Command frame: %s", command_frame_id_.c_str());

    // =============================================
    // 5. 订阅 Pico 4 VR 数据
    // =============================================
    pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/pico4/right_controller", 10,
        std::bind(&VrServoNode::poseCallback, this, std::placeholders::_1));

    joy_sub_ = node_->create_subscription<sensor_msgs::msg::Joy>(
        "/pico4/right_joy", 10,
        std::bind(&VrServoNode::joyCallback, this, std::placeholders::_1));

    RCLCPP_INFO(node_->get_logger(), "Subscribed to /pico4/right_controller and /pico4/right_joy");

    // =============================================
    // 6. 诊断: 监控 Servo 输出
    // =============================================
    debug_sub_ = node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        out_topic, 10,
        [this, out_topic](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
          RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
              "Servo outputting JointTrajectory on %s with %zu points",
              out_topic.c_str(), msg->points.size());
        });

    // Servo 状态监控
    std::string status_topic = servo_parameters->status_topic;
    servo_status_sub_ = node_->create_subscription<std_msgs::msg::Int8>(
        status_topic, 10,
        [this](const std_msgs::msg::Int8::SharedPtr msg) {
          if (msg->data != last_servo_status_) {
            const char* name = servoStatusName(msg->data);
            RCLCPP_WARN(node_->get_logger(), "Servo status: %d (%s)", msg->data, name);
            last_servo_status_ = msg->data;
          }
        });

    // =============================================
    // 7. 初始化 MoveGroupInterface
    // =============================================
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node_, "arm");

    double max_vel_scaling = 0.5, max_acc_scaling = 0.5;
    node_->get_parameter("move_group_max_velocity_scaling_factor", max_vel_scaling);
    node_->get_parameter("move_group_max_acceleration_scaling_factor", max_acc_scaling);
    move_group_->setMaxVelocityScalingFactor(max_vel_scaling);
    move_group_->setMaxAccelerationScalingFactor(max_acc_scaling);

    RCLCPP_INFO(node_->get_logger(), "MoveGroup initialized. Vel: %.2f, Acc: %.2f",
                max_vel_scaling, max_acc_scaling);

    // =============================================
    // 8. 订阅 joint_states (用于 MoveGroup 起始状态)
    // =============================================
    joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(joint_state_mutex_);
          latest_joint_state_ = msg;
        });

    // =============================================
    // 9. 发布 fake gripper states
    // =============================================
    gripper_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    gripper_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100), [this]() {
      auto msg = std::make_unique<sensor_msgs::msg::JointState>();
      msg->header.stamp = node_->now();
      msg->name = {"gripper_left", "gripper_right"};
      // Keep passive fake gripper joints away from exact limits; Servo can report
      // JOINT_BOUND if any monitored joint state sits exactly on a bound.
      msg->position = {-0.02, 0.02};
      msg->velocity = {0.0, 0.0};
      msg->effort = {0.0, 0.0};
      gripper_pub_->publish(std::move(msg));
    });

    // =============================================
    // 9.5 初始化冗余 IK 求解器 (vr_redundancy.*)
    // =============================================
    initializeRedundantIkSolver();

    // =============================================
    // 10. 超时检测定时器 (检查 VR 数据是否中断)
    // =============================================
    int timeout_ms = 200;
    node_->get_parameter("vr_timeout_ms", timeout_ms);
    timeout_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(50), [this, timeout_ms]() {
          if (!tracking_active_) return;

          auto now = std::chrono::steady_clock::now();
          auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
              now - last_pose_time_).count();

          if (elapsed > timeout_ms) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                "VR data timeout (%ld ms)! Stopping pose-follow until trigger release.", elapsed);
            faultTracking("VR data timeout");
          }
        });

    RCLCPP_INFO(node_->get_logger(),
        "=== VR Servo Node 就绪 ===\n"
        "  右手扳机: 按住=6DOF跟踪  松开=停止\n"
        "  右手握力: 夹爪控制 (预留)\n"
        "  右手摇杆Y: Joint1 旋转\n"
        "  A/B/X/Y: 预设姿态\n"
        "  Menu: 急停/重置\n"
        "  模式: grip_pose 目标位姿绑定 + Servo限速跟随\n"
        "================================");
  }

  std::shared_ptr<rclcpp::Node> getNode() { return node_; }

private:
  // =============================================
  // VR 手柄位姿回调 — 核心: 目标位姿绑定跟踪
  // =============================================
  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    RCLCPP_INFO_ONCE(node_->get_logger(), "Received first VR pose from /pico4/right_controller");

    last_pose_time_ = std::chrono::steady_clock::now();

    Eigen::Vector3d vr_pos(
        msg->pose.position.x,
        msg->pose.position.y,
        msg->pose.position.z);
    Eigen::Quaterniond vr_quat(
        msg->pose.orientation.w,
        msg->pose.orientation.x,
        msg->pose.orientation.y,
        msg->pose.orientation.z);
    vr_quat.normalize();

    if (last_pose_valid_ && vr_quat.dot(prev_quat_) < 0.0) {
      vr_quat.coeffs() *= -1.0;
    }

    if (!tracking_active_) {
      prev_pos_ = vr_pos;
      prev_quat_ = vr_quat;
      last_pose_valid_ = true;
      return;
    }

    if (!servo_enabled_ || is_moving_) {
      publishZeroCmd();
      prev_pos_ = vr_pos;
      prev_quat_ = vr_quat;
      last_pose_valid_ = true;
      return;
    }

    const auto servo_action = arm_script::vr_servo::classifyServoStatus(last_servo_status_);
    if (servo_action == arm_script::vr_servo::ServoStopAction::FaultUntilTriggerRelease) {
      faultTracking("MoveIt Servo hard-stop status");
      prev_pos_ = vr_pos;
      prev_quat_ = vr_quat;
      last_pose_valid_ = true;
      return;
    }
    if (servo_action == arm_script::vr_servo::ServoStopAction::PauseAndRebind) {
      binding_active_ = false;
      publishZeroCmd();
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
          "MoveIt Servo reported JOINT_BOUND; pausing VR pose-follow and rebinding after Servo recovers");
      prev_pos_ = vr_pos;
      prev_quat_ = vr_quat;
      last_pose_valid_ = true;
      return;
    }

    double jump_translation_threshold = 0.25;
    double jump_rotation_threshold = 0.75;
    node_->get_parameter("vr_jump_translation_threshold", jump_translation_threshold);
    node_->get_parameter("vr_jump_rotation_threshold", jump_rotation_threshold);

    if (last_pose_valid_) {
      const double frame_translation = (vr_pos - prev_pos_).norm();
      const double frame_rotation = arm_script::vr_pose_follow::angularDistance(vr_quat, prev_quat_);
      if ((jump_translation_threshold > 0.0 && frame_translation > jump_translation_threshold) ||
          (jump_rotation_threshold > 0.0 && frame_rotation > jump_rotation_threshold)) {
        RCLCPP_ERROR(node_->get_logger(),
            "VR pose jump detected: translation=%.3fm rotation=%.3frad. Release trigger and rebind.",
            frame_translation, frame_rotation);
        faultTracking("VR pose jump");
        prev_pos_ = vr_pos;
        prev_quat_ = vr_quat;
        last_pose_valid_ = true;
        return;
      }
    }

    if (!binding_active_) {
      if (!initializePoseBinding(vr_pos, vr_quat)) {
        faultTracking("failed to initialize TCP binding");
      }
      prev_pos_ = vr_pos;
      prev_quat_ = vr_quat;
      last_pose_valid_ = true;
      return;
    }

    Eigen::Vector3d tcp_current_pos;
    Eigen::Quaterniond tcp_current_quat;
    if (!getCurrentTcpPose(tcp_current_pos, tcp_current_quat)) {
      faultTracking("failed to read current TCP pose");
      prev_pos_ = vr_pos;
      prev_quat_ = vr_quat;
      last_pose_valid_ = true;
      return;
    }

    double linear_scale = 1.0;
    double follow_position_kp = 2.0;
    double follow_orientation_kp = 2.0;
    double max_follow_translation = 0.20;
    double max_follow_rotation_error = 1.57;
    double max_lin_speed = 0.20;
    double max_ang_speed = 0.60;
    double position_deadband = 0.003;
    double rotation_deadband = 0.01;
    double servo_linear_scale = 0.7;
    double servo_angular_scale = 8.0;
    double unitless_deadband = 0.02;
    node_->get_parameter("vr_linear_scale", linear_scale);
    node_->get_parameter("follow_position_kp", follow_position_kp);
    node_->get_parameter("follow_orientation_kp", follow_orientation_kp);
    node_->get_parameter("max_follow_translation", max_follow_translation);
    node_->get_parameter("max_follow_rotation_error", max_follow_rotation_error);
    node_->get_parameter("max_linear_speed", max_lin_speed);
    node_->get_parameter("max_angular_speed", max_ang_speed);
    node_->get_parameter("position_deadband", position_deadband);
    node_->get_parameter("rotation_deadband", rotation_deadband);
    node_->get_parameter("servo_unitless_linear_scale", servo_linear_scale);
    node_->get_parameter("servo_unitless_angular_scale", servo_angular_scale);
    node_->get_parameter("unitless_component_deadband", unitless_deadband);

    const Eigen::Vector3d target_pos = arm_script::vr_pose_follow::targetPositionFromVrDelta(
        tcp_start_pos_, vr_start_pos_, vr_pos, linear_scale, max_follow_translation);

    const Eigen::Quaterniond base_grip_current =
        arm_script::vr_pose_follow::baseGripOrientationFromVr(vr_quat);
    const Eigen::Quaterniond target_quat =
        arm_script::vr_pose_follow::targetOrientationFromGrip(base_grip_current, grip_to_tcp_);

    const Eigen::Vector3d rotation_error =
        arm_script::vr_pose_follow::rotationVectorFromOrientationError(target_quat, tcp_current_quat);
    if (max_follow_rotation_error > 0.0 && rotation_error.norm() > max_follow_rotation_error) {
      RCLCPP_ERROR(node_->get_logger(),
          "TCP orientation error too large: %.3frad > %.3frad. Release trigger and rebind.",
          rotation_error.norm(), max_follow_rotation_error);
      faultTracking("orientation error limit exceeded");
      prev_pos_ = vr_pos;
      prev_quat_ = vr_quat;
      last_pose_valid_ = true;
      return;
    }

    const Eigen::Vector3d linear_vel = arm_script::vr_pose_follow::linearVelocityFromPositionError(
        target_pos, tcp_current_pos, follow_position_kp, max_lin_speed, position_deadband);
    const Eigen::Vector3d angular_vel = arm_script::vr_pose_follow::angularVelocityFromOrientationError(
        target_quat, tcp_current_quat, follow_orientation_kp, max_ang_speed, rotation_deadband);

    // 模式分流：
    //   - use_joint_servo_output = false  → 原路径，归一化成 TwistStamped 发 /delta_twist_cmds
    //   - use_joint_servo_output = true   → 自定义冗余 IK，发 JointJog 到 /delta_joint_cmds
    if (use_joint_servo_output_.load()) {
      publishRedundantJointCmd(linear_vel, angular_vel, target_pos - tcp_current_pos, rotation_error);
    } else {
      vr_redundancy::JointVec7d zero = vr_redundancy::JointVec7d::Zero();
      publishControlDebug(target_pos - tcp_current_pos, rotation_error, linear_vel, angular_vel, zero, zero);
      const Eigen::Vector3d linear_cmd = arm_script::vr_pose_follow::normalizeToUnitlessServo(
          linear_vel, servo_linear_scale, unitless_deadband);
      const Eigen::Vector3d angular_cmd = arm_script::vr_pose_follow::normalizeToUnitlessServo(
          angular_vel, servo_angular_scale, unitless_deadband);

      if (linear_cmd.isZero(0.0) && angular_cmd.isZero(0.0)) {
        publishZeroTwist();
      } else {
        auto twist_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
        twist_msg->header.stamp = node_->now();
        twist_msg->header.frame_id = command_frame_id_;
        twist_msg->twist.linear.x = linear_cmd.x();
        twist_msg->twist.linear.y = linear_cmd.y();
        twist_msg->twist.linear.z = linear_cmd.z();
        twist_msg->twist.angular.x = angular_cmd.x();
        twist_msg->twist.angular.y = angular_cmd.y();
        twist_msg->twist.angular.z = angular_cmd.z();
        twist_pub_->publish(std::move(twist_msg));
      }

      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
          "VR pose-follow (twist): pos_err=%.3fm rot_err=%.3frad cmd_lin=[%.2f %.2f %.2f] cmd_ang=[%.2f %.2f %.2f]",
          (target_pos - tcp_current_pos).norm(), rotation_error.norm(),
          linear_cmd.x(), linear_cmd.y(), linear_cmd.z(),
          angular_cmd.x(), angular_cmd.y(), angular_cmd.z());
    }

    prev_pos_ = vr_pos;
    prev_quat_ = vr_quat;
    last_pose_valid_ = true;
  }

  // =============================================
  // VR 手柄按键回调
  // =============================================
  void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    RCLCPP_INFO_ONCE(node_->get_logger(), "Received first VR Joy from /pico4/right_joy");

    // Joy axes 映射 (来自 pico4_pose_ros2.py):
    //   axes[0] = thumbstick_x
    //   axes[1] = thumbstick_y
    //   axes[2] = trigger_value   (0.0~1.0)
    //   axes[3] = squeeze_value   (0.0~1.0)
    //
    // Joy buttons 映射:
    //   buttons[0]  = trigger_click
    //   buttons[1]  = trigger_touch
    //   buttons[2]  = squeeze_click
    //   buttons[3]  = thumbstick_click
    //   buttons[4]  = thumbstick_touch
    //   buttons[5]  = menu_click
    //   buttons[6]  = A
    //   buttons[7]  = B
    //   buttons[8]  = X
    //   buttons[9]  = Y

    // =============================================
    // 扳机 → 跟踪使能 (核心: "抓取式"操作)
    // =============================================
    double trigger_value = (msg->axes.size() > 2) ? msg->axes[2] : 0.0;
    double trigger_threshold = 0.5;
    node_->get_parameter("trigger_threshold", trigger_threshold);

    bool trigger_active = (trigger_value > trigger_threshold);

    if (trigger_active && !tracking_active_ && !tracking_faulted_) {
      // 刚按下扳机: 开始跟踪；真正的 TCP 绑定在下一帧 poseCallback 中完成
      tracking_active_ = true;
      binding_active_ = false;
      last_pose_time_ = std::chrono::steady_clock::now();
      publishZeroCmd();
      RCLCPP_INFO(node_->get_logger(), "Trigger PRESSED — pose-follow tracking ENABLED, waiting for binding (trigger=%.2f)", trigger_value);
    }
    else if (!trigger_active) {
      if (tracking_active_ || binding_active_ || tracking_faulted_) {
        tracking_active_ = false;
        binding_active_ = false;
        tracking_faulted_ = false;
        publishZeroCmd();
        RCLCPP_INFO(node_->get_logger(), "Trigger RELEASED — pose-follow tracking DISABLED; binding cleared");
      }
    }

    // =============================================
    // Menu 键 → 急停 / 重置 Servo
    // =============================================
    int btn_menu = (msg->buttons.size() > 5) ? msg->buttons[5] : 0;
    if (btn_menu == 1 && last_btn_menu_ == 0) {
      if (is_moving_) {
        RCLCPP_WARN(node_->get_logger(), "Cannot toggle Servo while robot is executing a move!");
      } else {
        if (servo_) {
          RCLCPP_INFO(node_->get_logger(), "Menu: Destroying MoveIt Servo...");
          tracking_active_ = false;
          binding_active_ = false;
          tracking_faulted_ = true;
          publishZeroCmd();
          servo_->setPaused(true);
          servo_.reset();
          servo_enabled_ = false;
          RCLCPP_INFO(node_->get_logger(), "MoveIt Servo destroyed.");
        } else {
          RCLCPP_INFO(node_->get_logger(), "Menu: Recreating MoveIt Servo...");
          try {
            servo_ = std::make_unique<moveit_servo::Servo>(
                node_, servo_parameters_, planning_scene_monitor_);
            servo_->start();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            servo_enabled_ = true;
            RCLCPP_INFO(node_->get_logger(), "MoveIt Servo restarted.");
          } catch (const std::exception& e) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to recreate Servo: %s", e.what());
          }
        }
      }
    }
    last_btn_menu_ = btn_menu;

    // =============================================
    // A/B/X/Y → 预设姿态 (MoveGroup)
    // =============================================
    auto handle_move_action = [&](int button_idx, const std::string& pose_name, const char* btn_name) {
      int current = (msg->buttons.size() > (size_t)button_idx) ? msg->buttons[button_idx] : 0;

      if (current == 1 && last_button_states_[button_idx] == 0) {
        bool expected = false;
        if (!is_moving_.compare_exchange_strong(expected, true)) {
          RCLCPP_WARN(node_->get_logger(), "Ignored %s: already moving!", btn_name);
          return;
        }

        RCLCPP_INFO(node_->get_logger(), "%s pressed: Moving to '%s'", btn_name, pose_name.c_str());

        // 停止跟踪和 Servo
        tracking_active_ = false;
        binding_active_ = false;
        tracking_faulted_ = true;
        servo_enabled_ = false;
        publishZeroCmd();

        std::thread([this, pose_name]() {
          struct MoveGuard {
            std::atomic<bool>& flag;
            ~MoveGuard() { flag = false; }
          } guard{this->is_moving_};

          // 销毁 Servo
          if (this->servo_) {
            this->servo_->setPaused(true);
            this->servo_.reset();
          }

          // 执行 MoveGroup
          this->moveToPose(pose_name);
          RCLCPP_INFO(this->node_->get_logger(), "Move action finished.");

          // 等待机器人停稳
          auto start_wait = std::chrono::steady_clock::now();
          while (std::chrono::steady_clock::now() - start_wait < std::chrono::milliseconds(1000)) {
            bool stopped = true;
            {
              std::lock_guard<std::mutex> lock(this->joint_state_mutex_);
              if (this->latest_joint_state_ && !this->latest_joint_state_->velocity.empty()) {
                for (double v : this->latest_joint_state_->velocity) {
                  if (std::abs(v) > 0.05) { stopped = false; break; }
                }
              }
            }
            if (stopped) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
          }

          // 重建 Servo
          RCLCPP_INFO(this->node_->get_logger(), "Recreating Servo...");
          try {
            this->servo_ = std::make_unique<moveit_servo::Servo>(
                this->node_, this->servo_parameters_, this->planning_scene_monitor_);
            this->servo_->start();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            this->servo_enabled_ = true;
            RCLCPP_INFO(this->node_->get_logger(), "Servo restarted and ready.");
          } catch (const std::exception& e) {
            RCLCPP_ERROR(this->node_->get_logger(), "Failed to recreate Servo: %s", e.what());
          }
        }).detach();
      }
      last_button_states_[button_idx] = current;
    };

    // buttons[6]=A, [7]=B, [8]=X, [9]=Y
    handle_move_action(6, "vr_home", "A");
    handle_move_action(7, "normal", "B");
    handle_move_action(8, "wait", "X");
    handle_move_action(9, "ready_to_grab", "Y");

    // =============================================
    // 摇杆 Y 轴 → Joint1 旋转
    //   注意：当冗余 IK 模式激活且正在跟踪时，pose_callback 已经在高频发 7 轴
    //   JointJog 到 /delta_joint_cmds，此处不能再叠加单关节命令，否则两路互相覆盖。
    // =============================================
    const bool redundant_writing_joint_cmds =
        use_joint_servo_output_.load() && tracking_active_.load();
    if (servo_enabled_ && !is_moving_ && !redundant_writing_joint_cmds) {
      double thumbstick_y = (msg->axes.size() > 1) ? msg->axes[1] : 0.0;
      double joint_scale = 1.0;
      node_->get_parameter("vr_joint_scale", joint_scale);

      if (std::abs(thumbstick_y) < 0.1) thumbstick_y = 0.0;

      if (std::abs(thumbstick_y) > 0.0) {
        auto joint_msg = std::make_unique<control_msgs::msg::JointJog>();
        joint_msg->header.stamp = node_->now();
        joint_msg->header.frame_id = command_frame_id_;
        joint_msg->joint_names = {"Joint1"};
        joint_msg->velocities = {thumbstick_y * joint_scale};
        joint_pub_->publish(std::move(joint_msg));
      }
    }
  }

  // =============================================
  // 辅助函数
  // =============================================
  const char* servoStatusName(const int8_t status) const
  {
    switch (status) {
      case -1: return "INVALID";
      case 0: return "NO_WARNING";
      case 1: return "DECELERATE_FOR_APPROACHING_SINGULARITY";
      case 2: return "HALT_FOR_SINGULARITY";
      case 3: return "DECELERATE_FOR_COLLISION";
      case 4: return "HALT_FOR_COLLISION";
      case 5: return "JOINT_BOUND";
      case 6: return "DECELERATE_FOR_LEAVING_SINGULARITY";
      default: return "UNKNOWN";
    }
  }

  void faultTracking(const std::string& reason)
  {
    tracking_active_ = false;
    binding_active_ = false;
    tracking_faulted_ = true;
    publishZeroCmd();
    RCLCPP_ERROR(node_->get_logger(), "VR pose-follow stopped: %s. Release trigger before rebinding.", reason.c_str());
  }

  bool getCurrentTcpPose(Eigen::Vector3d& position, Eigen::Quaterniond& orientation)
  {
    if (!planning_scene_monitor_ || !planning_scene_monitor_->getPlanningScene() || !servo_parameters_) {
      RCLCPP_ERROR(node_->get_logger(), "Planning scene or Servo parameters not available");
      return false;
    }

    try {
      planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
      const moveit::core::RobotState& state = scene->getCurrentState();
      const Eigen::Isometry3d& tcp_transform =
          state.getGlobalLinkTransform(servo_parameters_->ee_frame_name);
      position = tcp_transform.translation();
      orientation = Eigen::Quaterniond(tcp_transform.rotation()).normalized();
      return true;
    } catch (const std::exception& e) {
      RCLCPP_ERROR(node_->get_logger(), "Failed to get TCP pose for frame '%s': %s",
          servo_parameters_->ee_frame_name.c_str(), e.what());
      return false;
    }
  }

  bool initializePoseBinding(
      const Eigen::Vector3d& vr_pos,
      const Eigen::Quaterniond& vr_quat)
  {
    if (!currentArmStateWithinBounds()) {
      return false;
    }

    Eigen::Vector3d tcp_current_pos;
    Eigen::Quaterniond tcp_current_quat;
    if (!getCurrentTcpPose(tcp_current_pos, tcp_current_quat)) {
      return false;
    }

    vr_start_pos_ = vr_pos;
    tcp_start_pos_ = tcp_current_pos;
    const Eigen::Quaterniond base_grip_start =
        arm_script::vr_pose_follow::baseGripOrientationFromVr(vr_quat);
    grip_to_tcp_ = arm_script::vr_pose_follow::gripToTcpOffset(base_grip_start, tcp_current_quat);
    vr_redundancy::JointVec7d q;
    if (getCurrentJointVector(q)) {
      ik_config_.j3_hold_position = q[2];
      RCLCPP_INFO(node_->get_logger(), "J3 hold bound at %.4f rad", ik_config_.j3_hold_position);
    } else {
      RCLCPP_WARN(node_->get_logger(), "Failed to bind J3 hold position; keeping %.4f rad",
                  ik_config_.j3_hold_position);
    }
    binding_active_ = true;
    resetDirectTrajectoryState();

    publishZeroCmd();
    RCLCPP_INFO(node_->get_logger(),
        "VR pose binding initialized: TCP frame=%s start_pos=[%.3f %.3f %.3f]",
        servo_parameters_->ee_frame_name.c_str(),
        tcp_start_pos_.x(), tcp_start_pos_.y(), tcp_start_pos_.z());
    return true;
  }

  bool currentArmStateWithinBounds()
  {
    if (!planning_scene_monitor_ || !planning_scene_monitor_->getPlanningScene() || !jmg_) {
      return true;
    }

    planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
    const moveit::core::RobotState& state = scene->getCurrentState();
    bool ok = true;
    for (const auto* jm : jmg_->getActiveJointModels()) {
      const std::string& variable = jm->getName();
      const auto& bounds = jm->getVariableBounds(variable);
      if (!bounds.position_bounded_) {
        continue;
      }
      const double q = state.getVariablePosition(variable);
      constexpr double kTolerance = 0.02;
      if (q < bounds.min_position_ - kTolerance || q > bounds.max_position_ + kTolerance) {
        RCLCPP_ERROR_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 1000,
            "VR tracking blocked: %s=%.4f outside URDF bounds [%.4f, %.4f]. "
            "Fix joint_direction/joint_offset or URDF limits before enabling VR.",
            variable.c_str(), q, bounds.min_position_, bounds.max_position_);
        ok = false;
      }
    }
    return ok;
  }

  void publishZeroTwist()
  {
    auto msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
    msg->header.stamp = node_->now();
    msg->header.frame_id = command_frame_id_;
    // 所有分量默认为 0
    twist_pub_->publish(std::move(msg));
  }

  void publishZeroJointJog()
  {
    // 发送全零的 JointJog，让 Servo 平滑停止关节速度。
    auto msg = std::make_unique<control_msgs::msg::JointJog>();
    msg->header.stamp = node_->now();
    msg->header.frame_id = command_frame_id_;
    if (jmg_) {
      for (auto* jm : jmg_->getActiveJointModels()) {
        msg->joint_names.push_back(jm->getName());
      }
      msg->velocities.assign(msg->joint_names.size(), 0.0);
    }
    joint_pub_->publish(std::move(msg));
  }

  bool getCurrentJointVector(vr_redundancy::JointVec7d& q)
  {
    if (!planning_scene_monitor_ || !jmg_) {
      return false;
    }
    planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
    moveit::core::RobotState state = scene->getCurrentState();
    state.update();
    Eigen::VectorXd q_dyn;
    state.copyJointGroupPositions(jmg_, q_dyn);
    if (q_dyn.size() != 7) {
      return false;
    }
    q = q_dyn;
    return true;
  }

  bool getLatestArmJointStateVector(vr_redundancy::JointVec7d& q)
  {
    if (!jmg_) {
      return false;
    }

    sensor_msgs::msg::JointState::SharedPtr joint_state;
    {
      std::lock_guard<std::mutex> lock(joint_state_mutex_);
      joint_state = latest_joint_state_;
    }
    if (!joint_state || joint_state->position.size() < joint_state->name.size()) {
      return false;
    }

    for (size_t i = 0; i < jmg_->getActiveJointModels().size() && i < 7; ++i) {
      const std::string& joint_name = jmg_->getActiveJointModels()[i]->getName();
      const auto it = std::find(joint_state->name.begin(), joint_state->name.end(), joint_name);
      if (it == joint_state->name.end()) {
        return false;
      }
      const size_t index = static_cast<size_t>(std::distance(joint_state->name.begin(), it));
      if (index >= joint_state->position.size()) {
        return false;
      }
      q[static_cast<int>(i)] = joint_state->position[index];
    }
    return true;
  }

  void resetDirectTrajectoryState()
  {
    direct_command_initialized_ = false;
    direct_command_position_.setZero();
    direct_filtered_velocity_.setZero();
    direct_j3_hold_position_ = 0.0;
  }

  void publishZeroDirectTrajectory()
  {
    if (!jmg_ || !direct_trajectory_pub_) {
      return;
    }

    if (!direct_command_initialized_) {
      return;
    }

    direct_filtered_velocity_.setZero();
    publishDirectTrajectoryPoint(direct_command_position_, direct_filtered_velocity_);
  }

  void publishControlDebug(const Eigen::Vector3d& position_error,
                           const Eigen::Vector3d& rotation_error,
                           const Eigen::Vector3d& linear_vel,
                           const Eigen::Vector3d& angular_vel,
                           const vr_redundancy::JointVec7d& raw_q_dot,
                           const vr_redundancy::JointVec7d& unitless_joint_cmd)
  {
    if (!control_debug_pub_) return;
    auto msg = std_msgs::msg::Float64MultiArray();
    msg.data.reserve(18);
    msg.data.push_back(position_error.norm());
    msg.data.push_back(rotation_error.norm());
    msg.data.push_back(linear_vel.norm());
    msg.data.push_back(angular_vel.norm());
    for (int i = 0; i < 7; ++i) {
      msg.data.push_back(raw_q_dot[i]);
    }
    for (int i = 0; i < 7; ++i) {
      msg.data.push_back(unitless_joint_cmd[i]);
    }
    control_debug_pub_->publish(msg);
  }

  // 按当前模式发送"零指令"。
  // 注意：Servo 内部优先采用 TwistStamped（servo_calcs.cpp:394），混合发零 twist
  // 和零 jog 会让 joint 路径被屏蔽，因此必须严格按模式只发一种。
  void publishZeroCmd()
  {
    if (use_joint_servo_output_.load()) {
      if (use_direct_trajectory_output_.load()) {
        publishZeroDirectTrajectory();
      } else {
        publishZeroJointJog();
      }
    } else {
      publishZeroTwist();
    }
  }

  void publishDirectTrajectoryPoint(const vr_redundancy::JointVec7d& positions,
                                    const vr_redundancy::JointVec7d& velocities)
  {
    auto msg = std::make_unique<trajectory_msgs::msg::JointTrajectory>();
    msg->header.stamp = node_->now();
    msg->joint_names.reserve(7);
    for (auto* jm : jmg_->getActiveJointModels()) {
      msg->joint_names.push_back(jm->getName());
    }

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(positions.data(), positions.data() + 7);
    point.velocities.assign(velocities.data(), velocities.data() + 7);
    point.time_from_start = rclcpp::Duration::from_seconds(direct_smoothing_cfg_.dt);
    msg->points.push_back(point);
    direct_trajectory_pub_->publish(std::move(msg));
  }

  // 冗余 IK 路径：linear_vel/angular_vel (m/s, rad/s, base_link) → 7 关节 JointJog
  void publishRedundantJointCmd(const Eigen::Vector3d& linear_vel,
                                const Eigen::Vector3d& angular_vel,
                                const Eigen::Vector3d& pos_err_for_log,
                                const Eigen::Vector3d& rot_err_for_log)
  {
    if (!ik_ready_ || !jmg_) {
      publishZeroCmd();
      return;
    }

    // 1) 取当前 RobotState 和 Jacobian
    moveit::core::RobotStatePtr state;
    {
      planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
      state = std::make_shared<moveit::core::RobotState>(scene->getCurrentState());
    }
    state->update();

    Eigen::MatrixXd J_dyn = state->getJacobian(jmg_);
    if (J_dyn.rows() != 6 || J_dyn.cols() != 7) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
          "Unexpected Jacobian size %ldx%ld, expected 6x7", J_dyn.rows(), J_dyn.cols());
      publishZeroCmd();
      return;
    }

    vr_redundancy::Jacobian67d J = J_dyn;

    Eigen::VectorXd q_dyn;
    state->copyJointGroupPositions(jmg_, q_dyn);
    if (q_dyn.size() != 7) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
          "Unexpected joint count %ld, expected 7", q_dyn.size());
      publishZeroCmd();
      return;
    }
    vr_redundancy::JointVec7d q = q_dyn;

    vr_redundancy::TaskVec6d x_dot;
    x_dot << linear_vel, angular_vel;

    vr_redundancy::JointVec7d q_dot;
    if (!vr_redundancy::solveRedundantIk(J, q, x_dot, ik_config_, q_dot)) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
          "Redundant IK solve failed; publishing zero command");
      publishZeroCmd();
      return;
    }

    if (use_direct_trajectory_output_.load()) {
      publishDirectTrajectoryCmd(q, q_dot, pos_err_for_log, rot_err_for_log, linear_vel, angular_vel);
      return;
    }

    vr_redundancy::JointVec7d unitless = vr_redundancy::normalizeToUnitless(
        q_dot, ik_servo_joint_scale_, ik_joint_component_deadband_);
    publishControlDebug(pos_err_for_log, rot_err_for_log, linear_vel, angular_vel, q_dot, unitless);

    if (unitless.isZero(0.0)) {
      publishZeroJointJog();
    } else {
      auto msg = std::make_unique<control_msgs::msg::JointJog>();
      msg->header.stamp = node_->now();
      msg->header.frame_id = command_frame_id_;
      msg->joint_names.reserve(7);
      for (auto* jm : jmg_->getActiveJointModels()) {
        msg->joint_names.push_back(jm->getName());
      }
      msg->velocities.assign(unitless.data(), unitless.data() + 7);
      joint_pub_->publish(std::move(msg));
    }

    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
        "VR pose-follow (redundant IK): pos_err=%.3fm rot_err=%.3frad "
        "q_dot=[%.2f %.2f %.2f %.2f %.2f %.2f %.2f]",
        pos_err_for_log.norm(), rot_err_for_log.norm(),
        q_dot[0], q_dot[1], q_dot[2], q_dot[3], q_dot[4], q_dot[5], q_dot[6]);
  }

  void publishDirectTrajectoryCmd(const vr_redundancy::JointVec7d& current_q,
                                  const vr_redundancy::JointVec7d& raw_q_dot,
                                  const Eigen::Vector3d& pos_err_for_log,
                                  const Eigen::Vector3d& rot_err_for_log,
                                  const Eigen::Vector3d& linear_vel,
                                  const Eigen::Vector3d& angular_vel)
  {
    (void)current_q;
    if (!direct_command_initialized_) {
      vr_redundancy::JointVec7d initial_q;
      if (!getLatestArmJointStateVector(initial_q)) {
        RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
            "Direct trajectory blocked: no complete latest arm joint_states sample");
        publishControlDebug(
            pos_err_for_log, rot_err_for_log, linear_vel, angular_vel,
            raw_q_dot, vr_redundancy::JointVec7d::Zero());
        return;
      }
      direct_command_position_ = initial_q;
      direct_filtered_velocity_.setZero();
      direct_j3_hold_position_ = initial_q[2];
      direct_command_initialized_ = true;
    }

    vr_redundancy::JointVec7d desired_q_dot =
        vr_joint_trajectory::applyJ3Hold(
            raw_q_dot,
            direct_command_position_,
            direct_j3_hold_position_,
            pos_err_for_log.norm(),
            rot_err_for_log.norm(),
            direct_smoothing_cfg_);

    desired_q_dot = vr_joint_trajectory::rateLimitVelocity(
        desired_q_dot, direct_filtered_velocity_, direct_smoothing_cfg_);
    direct_filtered_velocity_ = vr_joint_trajectory::lowPassVelocity(
        desired_q_dot, direct_filtered_velocity_, direct_smoothing_cfg_.filter_alpha);
    direct_command_position_ = vr_joint_trajectory::integratePosition(
        direct_command_position_, direct_filtered_velocity_, ik_config_, direct_smoothing_cfg_.dt);

    const vr_redundancy::JointVec7d unitless = vr_redundancy::normalizeToUnitless(
        direct_filtered_velocity_, ik_servo_joint_scale_, ik_joint_component_deadband_);
    publishControlDebug(
        pos_err_for_log, rot_err_for_log, linear_vel, angular_vel, raw_q_dot, unitless);

    publishDirectTrajectoryPoint(direct_command_position_, direct_filtered_velocity_);

    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
        "VR pose-follow (direct trajectory): pos_err=%.3fm rot_err=%.3frad "
        "qdot_raw=[%.2f %.2f %.2f %.2f %.2f %.2f %.2f] "
        "qdot_cmd=[%.2f %.2f %.2f %.2f %.2f %.2f %.2f]",
        pos_err_for_log.norm(), rot_err_for_log.norm(),
        raw_q_dot[0], raw_q_dot[1], raw_q_dot[2], raw_q_dot[3], raw_q_dot[4], raw_q_dot[5], raw_q_dot[6],
        direct_filtered_velocity_[0], direct_filtered_velocity_[1], direct_filtered_velocity_[2],
        direct_filtered_velocity_[3], direct_filtered_velocity_[4], direct_filtered_velocity_[5],
        direct_filtered_velocity_[6]);
  }

  // Servo 启动后初始化冗余 IK solver：缓存 JointModelGroup、按名字查 J5/J6 索引、读参数。
  void initializeRedundantIkSolver()
  {
    if (!planning_scene_monitor_ || !planning_scene_monitor_->getPlanningScene()) {
      RCLCPP_WARN(node_->get_logger(),
          "PlanningSceneMonitor not ready; skipping redundant IK init");
      return;
    }

    {
      planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
      jmg_ = scene->getRobotModel()->getJointModelGroup(
          servo_parameters_->move_group_name);
    }

    if (!jmg_ || jmg_->getActiveJointModels().size() != 7) {
      const size_t active_count = jmg_ ? jmg_->getActiveJointModels().size() : 0;
      RCLCPP_FATAL(node_->get_logger(),
          "Redundant IK requires arm group with 7 active joints, got %zu", active_count);
      throw std::runtime_error("arm group joint count mismatch for redundant IK");
    }

    // 解析腕部关节在 active joints 中的索引（URDF tree 顺序，不能假定等于 SRDF 顺序）
    int j4_idx = -1, j5_idx = -1, j6_idx = -1, j7_idx = -1;
    for (size_t i = 0; i < jmg_->getActiveJointModels().size(); ++i) {
      const std::string& name = jmg_->getActiveJointModels()[i]->getName();
      if (name == "Joint4") j4_idx = static_cast<int>(i);
      if (name == "Joint5") j5_idx = static_cast<int>(i);
      if (name == "Joint6") j6_idx = static_cast<int>(i);
      if (name == "Joint7") j7_idx = static_cast<int>(i);
    }
    if (j4_idx < 0 || j5_idx < 0 || j6_idx < 0 || j7_idx < 0) {
      RCLCPP_FATAL(node_->get_logger(),
          "Redundant IK cannot find Joint4/Joint5/Joint6/Joint7 in active joints");
      throw std::runtime_error("wrist joints not found");
    }

    vr_redundancy::SolverConfig cfg;
    cfg.j4_index = j4_idx;
    cfg.j5_index = j5_idx;
    cfg.j6_index = j6_idx;
    cfg.j7_index = j7_idx;

    node_->get_parameter("vr_redundancy.damping_lambda", cfg.damping_lambda);
    node_->get_parameter("vr_redundancy.max_joint_velocity", cfg.max_joint_velocity);
    node_->get_parameter("vr_redundancy.joint_limit_velocity_margin", cfg.joint_limit_velocity_margin);
    node_->get_parameter("vr_redundancy.servo_joint_scale", ik_servo_joint_scale_);
    node_->get_parameter("vr_redundancy.joint_component_deadband", ik_joint_component_deadband_);
    direct_smoothing_cfg_.max_joint_velocity = cfg.max_joint_velocity;
    node_->get_parameter("vr_redundancy.direct_trajectory_dt", direct_smoothing_cfg_.dt);
    node_->get_parameter("vr_redundancy.direct_trajectory_filter_alpha", direct_smoothing_cfg_.filter_alpha);
    node_->get_parameter(
        "vr_redundancy.direct_trajectory_max_acceleration",
        direct_smoothing_cfg_.max_joint_acceleration);
    node_->get_parameter(
        "vr_redundancy.direct_trajectory_wrist_max_acceleration",
        direct_smoothing_cfg_.wrist_max_joint_acceleration);
    node_->get_parameter("vr_redundancy.j3_hold_position_gain", direct_smoothing_cfg_.j3_hold_position_gain);
    node_->get_parameter("vr_redundancy.j3_hold_max_velocity", direct_smoothing_cfg_.j3_hold_max_velocity);
    node_->get_parameter("vr_redundancy.j3_hold_deadband", direct_smoothing_cfg_.j3_hold_deadband);
    node_->get_parameter(
        "vr_redundancy.j3_hold_position_error_threshold",
        direct_smoothing_cfg_.j3_hold_position_error_threshold);
    node_->get_parameter(
        "vr_redundancy.j3_hold_rotation_error_threshold",
        direct_smoothing_cfg_.j3_hold_rotation_error_threshold);

    std::vector<double> weights;
    node_->get_parameter("vr_redundancy.joint_cost_weights", weights);
    if (weights.size() == 7) {
      for (int i = 0; i < 7; ++i) cfg.joint_cost_weights[i] = weights[i];
    } else {
      RCLCPP_WARN(node_->get_logger(),
          "vr_redundancy.joint_cost_weights has %zu values, expected 7; using defaults",
          weights.size());
    }

    node_->get_parameter("vr_redundancy.nullspace.j4_center_gain",   cfg.nullspace.j4_center_gain);
    node_->get_parameter("vr_redundancy.nullspace.j5_center_gain",   cfg.nullspace.j5_center_gain);
    node_->get_parameter("vr_redundancy.nullspace.j6_center_gain",   cfg.nullspace.j6_center_gain);
    node_->get_parameter("vr_redundancy.nullspace.j7_center_gain",   cfg.nullspace.j7_center_gain);
    node_->get_parameter("vr_redundancy.nullspace.j4_j7_pair_gain",  cfg.nullspace.j4_j7_pair_gain);
    node_->get_parameter("vr_redundancy.nullspace.j5_j6_pair_gain",  cfg.nullspace.j5_j6_pair_gain);
    node_->get_parameter("vr_redundancy.nullspace.j3_hold_gain",     cfg.nullspace.j3_hold_gain);
    node_->get_parameter("vr_redundancy.nullspace.j3_hold_deadband", cfg.nullspace.j3_hold_deadband);
    node_->get_parameter("vr_redundancy.nullspace.j3_hold_max_velocity", cfg.nullspace.j3_hold_max_velocity);
    node_->get_parameter("vr_redundancy.nullspace.limit_avoid_gain", cfg.nullspace.limit_avoid_gain);
    node_->get_parameter("vr_redundancy.nullspace.limit_margin",     cfg.nullspace.limit_margin);

    // 从 URDF joint model 拿实际硬限位；Joint3 是非对称限位，必须保留上下界。
    for (size_t i = 0; i < jmg_->getActiveJointModels().size() && i < 7; ++i) {
      const auto* jm = jmg_->getActiveJointModels()[i];
      const auto& b = jm->getVariableBounds(jm->getName());
      if (b.position_bounded_) {
        cfg.joint_lower_limits[static_cast<int>(i)] = b.min_position_;
        cfg.joint_upper_limits[static_cast<int>(i)] = b.max_position_;
      }
    }

    // 腕部旧版参数仍用于 roll/pitch nullspace 形态项。
    const auto* jm4 = jmg_->getActiveJointModels()[j4_idx];
    const auto* jm5 = jmg_->getActiveJointModels()[j5_idx];
    const auto* jm6 = jmg_->getActiveJointModels()[j6_idx];
    const auto* jm7 = jmg_->getActiveJointModels()[j7_idx];
    const auto& b4 = jm4->getVariableBounds(jm4->getName());
    const auto& b5 = jm5->getVariableBounds(jm5->getName());
    const auto& b6 = jm6->getVariableBounds(jm6->getName());
    const auto& b7 = jm7->getVariableBounds(jm7->getName());
    if (b4.position_bounded_) cfg.j4_limit = std::min(std::abs(b4.min_position_), std::abs(b4.max_position_));
    if (b5.position_bounded_) cfg.j5_limit = std::min(std::abs(b5.min_position_), std::abs(b5.max_position_));
    if (b6.position_bounded_) cfg.j6_limit = std::min(std::abs(b6.min_position_), std::abs(b6.max_position_));
    if (b7.position_bounded_) cfg.j7_limit = std::min(std::abs(b7.min_position_), std::abs(b7.max_position_));

    ik_config_ = cfg;
    ik_ready_ = true;

    bool use_joint_out = false;
    node_->get_parameter("vr_redundancy.use_joint_servo_output", use_joint_out);
    use_joint_servo_output_ = use_joint_out;
    bool use_direct_trajectory = false;
    node_->get_parameter("vr_redundancy.direct_trajectory_output", use_direct_trajectory);
    use_direct_trajectory_output_ = use_direct_trajectory;

    RCLCPP_INFO(node_->get_logger(),
        "Redundant IK ready: J4 idx=%d limit=±%.3f, J5 idx=%d limit=±%.3f, "
        "J6 idx=%d limit=±%.3f, J7 idx=%d limit=±%.3f, J3 bounds=[%.3f, %.3f], "
        "λ=%.3f, limit_velocity_margin=%.3f, use_joint_servo_output=%s, direct_trajectory=%s",
        j4_idx, cfg.j4_limit, j5_idx, cfg.j5_limit,
        j6_idx, cfg.j6_limit, j7_idx, cfg.j7_limit,
        cfg.joint_lower_limits[2], cfg.joint_upper_limits[2],
        cfg.damping_lambda, cfg.joint_limit_velocity_margin,
        use_joint_out ? "true" : "false",
        use_direct_trajectory ? "true" : "false");
  }

  void moveToPose(const std::string& pose_name)
  {
    try {
      if (!move_group_) {
        RCLCPP_ERROR(node_->get_logger(), "MoveGroupInterface not initialized!");
        return;
      }

      move_group_->setGoalPositionTolerance(0.01);
      move_group_->setGoalOrientationTolerance(0.01);

      // 使用最新的 joint_states 作为起始状态
      if (planning_scene_monitor_) {
        planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
        moveit::core::RobotState start_state = scene->getCurrentState();

        {
          std::lock_guard<std::mutex> lock(joint_state_mutex_);
          if (latest_joint_state_) {
            start_state.setVariablePositions(
                latest_joint_state_->name, latest_joint_state_->position);
            start_state.update();
          }
        }

        move_group_->setStartState(start_state);
      } else {
        move_group_->setStartStateToCurrentState();
      }

      move_group_->setNamedTarget(pose_name);

      RCLCPP_INFO(node_->get_logger(), "Planning to pose: %s", pose_name.c_str());

      moveit::planning_interface::MoveGroupInterface::Plan plan;
      bool success = (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

      if (success) {
        RCLCPP_INFO(node_->get_logger(), "Executing plan...");
        move_group_->execute(plan);
      } else {
        RCLCPP_ERROR(node_->get_logger(), "Planning failed!");
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(node_->get_logger(), "Exception in moveToPose: %s", e.what());
    }
  }

  // =============================================
  // 成员变量
  // =============================================
  std::shared_ptr<rclcpp::Node> node_;

  // Servo
  std::shared_ptr<const moveit_servo::ServoParameters> servo_parameters_;
  std::unique_ptr<moveit_servo::Servo> servo_;
  planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;
  std::atomic<bool> servo_enabled_{false};
  std::string command_frame_id_ = "base_link";

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr joint_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr direct_trajectory_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr control_debug_pub_;

  // Subscribers
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr debug_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr servo_status_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

  // Joint state
  sensor_msgs::msg::JointState::SharedPtr latest_joint_state_;
  std::mutex joint_state_mutex_;

  // Gripper fake states
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gripper_pub_;
  rclcpp::TimerBase::SharedPtr gripper_timer_;

  // Timeout
  rclcpp::TimerBase::SharedPtr timeout_timer_;

  // MoveGroup
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::atomic<bool> is_moving_{false};

  // VR 跟踪状态
  std::atomic<bool> tracking_active_{false};
  Eigen::Vector3d prev_pos_{0, 0, 0};
  Eigen::Quaterniond prev_quat_{1, 0, 0, 0};  // w, x, y, z — identity
  bool last_pose_valid_{false};
  std::chrono::steady_clock::time_point last_pose_time_;

  // grip_pose 目标位姿绑定状态
  std::atomic<bool> binding_active_{false};
  std::atomic<bool> tracking_faulted_{false};
  Eigen::Vector3d vr_start_pos_{0, 0, 0};
  Eigen::Vector3d tcp_start_pos_{0, 0, 0};
  Eigen::Quaterniond grip_to_tcp_{1, 0, 0, 0};

  // 按键状态
  std::map<int, int> last_button_states_;
  int last_btn_menu_ = 0;
  int8_t last_servo_status_ = 99;

  // 冗余 IK 相关
  const moveit::core::JointModelGroup* jmg_ = nullptr;
  vr_redundancy::SolverConfig ik_config_{};
  double ik_servo_joint_scale_ = 0.5;
  double ik_joint_component_deadband_ = 0.02;
  bool ik_ready_ = false;
  std::atomic<bool> use_joint_servo_output_{false};
  std::atomic<bool> use_direct_trajectory_output_{false};
  vr_joint_trajectory::SmoothCommandConfig direct_smoothing_cfg_{};
  bool direct_command_initialized_ = false;
  vr_redundancy::JointVec7d direct_command_position_ = vr_redundancy::JointVec7d::Zero();
  vr_redundancy::JointVec7d direct_filtered_velocity_ = vr_redundancy::JointVec7d::Zero();
  double direct_j3_hold_position_ = 0.0;
};

} // namespace arm_script

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<arm_script::VrServoNode>(options);
  rclcpp::spin(node->getNode());
  rclcpp::shutdown();
  return 0;
}
