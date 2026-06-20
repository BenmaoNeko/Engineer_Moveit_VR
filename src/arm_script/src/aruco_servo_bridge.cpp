/**
 * ArUco Teleop Servo Bridge (Relay + Diagnostics)
 * 
 * 数据流:
 *   ArUco Node → /aruco_teleop/delta_twist_cmds → [订阅] 
 *     → 中继转发 → ~/delta_twist_cmds → [Servo 内部订阅]
 *     → IK → /arm_controller/joint_trajectory → mock_components → RViz
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <std_msgs/msg/int8.hpp>
#include <moveit_servo/servo.h>
#include <moveit_servo/servo_parameters.h>

namespace arm_script
{

class ArucoServoBridge
{
public:
  ArucoServoBridge(const rclcpp::NodeOptions& options)
    : node_(std::make_shared<rclcpp::Node>("aruco_servo_bridge", options))
  {
    // 1. 加载 Servo 参数
    auto servo_parameters = moveit_servo::ServoParameters::makeServoParameters(node_);
    if (!servo_parameters)
    {
      RCLCPP_FATAL(node_->get_logger(), "Failed to load servo parameters");
      throw std::runtime_error("Failed to load servo parameters");
    }

    // ★ 诊断: 打印关键参数
    RCLCPP_INFO(node_->get_logger(), "=== Servo 参数诊断 ===");
    RCLCPP_INFO(node_->get_logger(), "  command_in_type: %s", servo_parameters->command_in_type.c_str());
    RCLCPP_INFO(node_->get_logger(), "  cartesian_command_in_topic: %s", servo_parameters->cartesian_command_in_topic.c_str());
    RCLCPP_INFO(node_->get_logger(), "  command_out_topic: %s", servo_parameters->command_out_topic.c_str());
    RCLCPP_INFO(node_->get_logger(), "  planning_frame: %s", servo_parameters->planning_frame.c_str());
    RCLCPP_INFO(node_->get_logger(), "  ee_frame_name: %s", servo_parameters->ee_frame_name.c_str());
    RCLCPP_INFO(node_->get_logger(), "  robot_link_command_frame: %s", servo_parameters->robot_link_command_frame.c_str());
    RCLCPP_INFO(node_->get_logger(), "  move_group_name: %s", servo_parameters->move_group_name.c_str());
    RCLCPP_INFO(node_->get_logger(), "  publish_period: %.4f", servo_parameters->publish_period);
    RCLCPP_INFO(node_->get_logger(), "  incoming_command_timeout: %.2f", servo_parameters->incoming_command_timeout);
    RCLCPP_INFO(node_->get_logger(), "  smoothing_filter: %s", servo_parameters->smoothing_filter_plugin_name.c_str());
    RCLCPP_INFO(node_->get_logger(), "  publish_joint_positions: %s", servo_parameters->publish_joint_positions ? "true" : "false");
    RCLCPP_INFO(node_->get_logger(), "  publish_joint_velocities: %s", servo_parameters->publish_joint_velocities ? "true" : "false");

    // 保存 Servo 的内部话题名
    servo_internal_topic_ = servo_parameters->cartesian_command_in_topic;
    servo_output_topic_ = servo_parameters->command_out_topic;

    // 2. 初始化 PlanningSceneMonitor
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

    // 3. 创建并启动 Servo
    servo_ = std::make_unique<moveit_servo::Servo>(node_, servo_parameters, planning_scene_monitor_);
    servo_->start();
    RCLCPP_INFO(node_->get_logger(), "MoveIt Servo started.");

    // 4. 创建中继 Publisher (发布到 Servo 的内部话题)
    twist_relay_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
        servo_internal_topic_, 10);
    RCLCPP_INFO(node_->get_logger(), "中继 Publisher → %s", servo_internal_topic_.c_str());

    // 5. 订阅 ArUco 外部话题
    aruco_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
        "/aruco_teleop/delta_twist_cmds", 10,
        std::bind(&ArucoServoBridge::arucoCallback, this, std::placeholders::_1));

    // 6. ★ 诊断: 监控 Servo 输出 (验证 IK 管线)
    traj_diag_sub_ = node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        servo_output_topic_, 10,
        [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
          traj_count_++;
          if (traj_count_ <= 3 || traj_count_ % 200 == 0) {
            std::string joints_str;
            if (!msg->points.empty()) {
              for (size_t i = 0; i < msg->points[0].positions.size() && i < msg->joint_names.size(); i++) {
                joints_str += msg->joint_names[i] + ":" + std::to_string(msg->points[0].positions[i]) + " ";
              }
            }
            RCLCPP_INFO(node_->get_logger(), 
                "★ Servo输出 #%lu joints=%zu: %s",
                traj_count_, msg->joint_names.size(), joints_str.c_str());
          }
        });

    // 7. ★ 诊断: 监控 Servo 状态
    std::string status_topic = servo_parameters->status_topic;
    servo_status_sub_ = node_->create_subscription<std_msgs::msg::Int8>(
        status_topic, 10,
        [this](const std_msgs::msg::Int8::SharedPtr msg) {
          if (msg->data != last_servo_status_) {
            // Status codes: 0=NO_WARNING, -1=DECEL_SINGULARITY, -2=HALT_SINGULARITY,
            //               -3=DECEL_COLLISION, -4=HALT_COLLISION, -5=JOINT_BOUND
            const char* status_names[] = {"NO_WARNING", "DECEL_SINGULARITY", "HALT_SINGULARITY",
                                          "DECEL_COLLISION", "HALT_COLLISION", "JOINT_BOUND"};
            int idx = -msg->data;
            const char* name = (idx >= 0 && idx < 6) ? status_names[idx] : "UNKNOWN";
            RCLCPP_WARN(node_->get_logger(), "★ Servo 状态变更: %d (%s)", msg->data, name);
            last_servo_status_ = msg->data;
          }
        });

    // 8. 发布 fake gripper states
    gripper_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    gripper_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100), [this](){
      auto msg = std::make_unique<sensor_msgs::msg::JointState>();
      msg->header.stamp = node_->now();
      msg->name = {"gripper_left", "gripper_right"};
      msg->position = {-0.04, 0.04};
      msg->velocity = {0.0, 0.0};
      msg->effort = {0.0, 0.0};
      gripper_pub_->publish(std::move(msg));
    });

    RCLCPP_INFO(node_->get_logger(), 
        "=== ArUco Servo Bridge 已就绪 ===\n"
        "  ArUco → /aruco_teleop/delta_twist_cmds → [中继] → %s → Servo → %s\n"
        "  Servo 状态: %s\n"
        "================================",
        servo_internal_topic_.c_str(), servo_output_topic_.c_str(), status_topic.c_str());
  }

  std::shared_ptr<rclcpp::Node> getNode() { return node_; }

private:
  void arucoCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
  {
    relay_count_++;

    bool has_motion = std::abs(msg->twist.linear.x) > 0.001 ||
                      std::abs(msg->twist.linear.y) > 0.001 ||
                      std::abs(msg->twist.linear.z) > 0.001 ||
                      std::abs(msg->twist.angular.x) > 0.001 ||
                      std::abs(msg->twist.angular.y) > 0.001 ||
                      std::abs(msg->twist.angular.z) > 0.001;

    // 前5帧详细输出，之后节流
    if (relay_count_ <= 5) {
      RCLCPP_INFO(node_->get_logger(),
          "中继 #%lu frame_id='%s' stamp=%.3f Lin[%.4f, %.4f, %.4f] Ang[%.4f, %.4f, %.4f]",
          relay_count_, msg->header.frame_id.c_str(),
          msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9,
          msg->twist.linear.x, msg->twist.linear.y, msg->twist.linear.z,
          msg->twist.angular.x, msg->twist.angular.y, msg->twist.angular.z);
    } else if (has_motion) {
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 500,
          "中继 #%lu [有运动] Lin[%.4f, %.4f, %.4f] Ang[%.4f, %.4f, %.4f]",
          relay_count_,
          msg->twist.linear.x, msg->twist.linear.y, msg->twist.linear.z,
          msg->twist.angular.x, msg->twist.angular.y, msg->twist.angular.z);
    } else if (relay_count_ % 100 == 0) {
      RCLCPP_INFO(node_->get_logger(), "中继 #%lu [静止] traj已发=%lu", relay_count_, traj_count_);
    }

    // 坐标对齐: ArUco 世界坐标系和 base_link 的 X/Y 轴方向相反 (绕 Z 轴 180°)
    auto corrected = *msg;
    corrected.twist.linear.x  = -msg->twist.linear.x;
    corrected.twist.linear.y  = -msg->twist.linear.y;
    // Z 轴一致，不翻转
    corrected.twist.angular.x = -msg->twist.angular.x;
    corrected.twist.angular.y = -msg->twist.angular.y;
    // angular.z 也保持不变 (绕 Z 旋转方向一致)

    // 中继转发
    twist_relay_pub_->publish(corrected);
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<moveit_servo::Servo> servo_;
  planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr aruco_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_relay_pub_;
  std::string servo_internal_topic_;
  std::string servo_output_topic_;
  size_t relay_count_ = 0;

  // 诊断
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_diag_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr servo_status_sub_;
  size_t traj_count_ = 0;
  int8_t last_servo_status_ = 99;  // 初值: 触发首次打印

  // Gripper
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gripper_pub_;
  rclcpp::TimerBase::SharedPtr gripper_timer_;
};

} // namespace arm_script

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto bridge = std::make_shared<arm_script::ArucoServoBridge>(options);
  rclcpp::spin(bridge->getNode());
  rclcpp::shutdown();
  return 0;
}
