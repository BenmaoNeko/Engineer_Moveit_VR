#pragma once

#include "arm_hardware_interface/dm_can_transport.hpp"
#include "arm_hardware_interface/joint_coupling.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include "pinocchio/multibody/model.hpp"
#include "pinocchio/multibody/data.hpp"

#include <Eigen/Core>
#include <chrono>
#include <atomic>
#include <mutex>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace arm_hardware_interface {

/// Per-motor configuration parsed from URDF ros2_control parameters.
struct MotorConfig {
    std::string joint_name;
    uint32_t esc_id = 0;       ///< CAN ID used to send control frames
    uint32_t master_id = 0;    ///< CAN ID used by motor for feedback frames
    double mit_kp = 30.0;
    double mit_kd = 1.0;
    double mit_t_ff = 0.0;
    double joint_direction = 1.0; ///< Sign/scale: ros_angle = direction * motor_angle + offset
    double joint_offset = 0.0;
    float p_max = 3.141593f;
    float v_max = 30.0f;
    float t_max = 10.0f;
    int can_bus_index = 0;     ///< 0 or 1, selects which CAN interface
    std::size_t joint_index = 0; ///< Index in info_.joints / hw_* arrays

    bool has_feedback = false;
    uint8_t last_error_code = 0;
};

/**
 * Full DM CAN System — drives all arm joints over two SocketCAN buses.
 *
 * Each joint has independent CAN ID, MIT gains, and limit parameters.
 * Gravity compensation is provided via Pinocchio RNEA.
 */
class ArmFullDmCanSystem : public hardware_interface::SystemInterface
{
public:
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    void load_initial_positions();
    bool try_set_realtime_priority();
    void update_motor_feedback(const MotorConfig& mc, double motor_position, double motor_velocity,
                               bool align_command);
    void refresh_j3_belt_coupled_state(bool align_command);
    double motor_position_command(const MotorConfig& mc) const;
    double motor_velocity_command(const MotorConfig& mc) const;
    double motor_torque_command(const MotorConfig& mc,
                                const std::vector<double>& joint_torque_commands) const;
    void append_motor_debug(std::vector<double>& values,
                            const MotorConfig& mc,
                            double motor_position_cmd,
                            double motor_velocity_cmd,
                            double joint_gravity_torque,
                            double motor_gravity_torque,
                            double total_t_ff) const;
    bool should_publish_debug();
    void publish_debug_sample(const std::vector<double>& values);

    // Joint state/command arrays (indexed same as info_.joints)
    std::vector<double> hw_positions_;
    std::vector<double> hw_velocities_;
    std::vector<double> hw_position_commands_;
    std::vector<double> hw_velocity_commands_;
    std::vector<double> initial_positions_;
    std::vector<double> raw_motor_positions_;
    std::vector<double> raw_motor_velocities_;
    std::vector<double> motor_positions_;
    std::vector<double> motor_velocities_;
    std::vector<bool> feedback_seen_;

    // Two CAN buses
    static constexpr int kCanBusCount = 2;
    std::string can_ifaces_[kCanBusCount] = {"can0", "can1"};
    DmCanTransport transports_[kCanBusCount];

    // Motor configurations (one per controlled joint)
    std::vector<MotorConfig> motors_;
    bool j3_belt_coupling_enabled_ = true;
    double j3_belt_coupling_ratio_ = kDefaultJ3BeltCouplingRatio;
    bool ignore_velocity_commands_ = false;
    bool has_joint2_index_ = false;
    bool has_joint3_index_ = false;
    std::size_t joint2_index_ = 0;
    std::size_t joint3_index_ = 0;
    bool j3_belt_debug_logged_ = false;

    bool active_ = false;
    std::chrono::steady_clock::time_point activation_completed_at_{};
    bool activation_timing_armed_ = false;
    bool first_write_logged_ = false;
    bool error_before_first_write_logged_ = false;
    std::atomic<bool> activation_keepalive_running_{false};
    std::thread activation_keepalive_thread_;
    std::mutex can_send_mutexes_[kCanBusCount];
    rclcpp::Node::SharedPtr debug_node_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub_;
    std::chrono::steady_clock::time_point last_debug_publish_at_{};

    // Pinocchio gravity compensation
    pinocchio::Model model_;
    std::unique_ptr<pinocchio::Data> data_;
    Eigen::VectorXd q_;
    std::vector<int> pinocchio_q_indices_;
};

}  // namespace arm_hardware_interface
