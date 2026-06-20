#pragma once

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "arm_hardware_interface/linux_uart_device.hpp"
#include "impl/protocol_tx_manager.hpp"
#include "impl/protocol_rx_manager.hpp"
#include "pinocchio/multibody/model.hpp"
#include "pinocchio/multibody/data.hpp"
#include <vector>
#include <memory>
#include <mutex>

namespace arm_hardware_interface {

class ArmSystemHardwareInterface : public hardware_interface::SystemInterface
{
public:
    // Lifecycle node override
    hardware_interface::CallbackReturn
        on_configure(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn
        on_activate(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn
        on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    // SystemInterface override
    hardware_interface::CallbackReturn
        on_init(const hardware_interface::HardwareInfo & info) override;
    
    std::vector<hardware_interface::StateInterface>
        export_state_interfaces() override;
    
    std::vector<hardware_interface::CommandInterface>
        export_command_interfaces() override;

    hardware_interface::return_type
        read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    hardware_interface::return_type
        write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    // Serial Communication
    void on_packet_received(const HAL::UART::Protocol::Packet& packet);
    void parse_feedback_packet(const HAL::UART::Protocol::Packet& packet);

    // Data
    std::vector<double> hw_positions_;
    std::vector<double> hw_velocities_;
    std::vector<double> hw_efforts_;
    std::vector<double> hw_position_commands_;
    std::vector<double> hw_velocity_commands_;
    std::vector<double> hw_effort_commands_;

    // Thread-safe data transfer
    std::mutex state_mutex_;
    std::vector<double> hw_positions_read_;
    std::vector<double> hw_velocities_read_;
    std::vector<double> hw_efforts_read_;

    // Parameters
    int baud_rate_ = 921600;
    uint8_t func_code_send_ = 0x01;
    uint8_t func_code_receive_ = 0x02;

    // Serial Components
    std::unique_ptr<HAL::UART::LinuxUartDevice> uart_device_;
    std::unique_ptr<HAL::UART::Protocol::ProtocolTxManager> tx_manager_;
    std::unique_ptr<HAL::UART::Protocol::ProtocolRxManager> rx_manager_;

    // Pinocchio
    pinocchio::Model model_;
    std::unique_ptr<pinocchio::Data> data_;
    Eigen::VectorXd q_;
    std::vector<int> pinocchio_q_indices_;

    std::mutex data_mutex_;
    
    // Constants
    // static constexpr int MOTOR_COUNT = 7; // Removed for dynamic sizing
    static constexpr float RAW_MAX_VAL = 32767.0f;
    static constexpr float MOTOR_MAX_ANGLE = 180.0f;
    static constexpr float MOTOR_MAX_VELOCITY = 180.0f;
    static constexpr float MOTOR_MAX_TORQUE = 30.0f;
    // static constexpr uint8_t FUNC_CODE_FEEDBACK = 0x02; // Moved to members
    // static constexpr uint8_t FUNC_CODE_COMMAND = 0x01;  // Moved to members
    
    static constexpr float ANGLE_TO_RAW_SCALE = RAW_MAX_VAL / MOTOR_MAX_ANGLE;
    static constexpr float RAW_TO_ANGLE_SCALE = MOTOR_MAX_ANGLE / RAW_MAX_VAL;

    static constexpr float VELOCITY_TO_RAW_SCALE = RAW_MAX_VAL / MOTOR_MAX_VELOCITY;
    static constexpr float RAW_TO_VELOCITY_SCALE = MOTOR_MAX_VELOCITY / RAW_MAX_VAL;

    static constexpr float TORQUE_TO_RAW_SCALE = RAW_MAX_VAL / MOTOR_MAX_TORQUE;
    static constexpr float RAW_TO_TORQUE_SCALE = MOTOR_MAX_TORQUE / RAW_MAX_VAL;
    
    // Convert degrees to radians and vice versa
    static constexpr double DEG_TO_RAD = M_PI / 180.0;
    static constexpr double RAD_TO_DEG = 180.0 / M_PI;

    // Frequency Monitoring
    std::atomic<int> packet_count_{0};
    std::chrono::steady_clock::time_point last_print_time_;

    // Gravity Comp Toggle
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gravity_sub_;
    std::thread node_thread_;
    std::atomic<bool> extra_mass_enabled_{false};
    double original_link7_mass_ = -1.0;
    double extra_mass_amount_ = 0.5; // Default 500g
    
    void gravityCallback(const std_msgs::msg::Bool::SharedPtr msg) {
        bool enable = msg->data;
        if (enable != extra_mass_enabled_) {
            extra_mass_enabled_ = enable;
            // Logging is tricky inside callback if not using member logger
            // We'll rely on periodic check in write() or similar
        }
    }

}; // class ArmSystemHardwareInterface

} // namespace arm_hardware_interface
