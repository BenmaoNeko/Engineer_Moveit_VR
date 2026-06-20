#pragma once

#include "arm_hardware_interface/dm_can_transport.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"

#include <string>
#include <vector>

namespace arm_hardware_interface {

class ArmHybridDmCanSystem : public hardware_interface::SystemInterface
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
    double clamp_position_command(double value) const;
    double clamp_velocity_command(double value) const;
    void update_real_joint_feedback(const DmCanFeedback& feedback, bool align_command);

    std::vector<double> hw_positions_;
    std::vector<double> hw_velocities_;
    std::vector<double> hw_position_commands_;
    std::vector<double> hw_velocity_commands_;
    std::vector<double> initial_positions_;

    std::string can_iface_ = "can1";
    std::string real_joint_name_ = "Joint1";
    std::size_t real_joint_index_ = 0;
    uint32_t motor_can_id_ = 1;
    uint32_t master_id_ = 2;
    double mit_kp_ = 30.0;
    double mit_kd_ = 1.0;
    double mit_t_ff_ = 0.0;
    double p_max_ = 3.141593;
    double v_max_ = 30.0;
    double t_max_ = 10.0;

    bool active_ = false;
    bool has_feedback_ = false;
    DmCanTransport transport_;
    DmCanFeedback last_feedback_;
    uint8_t last_error_code_ = 0;
};

}  // namespace arm_hardware_interface
