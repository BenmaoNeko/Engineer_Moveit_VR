#include "arm_hardware_interface/arm_hybrid_dm_can_system.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <thread>

namespace arm_hardware_interface {

namespace {

rclcpp::Logger logger() {
    return rclcpp::get_logger("ArmHybridDmCanSystem");
}

}  // namespace

hardware_interface::CallbackReturn ArmHybridDmCanSystem::on_init(const hardware_interface::HardwareInfo & info) {
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    const std::size_t joint_count = info_.joints.size();
    hw_positions_.assign(joint_count, 0.0);
    hw_velocities_.assign(joint_count, 0.0);
    hw_position_commands_.assign(joint_count, 0.0);
    hw_velocity_commands_.assign(joint_count, 0.0);
    initial_positions_.assign(joint_count, 0.0);

    if (info_.hardware_parameters.count("can_iface")) {
        can_iface_ = info_.hardware_parameters.at("can_iface");
    }
    if (info_.hardware_parameters.count("real_joint")) {
        real_joint_name_ = info_.hardware_parameters.at("real_joint");
    }
    if (info_.hardware_parameters.count("motor_can_id")) {
        motor_can_id_ = static_cast<uint32_t>(std::stoul(info_.hardware_parameters.at("motor_can_id")));
    }
    if (info_.hardware_parameters.count("master_id")) {
        master_id_ = static_cast<uint32_t>(std::stoul(info_.hardware_parameters.at("master_id")));
    }
    if (info_.hardware_parameters.count("mit_kp")) {
        mit_kp_ = std::stod(info_.hardware_parameters.at("mit_kp"));
    }
    if (info_.hardware_parameters.count("mit_kd")) {
        mit_kd_ = std::stod(info_.hardware_parameters.at("mit_kd"));
    }
    if (info_.hardware_parameters.count("mit_t_ff")) {
        mit_t_ff_ = std::stod(info_.hardware_parameters.at("mit_t_ff"));
    }
    if (info_.hardware_parameters.count("p_max")) {
        p_max_ = std::stod(info_.hardware_parameters.at("p_max"));
    }
    if (info_.hardware_parameters.count("v_max")) {
        v_max_ = std::stod(info_.hardware_parameters.at("v_max"));
    }
    if (info_.hardware_parameters.count("t_max")) {
        t_max_ = std::stod(info_.hardware_parameters.at("t_max"));
    }

    if (!std::isfinite(p_max_) || p_max_ <= 0.0) {
        RCLCPP_ERROR(logger(), "Invalid p_max value %.6f; expected a positive finite limit", p_max_);
        return hardware_interface::CallbackReturn::ERROR;
    }
    if (!std::isfinite(v_max_) || v_max_ <= 0.0) {
        RCLCPP_ERROR(logger(), "Invalid v_max value %.6f; expected a positive finite limit", v_max_);
        return hardware_interface::CallbackReturn::ERROR;
    }

    auto joint_it = std::find_if(
        info_.joints.begin(),
        info_.joints.end(),
        [this](const auto& joint) { return joint.name == real_joint_name_; });
    if (joint_it == info_.joints.end()) {
        RCLCPP_ERROR(logger(), "Real joint %s was not found in ros2_control joints", real_joint_name_.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }
    real_joint_index_ = static_cast<std::size_t>(std::distance(info_.joints.begin(), joint_it));

    load_initial_positions();
    hw_positions_ = initial_positions_;
    hw_position_commands_ = initial_positions_;

    transport_.set_mit_limits(static_cast<float>(p_max_), static_cast<float>(v_max_), static_cast<float>(t_max_));

    RCLCPP_INFO(
        logger(),
        "Hybrid DM CAN hardware initialized: real_joint=%s can_iface=%s can_id=%u master_id=%u",
        real_joint_name_.c_str(),
        can_iface_.c_str(),
        motor_can_id_,
        master_id_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHybridDmCanSystem::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {
    hw_positions_ = initial_positions_;
    hw_velocities_.assign(hw_velocities_.size(), 0.0);
    hw_position_commands_ = initial_positions_;
    hw_velocity_commands_.assign(hw_velocity_commands_.size(), 0.0);
    active_ = false;
    has_feedback_ = false;
    last_feedback_ = DmCanFeedback {};
    last_error_code_ = 0;
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHybridDmCanSystem::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {
    if (!transport_.open(can_iface_)) {
        RCLCPP_ERROR(logger(), "Failed to open CAN interface %s", can_iface_.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }
    if (!transport_.send_enable(motor_can_id_)) {
        RCLCPP_ERROR(logger(), "Failed to enable DM motor %u on %s", motor_can_id_, can_iface_.c_str());
        transport_.close();
        return hardware_interface::CallbackReturn::ERROR;
    }

    const auto wait_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    DmCanFeedback feedback {};
    bool received_feedback = false;
    while (std::chrono::steady_clock::now() < wait_deadline) {
        if (transport_.read_feedback(master_id_, motor_can_id_, feedback)) {
            received_feedback = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (!received_feedback) {
        RCLCPP_ERROR(
            logger(),
            "No feedback received from DM motor %u after enable; refusing to activate to avoid startup jump",
            motor_can_id_);
        (void)transport_.send_disable(motor_can_id_);
        transport_.close();
        return hardware_interface::CallbackReturn::ERROR;
    }

    update_real_joint_feedback(feedback, true);
    active_ = true;

    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHybridDmCanSystem::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {
    if (transport_.is_open()) {
        (void)transport_.send_disable(motor_can_id_);
    }
    transport_.close();
    active_ = false;
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArmHybridDmCanSystem::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        state_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
        state_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
    }
    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> ArmHybridDmCanSystem::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        command_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_position_commands_[i]);
        command_interfaces.emplace_back(
            info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocity_commands_[i]);
    }
    return command_interfaces;
}

hardware_interface::return_type ArmHybridDmCanSystem::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
    if (!active_) {
        return hardware_interface::return_type::OK;
    }

    DmCanFeedback feedback {};
    while (transport_.read_feedback(master_id_, motor_can_id_, feedback)) {
        update_real_joint_feedback(feedback, false);
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArmHybridDmCanSystem::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        if (i == real_joint_index_) {
            continue;
        }
        hw_positions_[i] = hw_position_commands_[i];
        hw_velocities_[i] = hw_velocity_commands_[i];
    }

    if (!active_) {
        return hardware_interface::return_type::OK;
    }

    if (!has_feedback_) {
        return hardware_interface::return_type::OK;
    }

    const double clamped_position = clamp_position_command(hw_position_commands_[real_joint_index_]);
    const double clamped_velocity = clamp_velocity_command(hw_velocity_commands_[real_joint_index_]);
    hw_position_commands_[real_joint_index_] = clamped_position;
    hw_velocity_commands_[real_joint_index_] = clamped_velocity;

    const bool sent = transport_.send_mit(
        motor_can_id_,
        static_cast<float>(clamped_position),
        static_cast<float>(clamped_velocity),
        static_cast<float>(mit_kp_),
        static_cast<float>(mit_kd_),
        static_cast<float>(mit_t_ff_));

    if (!sent) {
        RCLCPP_ERROR(
            logger(),
            "Failed to send MIT command to DM motor %u on %s",
            motor_can_id_,
            can_iface_.c_str());
    }

    return sent ? hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

void ArmHybridDmCanSystem::load_initial_positions() {
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        for (const auto& state_interface : info_.joints[i].state_interfaces) {
            if (state_interface.name != hardware_interface::HW_IF_POSITION) {
                continue;
            }
            if (!state_interface.initial_value.empty()) {
                initial_positions_[i] = std::stod(state_interface.initial_value);
            }
        }
    }
}

double ArmHybridDmCanSystem::clamp_position_command(double value) const {
    return std::clamp(value, -p_max_, p_max_);
}

double ArmHybridDmCanSystem::clamp_velocity_command(double value) const {
    return std::clamp(value, -v_max_, v_max_);
}

void ArmHybridDmCanSystem::update_real_joint_feedback(const DmCanFeedback& feedback, bool align_command) {
    if (has_feedback_ && feedback.error != last_error_code_) {
        if (feedback.error == 0) {
            RCLCPP_INFO(
                logger(),
                "DM motor %u error cleared",
                motor_can_id_);
        } else {
            RCLCPP_WARN(
                logger(),
                "DM motor %u reported error code %u",
                motor_can_id_,
                feedback.error);
        }
    } else if (!has_feedback_ && feedback.error != 0) {
        RCLCPP_WARN(
            logger(),
            "DM motor %u initial feedback reported error code %u",
            motor_can_id_,
            feedback.error);
    }

    last_error_code_ = feedback.error;
    last_feedback_ = feedback;
    has_feedback_ = true;
    hw_positions_[real_joint_index_] = feedback.position;
    hw_velocities_[real_joint_index_] = feedback.velocity;
    if (align_command) {
        hw_position_commands_[real_joint_index_] = feedback.position;
        hw_velocity_commands_[real_joint_index_] = 0.0;
    }
}

}  // namespace arm_hardware_interface

PLUGINLIB_EXPORT_CLASS(arm_hardware_interface::ArmHybridDmCanSystem, hardware_interface::SystemInterface)
