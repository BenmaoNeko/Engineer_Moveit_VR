#include "arm_hardware_interface/arm_full_dm_can_system.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/algorithm/rnea.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include <pthread.h>
#include <sched.h>
#include <sys/socket.h>
#include <linux/can.h>

namespace arm_hardware_interface {

namespace {

rclcpp::Logger logger() {
    return rclcpp::get_logger("ArmFullDmCanSystem");
}

double param_double(const std::unordered_map<std::string, std::string>& params,
                    const std::string& key, double default_val) {
    auto it = params.find(key);
    if (it != params.end() && !it->second.empty()) {
        return std::stod(it->second);
    }
    return default_val;
}

uint32_t param_uint(const std::unordered_map<std::string, std::string>& params,
                    const std::string& key, uint32_t default_val) {
    auto it = params.find(key);
    if (it != params.end() && !it->second.empty()) {
        return static_cast<uint32_t>(std::stoul(it->second));
    }
    return default_val;
}

int param_int(const std::unordered_map<std::string, std::string>& params,
              const std::string& key, int default_val) {
    auto it = params.find(key);
    if (it != params.end() && !it->second.empty()) {
        return std::stoi(it->second);
    }
    return default_val;
}

bool param_bool(const std::unordered_map<std::string, std::string>& params,
                const std::string& key, bool default_val) {
    auto it = params.find(key);
    if (it == params.end() || it->second.empty()) {
        return default_val;
    }
    const std::string value = it->second;
    return value == "1" || value == "true" || value == "True" || value == "TRUE" ||
           value == "yes" || value == "on";
}

}  // namespace

// ─────────────────────────────────────────────────────────────────────────────
// Lifecycle: on_init
// ─────────────────────────────────────────────────────────────────────────────

hardware_interface::CallbackReturn ArmFullDmCanSystem::on_init(const hardware_interface::HardwareInfo & info) {
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    const std::size_t joint_count = info_.joints.size();
    hw_positions_.assign(joint_count, 0.0);
    hw_velocities_.assign(joint_count, 0.0);
    hw_position_commands_.assign(joint_count, 0.0);
    hw_velocity_commands_.assign(joint_count, 0.0);
    initial_positions_.assign(joint_count, 0.0);
    raw_motor_positions_.assign(joint_count, 0.0);
    raw_motor_velocities_.assign(joint_count, 0.0);
    motor_positions_.assign(joint_count, 0.0);
    motor_velocities_.assign(joint_count, 0.0);
    feedback_seen_.assign(joint_count, false);

    // ── Hardware-level parameters (CAN interface names) ──
    if (info_.hardware_parameters.count("can_iface_0")) {
        can_ifaces_[0] = info_.hardware_parameters.at("can_iface_0");
    }
    if (info_.hardware_parameters.count("can_iface_1")) {
        can_ifaces_[1] = info_.hardware_parameters.at("can_iface_1");
    }
    j3_belt_coupling_enabled_ =
        param_bool(info_.hardware_parameters, "j3_belt_coupling_enabled", true);
    j3_belt_coupling_ratio_ =
        param_double(info_.hardware_parameters, "j3_belt_coupling_ratio", kDefaultJ3BeltCouplingRatio);
    ignore_velocity_commands_ =
        param_bool(info_.hardware_parameters, "ignore_velocity_commands", false);

    // ── Parse per-joint motor configuration ──
    motors_.clear();
    for (std::size_t i = 0; i < joint_count; ++i) {
        const auto& joint = info_.joints[i];
        const auto& p = joint.parameters;

        if (joint.name == "Joint2") {
            has_joint2_index_ = true;
            joint2_index_ = i;
        } else if (joint.name == "Joint3") {
            has_joint3_index_ = true;
            joint3_index_ = i;
        }

        // Skip joints that don't have motor parameters (e.g. passive gripper joints)
        if (p.find("esc_id") == p.end()) {
            RCLCPP_INFO(logger(), "Joint %s has no esc_id — skipping motor control", joint.name.c_str());
            continue;
        }

        MotorConfig mc;
        mc.joint_name = joint.name;
        mc.joint_index = i;
        mc.esc_id = param_uint(p, "esc_id", 0);
        mc.master_id = param_uint(p, "master_id", mc.esc_id);
        mc.can_bus_index = param_int(p, "can_bus", 0);
        mc.mit_kp = param_double(p, "mit_kp", 30.0);
        mc.mit_kd = param_double(p, "mit_kd", 1.0);
        mc.mit_t_ff = param_double(p, "mit_t_ff", 0.0);
        mc.joint_direction = param_double(p, "joint_direction", 1.0);
        mc.joint_offset = param_double(p, "joint_offset", 0.0);
        mc.p_max = static_cast<float>(param_double(p, "p_max", 3.141593));
        mc.v_max = static_cast<float>(param_double(p, "v_max", 30.0));
        mc.t_max = static_cast<float>(param_double(p, "t_max", 10.0));

        if (std::abs(mc.joint_direction) < 1e-9) {
            RCLCPP_ERROR(logger(), "Joint %s: joint_direction must be non-zero", joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (mc.can_bus_index < 0 || mc.can_bus_index >= kCanBusCount) {
            RCLCPP_ERROR(logger(), "Joint %s: invalid can_bus=%d (must be 0 or 1)",
                         joint.name.c_str(), mc.can_bus_index);
            return hardware_interface::CallbackReturn::ERROR;
        }

        RCLCPP_INFO(logger(),
            "Motor [%s] esc_id=%u master_id=%u can%d kp=%.1f kd=%.1f direction=%.1f offset=%.4f p_max=%.3f v_max=%.1f t_max=%.1f",
            mc.joint_name.c_str(), mc.esc_id, mc.master_id, mc.can_bus_index,
            mc.mit_kp, mc.mit_kd, mc.joint_direction, mc.joint_offset, mc.p_max, mc.v_max, mc.t_max);

        motors_.push_back(mc);
    }

    if (motors_.empty()) {
        RCLCPP_ERROR(logger(), "No motors configured — check ros2_control joint parameters");
        return hardware_interface::CallbackReturn::ERROR;
    }

    try {
        debug_node_ = std::make_shared<rclcpp::Node>("arm_full_dm_can_debug");
        debug_pub_ = debug_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/arm_full_dm_can/debug", rclcpp::QoS(20).reliable());
        RCLCPP_INFO(logger(), "Publishing hardware debug samples on /arm_full_dm_can/debug");
    } catch (const std::exception& e) {
        RCLCPP_WARN(logger(), "Hardware debug publisher disabled: %s", e.what());
        debug_node_.reset();
        debug_pub_.reset();
    }

    // ── Pinocchio model for gravity compensation ──
    try {
        if (info_.original_xml.empty()) {
            RCLCPP_ERROR(logger(), "Original XML is empty, cannot build Pinocchio model");
            return hardware_interface::CallbackReturn::ERROR;
        }
        pinocchio::urdf::buildModelFromXML(info_.original_xml, model_);
        data_ = std::make_unique<pinocchio::Data>(model_);
        q_ = Eigen::VectorXd::Zero(model_.nq);
        pinocchio_q_indices_.resize(joint_count, -1);

        for (std::size_t i = 0; i < joint_count; ++i) {
            if (model_.existJointName(info_.joints[i].name)) {
                auto jid = model_.getJointId(info_.joints[i].name);
                pinocchio_q_indices_[i] = model_.joints[jid].idx_q();
            }
        }
        RCLCPP_INFO(logger(), "Pinocchio model loaded: nq=%d nv=%d", model_.nq, model_.nv);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(logger(), "Pinocchio init failed: %s", e.what());
        return hardware_interface::CallbackReturn::ERROR;
    }

    load_initial_positions();
    hw_positions_ = initial_positions_;
    hw_position_commands_ = initial_positions_;
    raw_motor_positions_ = initial_positions_;
    motor_positions_ = initial_positions_;

    RCLCPP_INFO(logger(), "ArmFullDmCanSystem initialized: %zu motors on %s/%s",
                motors_.size(), can_ifaces_[0].c_str(), can_ifaces_[1].c_str());
    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// Lifecycle: on_configure
// ─────────────────────────────────────────────────────────────────────────────

hardware_interface::CallbackReturn ArmFullDmCanSystem::on_configure(const rclcpp_lifecycle::State &) {
    hw_positions_ = initial_positions_;
    hw_velocities_.assign(hw_velocities_.size(), 0.0);
    hw_position_commands_ = initial_positions_;
    hw_velocity_commands_.assign(hw_velocity_commands_.size(), 0.0);
    raw_motor_positions_ = initial_positions_;
    raw_motor_velocities_.assign(raw_motor_velocities_.size(), 0.0);
    motor_positions_ = initial_positions_;
    motor_velocities_.assign(motor_velocities_.size(), 0.0);
    feedback_seen_.assign(feedback_seen_.size(), false);
    j3_belt_debug_logged_ = false;
    active_ = false;
    activation_keepalive_running_ = false;
    if (activation_keepalive_thread_.joinable()) {
        activation_keepalive_thread_.join();
    }
    activation_timing_armed_ = false;
    first_write_logged_ = false;
    error_before_first_write_logged_ = false;
    for (auto& mc : motors_) {
        mc.has_feedback = false;
        mc.last_error_code = 0;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// Lifecycle: on_activate
// ─────────────────────────────────────────────────────────────────────────────

hardware_interface::CallbackReturn ArmFullDmCanSystem::on_activate(const rclcpp_lifecycle::State &) {
    // ── Open CAN interfaces ──
    bool bus_needed[kCanBusCount] = {false, false};
    for (const auto& mc : motors_) {
        bus_needed[mc.can_bus_index] = true;
    }
    for (int b = 0; b < kCanBusCount; ++b) {
        if (!bus_needed[b]) continue;
        if (!transports_[b].open(can_ifaces_[b])) {
            RCLCPP_ERROR(logger(), "Failed to open CAN interface %s", can_ifaces_[b].c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(logger(), "Opened CAN interface %s", can_ifaces_[b].c_str());
    }

    // ══════════════════════════════════════════════════════════════════════
    // Phase 1: Batch disable + clear error for ALL motors (fast burst)
    //   This ensures a clean slate regardless of previous run's state.
    // ══════════════════════════════════════════════════════════════════════
    for (auto& mc : motors_) {
        transports_[mc.can_bus_index].send_disable(mc.esc_id);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    for (auto& mc : motors_) {
        transports_[mc.can_bus_index].send_clear_error(mc.esc_id);  // 0xFB
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Drain all stale frames from both buses
    DmCanFeedback drain{};
    for (auto& mc : motors_) {
        while (transports_[mc.can_bus_index].read_feedback(
                   mc.master_id, mc.esc_id, mc.p_max, mc.v_max, mc.t_max, drain)) {}
    }

    // ══════════════════════════════════════════════════════════════════════
    // Phase 2: Batch enable ALL motors (fast burst, < 10ms total)
    //   Send enable to all motors as fast as possible, then immediately
    //   start sending keepalive MIT frames to prevent timeout.
    // ══════════════════════════════════════════════════════════════════════
    for (auto& mc : motors_) {
        if (!transports_[mc.can_bus_index].send_enable(mc.esc_id)) {
            RCLCPP_ERROR(logger(), "Failed to send enable to motor %s (esc_id=%u)",
                         mc.joint_name.c_str(), mc.esc_id);
            // Disable all and bail out
            for (auto& mc2 : motors_) {
                transports_[mc2.can_bus_index].send_disable(mc2.esc_id);
            }
            for (int b = 0; b < kCanBusCount; ++b) transports_[b].close();
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(logger(), "Sent enable to motor %s (esc_id=%u)",
                     mc.joint_name.c_str(), mc.esc_id);
    }

    // ══════════════════════════════════════════════════════════════════════
    // Phase 3: Keepalive loop — continuously send MIT zero frames to ALL
    //   motors until every motor has responded with feedback.
    //   DM motor timeout is ~200ms, so we send at ~100Hz (10ms interval).
    //   Max attempts: 100 (= 1 second), more than enough for all motors.
    // ══════════════════════════════════════════════════════════════════════
    constexpr int kMaxKeepaliveAttempts = 100;
    for (int attempt = 0; attempt < kMaxKeepaliveAttempts; ++attempt) {
        // Send MIT zero frame (free mode: kp=0, kd=0, t_ff=0) to ALL motors
        for (const auto& mc : motors_) {
            transports_[mc.can_bus_index].send_mit(
                mc.esc_id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                mc.p_max, mc.v_max, mc.t_max);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        // Read ALL feedback from each bus and dispatch by motor_id
        // (same logic as read() — avoids discarding other motors' frames)
        for (int bus = 0; bus < kCanBusCount; ++bus) {
            if (!transports_[bus].is_open()) continue;
            struct can_frame frame{};
            while (true) {
                ssize_t n = ::recv(transports_[bus].socket_fd(), &frame, sizeof(frame), MSG_DONTWAIT);
                if (n < 0) break;
                if (static_cast<size_t>(n) < sizeof(struct can_frame) || frame.can_dlc < 8) continue;

                uint8_t motor_id_nibble = frame.data[0] & 0x0F;
                for (auto& mc : motors_) {
                    if (mc.can_bus_index != bus) continue;
                    if (frame.can_id != mc.master_id) continue;
                    if (motor_id_nibble != (mc.esc_id & 0x0F)) continue;

                    uint16_t pos_int = static_cast<uint16_t>((frame.data[1] << 8) | frame.data[2]);
                    uint16_t vel_int = static_cast<uint16_t>((frame.data[3] << 4) | ((frame.data[4] >> 4) & 0x0F));

                    mc.has_feedback = true;
                    mc.last_error_code = (frame.data[0] >> 4) & 0x0F;
                    double motor_pos = DmCanTransport::uint_to_float(pos_int, -mc.p_max, mc.p_max, 16);
                    double motor_vel = DmCanTransport::uint_to_float(vel_int, -mc.v_max, mc.v_max, 12);
                    update_motor_feedback(mc, motor_pos, motor_vel, true);
                    break;
                }
            }
        }

        // Check if all motors have feedback
        bool all_ok = true;
        for (const auto& mc : motors_) {
            if (!mc.has_feedback) {
                all_ok = false;
                break;
            }
        }
        if (all_ok) {
            RCLCPP_INFO(logger(), "All motors responded after %d keepalive cycles", attempt + 1);
            break;
        }
    }

    // Log results and check for failures
    for (const auto& mc : motors_) {
        if (mc.has_feedback) {
            RCLCPP_INFO(logger(), "Motor %s enabled: pos=%.4f vel=%.4f err=%u",
                        mc.joint_name.c_str(),
                        hw_positions_[mc.joint_index],
                        hw_velocities_[mc.joint_index],
                        mc.last_error_code);
        } else {
            RCLCPP_ERROR(logger(), "Motor %s (esc_id=%u) did not respond — refusing to activate",
                         mc.joint_name.c_str(), mc.esc_id);
        }
    }

    // If any motor didn't respond, disable all and fail
    for (const auto& mc : motors_) {
        if (!mc.has_feedback) {
            for (auto& mc2 : motors_) {
                transports_[mc2.can_bus_index].send_disable(mc2.esc_id);
            }
            for (int b = 0; b < kCanBusCount; ++b) transports_[b].close();
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    // ── Set realtime thread priority ──
    try_set_realtime_priority();

    active_ = true;
    activation_completed_at_ = std::chrono::steady_clock::now();
    activation_timing_armed_ = true;
    first_write_logged_ = false;
    error_before_first_write_logged_ = false;
    activation_keepalive_running_ = true;
    if (activation_keepalive_thread_.joinable()) {
        activation_keepalive_thread_.join();
    }
    activation_keepalive_thread_ = std::thread([this]() {
        while (activation_keepalive_running_.load()) {
            for (const auto& mc : motors_) {
                if (!mc.has_feedback || !transports_[mc.can_bus_index].is_open()) {
                    continue;
                }
                std::lock_guard<std::mutex> lock(can_send_mutexes_[mc.can_bus_index]);
                (void)transports_[mc.can_bus_index].send_mit(
                    mc.esc_id, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                    mc.p_max, mc.v_max, mc.t_max);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });
    RCLCPP_INFO(logger(), "Started activation keepalive bridge until first write()");
    RCLCPP_INFO(logger(), "ArmFullDmCanSystem activated: all %zu motors online", motors_.size());
    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// Lifecycle: on_deactivate
// ─────────────────────────────────────────────────────────────────────────────

hardware_interface::CallbackReturn ArmFullDmCanSystem::on_deactivate(const rclcpp_lifecycle::State &) {
    RCLCPP_INFO(logger(), "Deactivating: disabling all motors...");
    active_ = false;
    activation_timing_armed_ = false;
    activation_keepalive_running_ = false;
    if (activation_keepalive_thread_.joinable()) {
        activation_keepalive_thread_.join();
    }

    // Step 1: Disable all motors
    for (auto& mc : motors_) {
        if (transports_[mc.can_bus_index].is_open()) {
            std::lock_guard<std::mutex> lock(can_send_mutexes_[mc.can_bus_index]);
            transports_[mc.can_bus_index].send_disable(mc.esc_id);
        }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // Step 2: Clear errors so motors don't stay in red-blink state
    for (auto& mc : motors_) {
        if (transports_[mc.can_bus_index].is_open()) {
            std::lock_guard<std::mutex> lock(can_send_mutexes_[mc.can_bus_index]);
            transports_[mc.can_bus_index].send_clear_error(mc.esc_id);
        }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // Step 3: Close CAN interfaces
    for (int b = 0; b < kCanBusCount; ++b) {
        transports_[b].close();
    }
    RCLCPP_INFO(logger(), "ArmFullDmCanSystem deactivated");
    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// State / Command interfaces
// ─────────────────────────────────────────────────────────────────────────────

std::vector<hardware_interface::StateInterface> ArmFullDmCanSystem::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> si;
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        si.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
        si.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
    }
    return si;
}

std::vector<hardware_interface::CommandInterface> ArmFullDmCanSystem::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> ci;
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        ci.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_position_commands_[i]);
        ci.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocity_commands_[i]);
    }
    return ci;
}

// ─────────────────────────────────────────────────────────────────────────────
// read() — collect feedback from all motors
// ─────────────────────────────────────────────────────────────────────────────

hardware_interface::return_type ArmFullDmCanSystem::read(const rclcpp::Time &, const rclcpp::Duration &) {
    if (!active_) {
        return hardware_interface::return_type::OK;
    }

    // ── Read ALL pending frames from each CAN bus, then dispatch by motor ID ──
    // This avoids the old read_feedback() discarding frames from other motors
    // that share the same CAN bus socket.
    for (int bus = 0; bus < kCanBusCount; ++bus) {
        if (!transports_[bus].is_open()) continue;

        // Read all available frames from this bus
        struct can_frame frame{};
        while (true) {
            ssize_t n = ::recv(transports_[bus].socket_fd(), &frame, sizeof(frame), MSG_DONTWAIT);
            if (n < 0) break;  // No more frames (EAGAIN/EWOULDBLOCK)
            if (static_cast<size_t>(n) < sizeof(struct can_frame) || frame.can_dlc < 8) continue;

            // Extract motor_id from feedback frame data[0]
            uint8_t motor_id_nibble = frame.data[0] & 0x0F;
            uint8_t err_code = (frame.data[0] >> 4) & 0x0F;

            // Find which motor this frame belongs to
            for (auto& mc : motors_) {
                if (mc.can_bus_index != bus) continue;
                if (frame.can_id != mc.master_id) continue;
                if (motor_id_nibble != (mc.esc_id & 0x0F)) continue;

                // Decode this frame for the matched motor
                uint16_t pos_int = static_cast<uint16_t>((frame.data[1] << 8) | frame.data[2]);
                uint16_t vel_int = static_cast<uint16_t>((frame.data[3] << 4) | ((frame.data[4] >> 4) & 0x0F));
                float pos = DmCanTransport::uint_to_float(pos_int, -mc.p_max, mc.p_max, 16);
                float vel = DmCanTransport::uint_to_float(vel_int, -mc.v_max, mc.v_max, 12);

                // Apply offset: ROS angle = motor angle + offset
                update_motor_feedback(mc, pos, vel, false);

                // Log error state changes
                if (mc.has_feedback && err_code != mc.last_error_code) {
                    if (err_code == 0) {
                        RCLCPP_INFO(logger(), "Motor %s error cleared", mc.joint_name.c_str());
                    } else {
                        RCLCPP_WARN(logger(), "Motor %s error code=%u", mc.joint_name.c_str(), err_code);
                    }
                }
                if (err_code == 13 && activation_timing_armed_ && !first_write_logged_ &&
                    !error_before_first_write_logged_) {
                    const auto gap_us = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - activation_completed_at_).count();
                    RCLCPP_WARN(
                        logger(),
                        "Motor %s hit error 13 before first write(); activation-to-error gap %.3f ms",
                        mc.joint_name.c_str(),
                        static_cast<double>(gap_us) / 1000.0);
                    error_before_first_write_logged_ = true;
                }
                mc.last_error_code = err_code;
                mc.has_feedback = true;
                break;  // Found the motor, no need to check others
            }
        }
    }

    return hardware_interface::return_type::OK;
}

// ─────────────────────────────────────────────────────────────────────────────
// write() — send MIT commands to all motors with gravity compensation
// ─────────────────────────────────────────────────────────────────────────────

hardware_interface::return_type ArmFullDmCanSystem::write(const rclcpp::Time &, const rclcpp::Duration &) {
    if (!active_) {
        return hardware_interface::return_type::OK;
    }

    if (activation_timing_armed_ && !first_write_logged_) {
        activation_keepalive_running_ = false;
        if (activation_keepalive_thread_.joinable()) {
            activation_keepalive_thread_.join();
        }
        const auto gap_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - activation_completed_at_).count();
        RCLCPP_INFO(logger(), "First write() after activation arrived %.3f ms later",
                    static_cast<double>(gap_us) / 1000.0);
        first_write_logged_ = true;
    }

    // ── Compute gravity compensation using Pinocchio ──
    Eigen::VectorXd gravity_torques = Eigen::VectorXd::Zero(model_.nv);
    std::vector<double> joint_torque_commands(info_.joints.size(), 0.0);
    if (data_) {
        for (std::size_t i = 0; i < info_.joints.size(); ++i) {
            if (pinocchio_q_indices_[i] >= 0) {
                q_[pinocchio_q_indices_[i]] = hw_positions_[i];
            }
        }
        pinocchio::computeGeneralizedGravity(model_, *data_, q_);
        gravity_torques = data_->g;
        for (std::size_t i = 0; i < info_.joints.size(); ++i) {
            if (pinocchio_q_indices_[i] >= 0) {
                joint_torque_commands[i] = gravity_torques[pinocchio_q_indices_[i]];
            }
        }
    }

    // ── Send MIT command per motor ──
    const bool publish_debug = should_publish_debug();
    std::vector<double> debug_values;
    if (publish_debug) {
        debug_values.reserve(motors_.size() * 17);
    }

    for (const auto& mc : motors_) {
        if (!mc.has_feedback) continue;

        auto& transport = transports_[mc.can_bus_index];

        const double pos_cmd = std::clamp(motor_position_command(mc),
                                          static_cast<double>(-mc.p_max),
                                          static_cast<double>(mc.p_max));
        const double vel_cmd = std::clamp(motor_velocity_command(mc),
                                          static_cast<double>(-mc.v_max),
                                          static_cast<double>(mc.v_max));

        const double gravity_t_ff = motor_torque_command(mc, joint_torque_commands);
        const double total_t_ff = std::clamp(mc.mit_t_ff + gravity_t_ff,
                                             static_cast<double>(-mc.t_max),
                                             static_cast<double>(mc.t_max));
        if (publish_debug) {
            append_motor_debug(
                debug_values,
                mc,
                pos_cmd,
                vel_cmd,
                joint_torque_commands[mc.joint_index],
                gravity_t_ff,
                total_t_ff);
        }

        bool sent = false;
        {
            std::lock_guard<std::mutex> lock(can_send_mutexes_[mc.can_bus_index]);
            sent = transport.send_mit(
                mc.esc_id,
                static_cast<float>(pos_cmd),
                static_cast<float>(vel_cmd),
                static_cast<float>(mc.mit_kp),
                static_cast<float>(mc.mit_kd),
                static_cast<float>(total_t_ff),
                mc.p_max, mc.v_max, mc.t_max);
        }

        if (!sent) {
            RCLCPP_ERROR(logger(), "Failed to send MIT to motor %s (esc_id=%u)",
                         mc.joint_name.c_str(), mc.esc_id);
        }
    }

    if (publish_debug) {
        publish_debug_sample(debug_values);
    }

    return hardware_interface::return_type::OK;
}

// ─────────────────────────────────────────────────────────────────────────────
// Helpers
// ─────────────────────────────────────────────────────────────────────────────

void ArmFullDmCanSystem::load_initial_positions() {
    for (std::size_t i = 0; i < info_.joints.size(); ++i) {
        for (const auto& si : info_.joints[i].state_interfaces) {
            if (si.name == hardware_interface::HW_IF_POSITION && !si.initial_value.empty()) {
                initial_positions_[i] = std::stod(si.initial_value);
            }
        }
    }
}

void ArmFullDmCanSystem::update_motor_feedback(const MotorConfig& mc, double motor_position,
                                               double motor_velocity, bool align_command) {
    const std::size_t index = mc.joint_index;
    raw_motor_positions_[index] = motor_position;
    raw_motor_velocities_[index] = motor_velocity;
    motor_positions_[index] = motor_to_ros_joint(motor_position, mc.joint_direction, mc.joint_offset);
    motor_velocities_[index] = mc.joint_direction * motor_velocity;
    feedback_seen_[index] = true;

    if (!j3_belt_coupling_enabled_ || index != joint3_index_) {
        hw_positions_[index] = motor_positions_[index];
        hw_velocities_[index] = motor_velocities_[index];
    }

    refresh_j3_belt_coupled_state(align_command);

    if (align_command) {
        hw_position_commands_[index] = hw_positions_[index];
        hw_velocity_commands_[index] = 0.0;
    }
}

void ArmFullDmCanSystem::refresh_j3_belt_coupled_state(bool align_command) {
    if (!j3_belt_coupling_enabled_ || !has_joint2_index_ || !has_joint3_index_) {
        return;
    }
    if (joint2_index_ >= feedback_seen_.size() || joint3_index_ >= feedback_seen_.size()) {
        return;
    }
    if (!feedback_seen_[joint2_index_] || !feedback_seen_[joint3_index_]) {
        return;
    }

    hw_positions_[joint3_index_] = coupled_j3_feedback(
        motor_positions_[joint3_index_], hw_positions_[joint2_index_], j3_belt_coupling_ratio_);
    hw_velocities_[joint3_index_] = coupled_j3_feedback(
        motor_velocities_[joint3_index_], hw_velocities_[joint2_index_], j3_belt_coupling_ratio_);

    if (!j3_belt_debug_logged_) {
        RCLCPP_WARN(
            logger(),
            "J3 belt feedback: raw_motor_j2=%.4f raw_motor_j3=%.4f signed_motor_j2=%.4f "
            "signed_motor_j3=%.4f computed_joint3=%.4f "
            "(joint3 = %.4f * joint2 - signed_motor_j3). If RViz folds into collision, verify "
            "Joint2/Joint3 joint_direction and joint_offset in arm_description_full_can.ros2_control.xacro.",
            raw_motor_positions_[joint2_index_],
            raw_motor_positions_[joint3_index_],
            motor_positions_[joint2_index_],
            motor_positions_[joint3_index_],
            hw_positions_[joint3_index_],
            j3_belt_coupling_ratio_);
        j3_belt_debug_logged_ = true;
    }

    if (align_command) {
        hw_position_commands_[joint3_index_] = hw_positions_[joint3_index_];
        hw_velocity_commands_[joint3_index_] = 0.0;
    }
}

double ArmFullDmCanSystem::motor_position_command(const MotorConfig& mc) const {
    if (j3_belt_coupling_enabled_ && has_joint2_index_ && has_joint3_index_ &&
        mc.joint_index == joint3_index_) {
        const double signed_motor_command = coupled_j3_motor_command(
            hw_position_commands_[joint3_index_], hw_position_commands_[joint2_index_],
            j3_belt_coupling_ratio_);
        return ros_joint_to_motor(signed_motor_command, mc.joint_direction, mc.joint_offset);
    }
    return ros_joint_to_motor(hw_position_commands_[mc.joint_index],
                              mc.joint_direction,
                              mc.joint_offset);
}

double ArmFullDmCanSystem::motor_velocity_command(const MotorConfig& mc) const {
    if (ignore_velocity_commands_) {
        return 0.0;
    }

    if (j3_belt_coupling_enabled_ && has_joint2_index_ && has_joint3_index_ &&
        mc.joint_index == joint3_index_) {
        const double signed_motor_velocity = coupled_j3_motor_command(
            hw_velocity_commands_[joint3_index_], hw_velocity_commands_[joint2_index_],
            j3_belt_coupling_ratio_);
        return signed_motor_velocity / mc.joint_direction;
    }
    return hw_velocity_commands_[mc.joint_index] / mc.joint_direction;
}

double ArmFullDmCanSystem::motor_torque_command(
    const MotorConfig& mc,
    const std::vector<double>& joint_torque_commands) const {
    auto joint_torque = [&joint_torque_commands](std::size_t index) -> double {
        if (index >= joint_torque_commands.size()) {
            return 0.0;
        }
        return joint_torque_commands[index];
    };

    if (j3_belt_coupling_enabled_ && has_joint2_index_ && has_joint3_index_) {
        const double joint2_torque = joint_torque(joint2_index_);
        const double joint3_torque = joint_torque(joint3_index_);
        if (mc.joint_index == joint2_index_) {
            return ros_joint_torque_to_motor(
                coupled_j2_motor_torque(joint2_torque, joint3_torque, j3_belt_coupling_ratio_),
                mc.joint_direction);
        }
        if (mc.joint_index == joint3_index_) {
            return ros_joint_torque_to_motor(
                coupled_j3_motor_torque(joint3_torque),
                mc.joint_direction);
        }
    }

    return ros_joint_torque_to_motor(joint_torque(mc.joint_index), mc.joint_direction);
}

void ArmFullDmCanSystem::append_motor_debug(
    std::vector<double>& values,
    const MotorConfig& mc,
    double motor_position_cmd,
    double motor_velocity_cmd,
    double joint_gravity_torque,
    double motor_gravity_torque,
    double total_t_ff) const {
    const std::size_t index = mc.joint_index;
    values.push_back(hw_positions_[index]);
    values.push_back(hw_velocities_[index]);
    values.push_back(hw_position_commands_[index]);
    values.push_back(hw_velocity_commands_[index]);
    values.push_back(raw_motor_positions_[index]);
    values.push_back(raw_motor_velocities_[index]);
    values.push_back(motor_positions_[index]);
    values.push_back(motor_velocities_[index]);
    values.push_back(motor_position_cmd);
    values.push_back(motor_velocity_cmd);
    values.push_back(joint_gravity_torque);
    values.push_back(motor_gravity_torque);
    values.push_back(total_t_ff);
    values.push_back(mc.mit_kp);
    values.push_back(mc.mit_kd);
    values.push_back(mc.has_feedback ? 1.0 : 0.0);
    values.push_back(static_cast<double>(mc.last_error_code));
}

bool ArmFullDmCanSystem::should_publish_debug() {
    if (!debug_pub_) {
        return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (last_debug_publish_at_.time_since_epoch().count() != 0) {
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_debug_publish_at_);
        if (elapsed < std::chrono::milliseconds(20)) {
            return false;
        }
    }
    last_debug_publish_at_ = now;
    return true;
}

void ArmFullDmCanSystem::publish_debug_sample(const std::vector<double>& values) {
    if (!debug_pub_ || values.empty()) {
        return;
    }
    std_msgs::msg::Float64MultiArray msg;
    msg.data = values;
    debug_pub_->publish(msg);
}

bool ArmFullDmCanSystem::try_set_realtime_priority() {
    struct sched_param param{};
    param.sched_priority = 80;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0) {
        RCLCPP_WARN(logger(),
            "Could not set SCHED_FIFO priority 80 (run with rtprio in limits.conf)");
        return false;
    }
    RCLCPP_INFO(logger(), "Control thread set to SCHED_FIFO priority 80");
    return true;
}

}  // namespace arm_hardware_interface

PLUGINLIB_EXPORT_CLASS(arm_hardware_interface::ArmFullDmCanSystem, hardware_interface::SystemInterface)
