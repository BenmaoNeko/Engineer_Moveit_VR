#include "arm_hardware_interface/arm_system_hardware.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include <thread>
#include <chrono>
#include <omp.h>

namespace arm_hardware_interface
{

hardware_interface::CallbackReturn ArmSystemHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 0. OpenMP Thread Limit
  omp_set_num_threads(1);
  RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "OpenMP threads set to 1");

  // 1. 根据 URDF 中的关节数量调整存储空间
  hw_positions_.assign(info_.joints.size(), 0.0);
  hw_velocities_.assign(info_.joints.size(), 0.0);
  hw_efforts_.assign(info_.joints.size(), 0.0);
  hw_position_commands_.assign(info_.joints.size(), 0.0);
  hw_velocity_commands_.assign(info_.joints.size(), 0.0);
  hw_effort_commands_.assign(info_.joints.size(), 0.0);
  
  // Thread-safe buffers
  hw_positions_read_.assign(info_.joints.size(), 0.0);
  hw_velocities_read_.assign(info_.joints.size(), 0.0);
  hw_efforts_read_.assign(info_.joints.size(), 0.0);

  // 1.2 Load Parameters
  try {
      if (info_.hardware_parameters.count("baud_rate")) {
          baud_rate_ = std::stoi(info_.hardware_parameters.at("baud_rate"));
      }
      if (info_.hardware_parameters.count("func_code_send")) {
          func_code_send_ = (uint8_t)std::stoi(info_.hardware_parameters.at("func_code_send"));
      }
      if (info_.hardware_parameters.count("func_code_receive")) {
          func_code_receive_ = (uint8_t)std::stoi(info_.hardware_parameters.at("func_code_receive"));
      }
      RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), 
          "Parameters loaded: baud_rate=%d, send_code=%d, recv_code=%d", 
          baud_rate_, func_code_send_, func_code_receive_);
  } catch (const std::exception& e) {
      RCLCPP_WARN(rclcpp::get_logger("ArmSystemHardwareInterface"), "Failed to parse parameters, using defaults: %s", e.what());
  }

  // 1.5. Pinocchio Initialization
  try {
      if (info_.original_xml.empty()) {
          RCLCPP_ERROR(rclcpp::get_logger("ArmSystemHardwareInterface"), "Original XML is empty!");
          return hardware_interface::CallbackReturn::ERROR;
      }
      
      pinocchio::urdf::buildModelFromXML(info_.original_xml, model_);
      data_ = std::make_unique<pinocchio::Data>(model_);
      q_ = Eigen::VectorXd::Zero(model_.nq);
      pinocchio_q_indices_.resize(info_.joints.size());
      
      for (size_t i = 0; i < info_.joints.size(); i++) {
          if (model_.existJointName(info_.joints[i].name)) {
              auto joint_id = model_.getJointId(info_.joints[i].name);
              pinocchio_q_indices_[i] = model_.joints[joint_id].idx_q();
          } else {
              RCLCPP_ERROR(rclcpp::get_logger("ArmSystemHardwareInterface"), "Joint %s not found in Pinocchio model!", info_.joints[i].name.c_str());
              return hardware_interface::CallbackReturn::ERROR;
          }
      }
      
      RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Pinocchio model loaded successfully. nq=%d, nv=%d", model_.nq, model_.nv);
      
  } catch (const std::exception& e) {
      RCLCPP_ERROR(rclcpp::get_logger("ArmSystemHardwareInterface"), "Pinocchio Init Error: %s", e.what());
      return hardware_interface::CallbackReturn::ERROR;
  }

  // 2. 串口初始化逻辑 (保留你原来的逻辑)
  try {
      std::string port = info_.hardware_parameters.at("serial_port"); 
      RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Initializing serial on port: %s", port.c_str());
      
      uart_device_ = std::make_unique<HAL::UART::LinuxUartDevice>(port);
      uart_device_->init(baud_rate_);
      
      tx_manager_ = std::make_unique<HAL::UART::Protocol::ProtocolTxManager>(*uart_device_);
      rx_manager_ = std::make_unique<HAL::UART::Protocol::ProtocolRxManager>(*uart_device_);
      
      uart_device_->register_rx_callback([this](const HAL::UART::Data& data) {
          if (rx_manager_) rx_manager_->on_receive_complete(data.size);
      });
      
      rx_manager_->set_packet_callback([this](const HAL::UART::Protocol::Packet& packet) {
          this->on_packet_received(packet);
      });
      
  } catch (const std::exception& e) {
      RCLCPP_ERROR(rclcpp::get_logger("ArmSystemHardwareInterface"), "Serial Init Error: %s", e.what());
      return hardware_interface::CallbackReturn::ERROR;
  }

  // 3. Initialize Gravity Toggle Node
  try {
      if (info_.hardware_parameters.count("gravity_comp_extra_mass")) {
          extra_mass_amount_ = std::stod(info_.hardware_parameters.at("gravity_comp_extra_mass"));
      }

      node_ = std::make_shared<rclcpp::Node>("arm_hardware_gravity_node");
      gravity_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
          "/toggle_gravity_comp", 10,
          std::bind(&ArmSystemHardwareInterface::gravityCallback, this, std::placeholders::_1));

      // Find Link7 Joint ID and store original mass
      std::string target_joint = "";
      if (model_.existJointName("joint7")) target_joint = "joint7";
      else if (model_.existJointName("Joint7")) target_joint = "Joint7";
      else if (model_.existJointName("Link7")) target_joint = "Link7"; // Just in case
      
      if (!target_joint.empty()) {
          auto jid = model_.getJointId(target_joint);
          original_link7_mass_ = model_.inertias[jid].mass();
          RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), 
              "Found %s for gravity toggle, original mass: %.3f kg", target_joint.c_str(), original_link7_mass_);
      } else {
          // Fallback: Use the last joint
          if (model_.njoints > 1) {
             auto jid = model_.njoints - 1;
             original_link7_mass_ = model_.inertias[jid].mass();
             RCLCPP_WARN(rclcpp::get_logger("ArmSystemHardwareInterface"), 
                "Could not find joint7/Joint7. Using last joint (ID %d) with mass %.3f kg", (int)jid, original_link7_mass_);
          }
      }
  } catch (const std::exception& e) {
      RCLCPP_ERROR(rclcpp::get_logger("ArmSystemHardwareInterface"), "Gravity Node Init Error: %s", e.what());
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArmSystemHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    // 导出位置状态
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
    // 导出速度状态 (即使是 0，也必须提供，否则报错)
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
    // 导出扭矩状态
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_efforts_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> ArmSystemHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    // 1. 位置指令接口 (主要控制量)
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_position_commands_[i]));
    // 2. 速度指令接口
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocity_commands_[i]));
    // 3. 扭矩指令接口
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_effort_commands_[i]));
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn ArmSystemHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Configuring ...please wait...");

  // Reset values
  {
      std::lock_guard<std::mutex> lock(state_mutex_);
      for (uint i = 0; i < hw_positions_.size(); i++)
      {
        hw_positions_[i] = 0;
        hw_velocities_[i] = 0;
        hw_efforts_[i] = 0;
        hw_position_commands_[i] = 0;
        hw_velocity_commands_[i] = 0;
        hw_effort_commands_[i] = 0;
        
        if (i < hw_positions_read_.size()) hw_positions_read_[i] = 0;
        if (i < hw_velocities_read_.size()) hw_velocities_read_[i] = 0;
        if (i < hw_efforts_read_.size()) hw_efforts_read_[i] = 0;
      }
  }

  RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Successfully configured!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmSystemHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Activating ...please wait...");
  
  if (rx_manager_) {
      rx_manager_->start_listening();
  }
  if (uart_device_) {
      uart_device_->start();
  }

  // Start gravity node spinner
  if (node_ && !node_thread_.joinable()) {
      node_thread_ = std::thread([this]() {
          if (node_) rclcpp::spin(node_);
      });
      RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Gravity toggle node started.");
  }

  // Initialize frequency monitoring
  packet_count_ = 0;

  // Wait for initial feedback to sync state
  RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Waiting for initial feedback...");
  auto start_time = std::chrono::steady_clock::now();
  bool received_data = false;
  while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(2)) {
      if (packet_count_ > 0) {
          received_data = true;
          break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  if (received_data) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      // Sync read values to current state and commands
      hw_positions_ = hw_positions_read_;
      hw_velocities_ = hw_velocities_read_;
      hw_efforts_ = hw_efforts_read_;
      
      // Important: Set commands to current position to avoid jerk
      hw_position_commands_ = hw_positions_;
      
      RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Initial state synced from hardware.");
  } else {
      RCLCPP_WARN(rclcpp::get_logger("ArmSystemHardwareInterface"), "No feedback received during activation. Starting with default (0) state.");
  }

  last_print_time_ = std::chrono::steady_clock::now();

  RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Successfully activated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmSystemHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Deactivating ...please wait...");
  
  if (uart_device_) {
      uart_device_->stop();
  }
  
  RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Successfully deactivated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type ArmSystemHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Thread-safe copy
  {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (hw_positions_.size() == hw_positions_read_.size()) {
          hw_positions_ = hw_positions_read_;
          hw_velocities_ = hw_velocities_read_;
          hw_efforts_ = hw_efforts_read_;
      }
  }

  auto now = std::chrono::steady_clock::now();
  auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_print_time_).count();
  
  if (elapsed_ms >= 1000)
  {
      int count = packet_count_.exchange(0);
      double freq = (double)count / (elapsed_ms / 1000.0);
      RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), "Feedback Frequency: %.2f Hz", freq);
      last_print_time_ = now;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArmSystemHardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!tx_manager_) {
      return hardware_interface::return_type::ERROR;
  }

  // 0. Compute Gravity Compensation
  if (data_) {
      // Dynamic Mass Adjustment
      if (original_link7_mass_ >= 0) {
          static pinocchio::JointIndex link7_jid = 0;
          static bool link7_jid_found = false;
          
          if (!link7_jid_found) {
              if (model_.existJointName("joint7")) link7_jid = model_.getJointId("joint7");
              else if (model_.existJointName("Joint7")) link7_jid = model_.getJointId("Joint7");
              else if (model_.existJointName("Link7")) link7_jid = model_.getJointId("Link7");
              else link7_jid = model_.njoints - 1; // Fallback
              link7_jid_found = true;
          }

          if (link7_jid > 0 && link7_jid < model_.inertias.size()) {
              double current_mass = model_.inertias[link7_jid].mass();
              double target_mass = extra_mass_enabled_ ? (original_link7_mass_ + extra_mass_amount_) : original_link7_mass_;
              
              if (std::abs(current_mass - target_mass) > 1e-4) {
                   model_.inertias[link7_jid].mass() = target_mass;
                   RCLCPP_INFO(rclcpp::get_logger("ArmSystemHardwareInterface"), 
                      "Updated Link7 Mass to %.3f kg (Original: %.3f, Extra: %.3f, State: %s)", 
                      target_mass, original_link7_mass_, extra_mass_amount_, extra_mass_enabled_ ? "ON" : "OFF");
              }
          }
      }

      {
          std::lock_guard<std::mutex> lock(state_mutex_);
          for (size_t i = 0; i < info_.joints.size(); i++) {
              if (i < pinocchio_q_indices_.size()) {
                  q_[pinocchio_q_indices_[i]] = hw_positions_[i];
              }
          }
      }
      pinocchio::computeGeneralizedGravity(model_, *data_, q_);
  }

  // Convert commands (radians) to raw values (int16)
  size_t motor_count = info_.joints.size();
  std::vector<int8_t> tx_payload(motor_count * 6);
  
  for (size_t i = 0; i < motor_count; i++)
  {
      // 1. Position
      double angle_deg = hw_position_commands_[i] * RAD_TO_DEG;
      if (angle_deg > MOTOR_MAX_ANGLE) angle_deg = MOTOR_MAX_ANGLE;
      if (angle_deg < -MOTOR_MAX_ANGLE) angle_deg = -MOTOR_MAX_ANGLE;
      int16_t raw_pos = static_cast<int16_t>(angle_deg * ANGLE_TO_RAW_SCALE);

      // 2. Velocity
      double velocity_deg = hw_velocity_commands_[i] * RAD_TO_DEG;
      if (velocity_deg > MOTOR_MAX_VELOCITY) velocity_deg = MOTOR_MAX_VELOCITY;
      if (velocity_deg < -MOTOR_MAX_VELOCITY) velocity_deg = -MOTOR_MAX_VELOCITY;
      int16_t raw_vel = static_cast<int16_t>(velocity_deg * VELOCITY_TO_RAW_SCALE);

      // 3. Torque
      double gravity_torque = 0.0;
      if (data_ && i < pinocchio_q_indices_.size()) {
          gravity_torque = data_->g[pinocchio_q_indices_[i]];
      }
      
      double torque = hw_effort_commands_[i] + gravity_torque;
      
      if (torque > MOTOR_MAX_TORQUE) torque = MOTOR_MAX_TORQUE;
      if (torque < -MOTOR_MAX_TORQUE) torque = -MOTOR_MAX_TORQUE;
      int16_t raw_tor = static_cast<int16_t>(torque * TORQUE_TO_RAW_SCALE);
      
      int idx = i * 6;
      tx_payload[idx + 0] = (raw_pos & 0xFF);
      tx_payload[idx + 1] = (raw_pos >> 8);
      tx_payload[idx + 2] = (raw_vel & 0xFF);
      tx_payload[idx + 3] = (raw_vel >> 8);
      tx_payload[idx + 4] = (raw_tor & 0xFF);
      tx_payload[idx + 5] = (raw_tor >> 8);
  }

  // Send packet
  if (tx_manager_->send_packet(func_code_send_, (uint8_t*)tx_payload.data(), tx_payload.size())) {
      tx_manager_->process();
      // Since Linux UART is synchronous, we must manually complete the transaction
      // otherwise is_transmitting_ flag remains true forever
      tx_manager_->on_tx_complete();
  } else {
      // Buffer full or error
      // RCLCPP_WARN(rclcpp::get_logger("ArmSystemHardwareInterface"), "Failed to send command packet");
  }

  return hardware_interface::return_type::OK;
}

void ArmSystemHardwareInterface::on_packet_received(const HAL::UART::Protocol::Packet& packet)
{
    if (packet.function_code == func_code_receive_) {
        parse_feedback_packet(packet);
    }
}

void ArmSystemHardwareInterface::parse_feedback_packet(const HAL::UART::Protocol::Packet& packet)
{
    size_t motor_count = info_.joints.size();
    if (packet.length != motor_count * 6 && packet.length != motor_count * 2) {
        return;
    }

    packet_count_++;

    std::lock_guard<std::mutex> lock(state_mutex_);
    
    // Check if legacy packet (Position only)
    if (packet.length == motor_count * 2) {
        for (size_t i = 0; i < motor_count; i++) {
            if (i >= hw_positions_read_.size()) break;

            uint16_t raw_u16 = packet.data[i * 2] | (packet.data[i * 2 + 1] << 8);
            int16_t raw_value = static_cast<int16_t>(raw_u16);

            float angle_deg = static_cast<float>(raw_value) * RAW_TO_ANGLE_SCALE;
            hw_positions_read_[i] = angle_deg * DEG_TO_RAD;
        }
        return;
    }

    // Full packet (Pos + Vel + Torque)
    for (size_t i = 0; i < motor_count; i++) {
        if (i >= hw_positions_read_.size()) break;

        int idx = i * 6;

        // 1. Position
        uint16_t raw_pos_u16 = packet.data[idx] | (packet.data[idx + 1] << 8);
        int16_t raw_pos = static_cast<int16_t>(raw_pos_u16);
        float angle_deg = static_cast<float>(raw_pos) * RAW_TO_ANGLE_SCALE;
        hw_positions_read_[i] = angle_deg * DEG_TO_RAD;

        // 2. Velocity
        uint16_t raw_vel_u16 = packet.data[idx + 2] | (packet.data[idx + 3] << 8);
        int16_t raw_vel = static_cast<int16_t>(raw_vel_u16);
        hw_velocities_read_[i] = (static_cast<float>(raw_vel) * RAW_TO_VELOCITY_SCALE) * DEG_TO_RAD;

        // 3. Torque
        uint16_t raw_tor_u16 = packet.data[idx + 4] | (packet.data[idx + 5] << 8);
        int16_t raw_tor = static_cast<int16_t>(raw_tor_u16);
        hw_efforts_read_[i] = static_cast<float>(raw_tor) * RAW_TO_TORQUE_SCALE;
    }
}

}  // namespace arm_hardware_interface

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  arm_hardware_interface::ArmSystemHardwareInterface, hardware_interface::SystemInterface)
