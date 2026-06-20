#pragma once

namespace arm_hardware_interface {

constexpr double kDefaultJ3BeltCouplingRatio = 0.986;

inline double motor_to_ros_joint(double motor_position, double joint_direction, double joint_offset) {
    return joint_direction * motor_position + joint_offset;
}

inline double ros_joint_to_motor(double joint_position, double joint_direction, double joint_offset) {
    return (joint_position - joint_offset) / joint_direction;
}

inline double ros_joint_torque_to_motor(double joint_torque, double joint_direction) {
    return joint_direction * joint_torque;
}

inline double coupled_j3_feedback(double raw_j3_motor_position, double joint2_position,
                                  double coupling_ratio = kDefaultJ3BeltCouplingRatio) {
    return coupling_ratio * joint2_position - raw_j3_motor_position;
}

inline double coupled_j3_motor_command(double joint3_position_command, double joint2_position_command,
                                       double coupling_ratio = kDefaultJ3BeltCouplingRatio) {
    return coupling_ratio * joint2_position_command - joint3_position_command;
}

inline double coupled_j2_motor_torque(double joint2_torque, double joint3_torque,
                                      double coupling_ratio = kDefaultJ3BeltCouplingRatio) {
    return joint2_torque + coupling_ratio * joint3_torque;
}

inline double coupled_j3_motor_torque(double joint3_torque) {
    return -joint3_torque;
}

}  // namespace arm_hardware_interface
