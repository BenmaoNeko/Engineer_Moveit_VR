#include "arm_hardware_interface/joint_coupling.hpp"

#include <gtest/gtest.h>

namespace arm_hardware_interface {
namespace {

TEST(JointCouplingTest, ConvertsJ3BeltFeedbackFromMotorToRosJoint) {
    const double raw_j3 = 0.30;
    const double joint2 = 0.50;

    EXPECT_NEAR(coupled_j3_feedback(raw_j3, joint2), 0.986 * joint2 - raw_j3, 1e-12);
}

TEST(JointCouplingTest, AppliesMotorDirectionAndOffset) {
    EXPECT_NEAR(motor_to_ros_joint(0.30, 1.0, 0.10), 0.40, 1e-12);
    EXPECT_NEAR(motor_to_ros_joint(0.30, -1.0, 0.10), -0.20, 1e-12);
}

TEST(JointCouplingTest, InvertsMotorDirectionAndOffset) {
    const double raw_motor = -0.35;
    const double ros_joint = motor_to_ros_joint(raw_motor, -1.0, 0.20);

    EXPECT_NEAR(ros_joint_to_motor(ros_joint, -1.0, 0.20), raw_motor, 1e-12);
}

TEST(JointCouplingTest, InvertsJ3BeltFeedbackForMotorCommand) {
    const double desired_joint3 = 0.20;
    const double desired_joint2 = 0.70;
    const double motor_command = coupled_j3_motor_command(desired_joint3, desired_joint2);

    EXPECT_NEAR(coupled_j3_feedback(motor_command, desired_joint2), desired_joint3, 1e-12);
    EXPECT_NEAR(motor_command, 0.986 * desired_joint2 - desired_joint3, 1e-12);
}

TEST(JointCouplingTest, ConvertsNonCoupledJointTorqueToMotorTorque) {
    EXPECT_NEAR(ros_joint_torque_to_motor(2.0, 1.0), 2.0, 1e-12);
    EXPECT_NEAR(ros_joint_torque_to_motor(2.0, -1.0), -2.0, 1e-12);
}

TEST(JointCouplingTest, ConvertsJ2J3JointTorquesToSignedMotorTorques) {
    const double joint2_torque = 4.0;
    const double joint3_torque = 1.5;

    EXPECT_NEAR(coupled_j2_motor_torque(joint2_torque, joint3_torque),
                joint2_torque + 0.986 * joint3_torque,
                1e-12);
    EXPECT_NEAR(coupled_j3_motor_torque(joint3_torque), -joint3_torque, 1e-12);
}

}  // namespace
}  // namespace arm_hardware_interface
