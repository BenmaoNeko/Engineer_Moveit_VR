#!/usr/bin/env python3
"""Regression checks for VR redundant-IK speed scaling."""

from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[3]


def test_redundant_ik_joint_scale_is_not_servo_bottleneck():
    servo_config = yaml.safe_load(
        (ROOT / "src/arm_moveit_config/config/servo_config.yaml").read_text()
    )
    speed_config = yaml.safe_load(
        (ROOT / "src/arm_script/config/vr_speed_params.yaml").read_text()
    )

    servo_joint_scale = float(
        servo_config["moveit_servo"]["ros__parameters"]["scale"]["joint"]
    )
    redundancy = speed_config["vr_servo_node"]["ros__parameters"]["vr_redundancy"]
    redundant_joint_scale = float(redundancy["servo_joint_scale"])
    max_joint_velocity = float(redundancy["max_joint_velocity"])

    assert redundant_joint_scale == servo_joint_scale
    assert servo_joint_scale >= max_joint_velocity


def test_vr_servo_output_is_configured_for_low_latency():
    servo_config = yaml.safe_load(
        (ROOT / "src/arm_moveit_config/config/servo_config.yaml").read_text()
    )
    params = servo_config["moveit_servo"]["ros__parameters"]

    assert params["low_latency_mode"] is True
    assert float(params["butterworth_filter_coeff"]) <= 1.1


def test_full_can_vr_disables_servo_velocity_output_without_rewriting_controller_interfaces():
    launch_text = (ROOT / "src/arm_script/launch/full_can_vr_servo.launch.py").read_text()

    assert 'servo_params["publish_joint_velocities"] = False' in launch_text
    assert 'servo_params["moveit_servo.publish_joint_velocities"] = False' in launch_text
    assert 'command_interfaces"] = ["position"]' not in launch_text
