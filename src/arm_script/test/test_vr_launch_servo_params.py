#!/usr/bin/env python3
"""Regression checks for MoveIt Servo launch parameter mirroring."""

import importlib.util
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]


def load_launch_module(name: str, relative_path: str):
    path = ROOT / relative_path
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_sim_vr_launch_mirrors_nested_servo_scale_params():
    module = load_launch_module("sim_vr_servo_launch", "src/arm_script/launch/sim_vr_servo.launch.py")
    params = {
        "scale": {"linear": 0.7, "rotational": 8.0, "joint": 1.5},
        "butterworth_filter_coeff": 1.01,
    }

    module._mirror_moveit_servo_namespace(params)

    assert params["moveit_servo.scale.linear"] == 0.7
    assert params["moveit_servo.scale.rotational"] == 8.0
    assert params["moveit_servo.scale.joint"] == 1.5
    assert params["moveit_servo.butterworth_filter_coeff"] == 1.01


def test_real_vr_launch_mirrors_nested_servo_scale_params():
    module = load_launch_module("vr_servo_launch", "src/arm_script/launch/vr_servo.launch.py")
    params = {
        "scale": {"linear": 0.7, "rotational": 8.0, "joint": 1.5},
        "butterworth_filter_coeff": 1.01,
    }

    module._mirror_moveit_servo_namespace(params)

    assert params["moveit_servo.scale.linear"] == 0.7
    assert params["moveit_servo.scale.rotational"] == 8.0
    assert params["moveit_servo.scale.joint"] == 1.5
    assert params["moveit_servo.butterworth_filter_coeff"] == 1.01


def test_full_can_vr_launch_mirrors_nested_servo_scale_params():
    module = load_launch_module("full_can_vr_servo_launch", "src/arm_script/launch/full_can_vr_servo.launch.py")
    params = {
        "scale": {"linear": 0.7, "rotational": 8.0, "joint": 1.5},
        "butterworth_filter_coeff": 1.01,
    }

    module._mirror_moveit_servo_namespace(params)

    assert params["moveit_servo.scale.linear"] == 0.7
    assert params["moveit_servo.scale.rotational"] == 8.0
    assert params["moveit_servo.scale.joint"] == 1.5
    assert params["moveit_servo.butterworth_filter_coeff"] == 1.01
