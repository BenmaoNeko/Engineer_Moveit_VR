#!/usr/bin/env python3

import importlib.util
import math
from pathlib import Path


def load_logger_module():
    script = Path(__file__).resolve().parents[1] / "scripts" / "vr_motion_logger.py"
    spec = importlib.util.spec_from_file_location("vr_motion_logger", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_quaternion_to_rpy_roll_90_deg():
    logger = load_logger_module()
    half = math.sqrt(0.5)

    roll, pitch, yaw = logger.quaternion_to_rpy(half, 0.0, 0.0, half)

    assert math.isclose(roll, math.pi / 2.0, abs_tol=1e-6)
    assert math.isclose(pitch, 0.0, abs_tol=1e-6)
    assert math.isclose(yaw, 0.0, abs_tol=1e-6)


def test_unwrap_angle_series_crosses_pi_boundary_smoothly():
    logger = load_logger_module()
    values = [math.radians(170.0), math.radians(179.0), math.radians(-179.0), math.radians(-170.0)]

    unwrapped = logger.unwrap_angle_series(values)

    assert [round(math.degrees(value), 1) for value in unwrapped] == [170.0, 179.0, 181.0, 190.0]


def test_lag_estimate_prefers_expected_positive_delay():
    logger = load_logger_module()
    dt = 0.02
    command = [0.0, 0.0, 1.0, 1.0, 0.0, 0.0]
    response = [0.0, 0.0, 0.0, 1.0, 1.0, 0.0]

    lag_s = logger.estimate_lag_seconds(command, response, dt, max_lag_s=0.2)

    assert math.isclose(lag_s, 0.02, abs_tol=1e-9)


def test_sample_fieldnames_include_hardware_debug_boundary_signals():
    logger = load_logger_module()
    fields = logger.sample_fieldnames()

    assert "hw_debug_Joint3_position_command" in fields
    assert "hw_debug_Joint3_motor_position_command" in fields
    assert "hw_debug_Joint3_motor_gravity_torque" in fields
    assert "hw_debug_Joint3_total_t_ff" in fields


def test_hardware_debug_subscription_uses_reliable_qos():
    script = Path(__file__).resolve().parents[1] / "scripts" / "vr_motion_logger.py"
    source = script.read_text(encoding="utf-8")

    assert "ReliabilityPolicy.RELIABLE" in source
