#!/usr/bin/env python3

import importlib.util
import json
from pathlib import Path


def load_capture_module():
    script = Path(__file__).resolve().parents[1] / "scripts" / "vr_operability_capture.py"
    spec = importlib.util.spec_from_file_location("vr_operability_capture", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_row(time_s, joint1_pos, joint2_pos):
    row = {
        "time_s": time_s,
        "vr_x": 0.10 * time_s,
        "vr_y": 0.0,
        "vr_z": 0.0,
        "vr_roll": 0.20 * time_s,
        "vr_pitch": 0.0,
        "vr_yaw": 0.0,
        "trigger_value": 1.0,
        "twist_linear_x": 0.03,
        "twist_angular_x": 0.04,
        "control_position_error_norm": 0.02,
        "control_rotation_error_norm": 0.30,
        "control_linear_cmd_norm": 0.10,
        "control_angular_cmd_norm": 0.25,
        "raw_q_dot_Joint1_velocity": 0.50,
        "unitless_joint_cmd_Joint1_velocity": 0.25,
        "ee_x": 0.05 * time_s,
        "ee_y": 0.0,
        "ee_z": 0.0,
        "ee_roll": 0.10 * time_s,
        "ee_pitch": 0.0,
        "ee_yaw": 0.0,
        "servo_status_name": "NO_WARNING",
    }
    for joint in [f"Joint{i}" for i in range(1, 8)]:
        row[f"traj_{joint}_velocity"] = 0.0
        row[f"state_{joint}_position"] = 0.0
        row[f"state_{joint}_velocity"] = 0.0
    row["traj_Joint1_velocity"] = 0.20
    row["state_Joint1_position"] = joint1_pos
    row["state_Joint1_velocity"] = 0.0
    row["traj_Joint2_velocity"] = 0.20
    row["state_Joint2_position"] = joint2_pos
    row["state_Joint2_velocity"] = 0.20
    row["traj_Joint5_velocity"] = -0.35
    row["state_Joint5_position"] = -0.01 * time_s
    return row


def test_compute_operability_metrics_ranks_commanded_joint_that_does_not_move():
    capture = load_capture_module()
    samples = [
        make_row(0.00, 0.0, 0.000),
        make_row(0.02, 0.0, 0.004),
        make_row(0.04, 0.0, 0.008),
        make_row(0.06, 0.0, 0.012),
    ]
    summary = {
        "duration_s": 0.06,
        "estimated_lag_s": {"roll": 0.02},
        "servo_warning_counts": {"JOINT_BOUND": 2},
    }

    metrics = capture.compute_operability_metrics(samples, [{"kind": "servo_status_changed"}], summary, {})

    assert metrics["data_presence"]["has_vr_pose"] is True
    assert metrics["data_presence"]["has_trajectory"] is True
    assert metrics["data_presence"]["has_joint_state"] is True
    assert metrics["data_presence"]["has_ee_tf"] is True
    assert metrics["data_presence"]["has_control_debug"] is True
    assert metrics["per_joint"]["Joint1"]["commanded_samples"] == 4
    assert metrics["per_joint"]["Joint1"]["stall_ratio"] == 1.0
    assert metrics["per_joint"]["Joint2"]["stall_ratio"] == 0.0
    assert metrics["per_joint"]["Joint5"]["trajectory_velocity_peak"] == 0.35
    assert metrics["suspicious_joints"][0]["joint"] == "Joint1"
    assert metrics["servo_warning_counts"] == {"JOINT_BOUND": 2}


def test_render_operability_report_mentions_agent_packet_and_ranked_joint():
    capture = load_capture_module()
    metrics = {
        "run": {"label": "real_pico_test", "duration_s": 60.0},
        "motion_log_dir": "logs/vr_operability/run/vr_motion/20260519_120000",
        "agent_packet": "logs/vr_operability/run/vr_motion/20260519_120000/agent_packet.md",
        "data_presence": {"has_vr_pose": True},
        "mapping": {"tcp_position_per_vr_position": 0.5, "tcp_rotation_per_vr_rotation": 0.4},
        "estimated_lag_s": {"roll": 0.02},
        "servo_warning_counts": {},
        "suspicious_joints": [{"joint": "Joint1", "stall_ratio": 1.0, "score": 4.0}],
        "per_joint": {"Joint1": {"travel_rad": 0.0, "trajectory_velocity_peak": 0.2, "stall_ratio": 1.0}},
        "events": [],
    }

    report = capture.render_operability_report(metrics)

    assert "real_pico_test" in report
    assert "agent_packet.md" in report
    assert "Joint1" in report
    assert "stall_ratio" in report
