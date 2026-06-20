#!/usr/bin/env python3

import csv
import importlib.util
import json
from pathlib import Path


def load_summarize_module():
    script = Path(__file__).resolve().parents[1] / "scripts" / "vr_motion_summarize.py"
    spec = importlib.util.spec_from_file_location("vr_motion_summarize", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def write_csv(path, rows):
    fieldnames = sorted({key for row in rows for key in row})
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def test_build_agent_packet_compacts_samples_and_keeps_diagnostic_questions(tmp_path):
    summarize = load_summarize_module()
    rows = []
    for index in range(10):
        rows.append({
            "time_s": index * 0.02,
            "vr_roll": 0.3 if index == 3 else 0.0,
            "twist_angular_x": 0.01,
            "ee_roll": 0.0,
            "traj_Joint5_velocity": 0.2 if index == 7 else 0.0,
            "traj_Joint6_velocity": -0.1 if index == 8 else 0.0,
            "control_rotation_error_norm": 0.4 if index == 5 else 0.1,
            "control_angular_cmd_norm": 0.3 if index == 5 else 0.05,
            "raw_q_dot_Joint7_velocity": 1.2 if index == 5 else 0.0,
            "unitless_joint_cmd_Joint7_velocity": 0.8 if index == 5 else 0.0,
            "servo_status_name": "NO_WARNING",
        })
    write_csv(tmp_path / "samples.csv", rows)
    write_csv(tmp_path / "events.csv", [{"time_s": 0.06, "kind": "angular_twist_near_zero", "detail": "norm=0.01"}])
    (tmp_path / "summary.json").write_text(json.dumps({
        "sample_count": 10,
        "duration_s": 0.18,
        "vr_rpy_peak_rad": {"roll": 0.3, "pitch": 0.0, "yaw": 0.0},
        "twist_angular_peak_unitless": {"x": 0.01, "y": 0.0, "z": 0.0},
        "ee_rpy_peak_rad": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0},
        "wrist_joint_velocity_share": 0.8,
        "servo_warning_counts": {},
        "diagnostic_hints": ["VR handle rotation is visible, but angular twist is weak."],
    }), encoding="utf-8")

    packet = summarize.build_agent_packet(tmp_path, max_rows=4)

    assert packet["source"]["sample_count"] == 10
    assert len(packet["compact_samples"]) <= 4
    assert "vr_rotation_to_twist_loss" in packet["questions_to_judge"]
    assert packet["available_signals"]["raw_samples"] == "samples.csv"
    assert packet["available_signals"]["groups"]["control_debug"]
    assert packet["key_metrics"]["control_debug_peak"]["rotation_error_norm"] == 0.4
    assert packet["key_metrics"]["raw_q_dot_peak"]["Joint7"] == 1.2
    assert packet["key_metrics"]["unitless_joint_cmd_peak"]["Joint7"] == 0.8
    assert packet["key_metrics"]["data_presence"]["has_control_debug"] is True
    assert packet["recommended_reading_order"][0] == "agent_packet.md"


def test_write_agent_packet_outputs_json_and_markdown(tmp_path):
    summarize = load_summarize_module()
    write_csv(tmp_path / "samples.csv", [{"time_s": 0.0, "vr_roll": 0.0}])
    write_csv(tmp_path / "events.csv", [])
    (tmp_path / "summary.json").write_text("{}", encoding="utf-8")

    packet = summarize.build_agent_packet(tmp_path, max_rows=2)
    json_path, md_path = summarize.write_agent_packet(tmp_path, packet)

    assert json_path.exists()
    assert md_path.exists()
    assert "VR Motion Agent Packet" in md_path.read_text(encoding="utf-8")
