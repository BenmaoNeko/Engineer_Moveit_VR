#!/usr/bin/env python3
"""Condense vr_motion_logger output into a small packet for agent diagnosis."""

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple


QUESTIONS_TO_JUDGE = [
    "vr_rotation_to_twist_loss",
    "servo_ik_or_singularity_loss",
    "wrist_joint_instability_j5_j6_j7",
    "tf_or_logger_missing_data",
    "hardware_issue_only_after_sim_ok",
]

JOINT_NAMES = [f"Joint{i}" for i in range(1, 8)]
CONTROL_DEBUG_BASE_FIELDS = [
    "control_position_error_norm",
    "control_rotation_error_norm",
    "control_linear_cmd_norm",
    "control_angular_cmd_norm",
]
CONTROL_DEBUG_FIELDS = (
    CONTROL_DEBUG_BASE_FIELDS
    + [f"raw_q_dot_{joint}_velocity" for joint in JOINT_NAMES]
    + [f"unitless_joint_cmd_{joint}_velocity" for joint in JOINT_NAMES]
)
HARDWARE_DEBUG_SIGNAL_NAMES = [
    "position",
    "velocity",
    "position_command",
    "velocity_command",
    "raw_motor_position",
    "raw_motor_velocity",
    "signed_motor_position",
    "signed_motor_velocity",
    "motor_position_command",
    "motor_velocity_command",
    "joint_gravity_torque",
    "motor_gravity_torque",
    "total_t_ff",
    "mit_kp",
    "mit_kd",
    "has_feedback",
    "error_code",
]
HARDWARE_DEBUG_FIELDS = [
    f"hw_debug_{joint}_{signal}"
    for joint in JOINT_NAMES
    for signal in HARDWARE_DEBUG_SIGNAL_NAMES
]

SIGNAL_GROUPS = {
    "vr_input": ["vr_x", "vr_y", "vr_z", "vr_roll", "vr_pitch", "vr_yaw", "trigger_value"],
    "servo_input": [
        "twist_linear_x",
        "twist_linear_y",
        "twist_linear_z",
        "twist_angular_x",
        "twist_angular_y",
        "twist_angular_z",
    ],
    "servo_output": [f"traj_Joint{i}_velocity" for i in range(1, 8)],
    "control_debug": CONTROL_DEBUG_FIELDS,
    "hardware_debug": HARDWARE_DEBUG_FIELDS,
    "robot_state": [f"state_Joint{i}_position" for i in range(1, 8)],
    "end_effector": ["ee_x", "ee_y", "ee_z", "ee_roll", "ee_pitch", "ee_yaw"],
    "status": ["servo_status", "servo_status_name", "servo_status_source"],
}

COMPACT_COLUMNS = [
    "time_s",
    "vr_roll",
    "vr_pitch",
    "vr_yaw",
    "twist_angular_x",
    "twist_angular_y",
    "twist_angular_z",
    "ee_roll",
    "ee_pitch",
    "ee_yaw",
    "traj_Joint5_velocity",
    "traj_Joint6_velocity",
    "traj_Joint7_velocity",
    "control_rotation_error_norm",
    "control_angular_cmd_norm",
    "raw_q_dot_Joint7_velocity",
    "unitless_joint_cmd_Joint7_velocity",
    "hw_debug_Joint2_position",
    "hw_debug_Joint2_position_command",
    "hw_debug_Joint2_motor_position_command",
    "hw_debug_Joint2_motor_gravity_torque",
    "hw_debug_Joint2_total_t_ff",
    "hw_debug_Joint3_position",
    "hw_debug_Joint3_position_command",
    "hw_debug_Joint3_raw_motor_position",
    "hw_debug_Joint3_raw_motor_velocity",
    "hw_debug_Joint3_signed_motor_position",
    "hw_debug_Joint3_signed_motor_velocity",
    "hw_debug_Joint3_motor_position_command",
    "hw_debug_Joint3_motor_velocity_command",
    "hw_debug_Joint3_joint_gravity_torque",
    "hw_debug_Joint3_motor_gravity_torque",
    "hw_debug_Joint3_total_t_ff",
    "hw_debug_Joint3_error_code",
    "hw_debug_Joint5_position_command",
    "hw_debug_Joint5_motor_velocity_command",
    "hw_debug_Joint5_total_t_ff",
    "hw_debug_Joint6_position_command",
    "hw_debug_Joint6_motor_velocity_command",
    "hw_debug_Joint6_total_t_ff",
    "hw_debug_Joint7_position_command",
    "hw_debug_Joint7_motor_velocity_command",
    "hw_debug_Joint7_total_t_ff",
    "servo_status_name",
]


def read_csv_rows(path: Path) -> List[Dict[str, object]]:
    if not path.exists():
        return []
    with path.open("r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        rows = []
        for raw in reader:
            row: Dict[str, object] = {}
            for key, value in raw.items():
                if key is None:
                    continue
                row[key] = parse_cell(value)
            rows.append(row)
        return rows


def parse_cell(value: Optional[str]) -> object:
    if value is None or value == "":
        return None
    try:
        return float(value)
    except ValueError:
        return value


def read_json(path: Path) -> Dict[str, object]:
    if not path.exists():
        return {}
    with path.open("r", encoding="utf-8") as handle:
        data = json.load(handle)
    return data if isinstance(data, dict) else {}


def build_agent_packet(log_dir: Path, max_rows: int = 80) -> Dict[str, object]:
    log_dir = Path(log_dir)
    samples = read_csv_rows(log_dir / "samples.csv")
    events = read_csv_rows(log_dir / "events.csv")
    summary = read_json(log_dir / "summary.json")
    selected_indices = select_representative_indices(samples, events, max_rows)
    compact_samples = [compact_row(samples[index]) for index in selected_indices]
    metrics = extract_key_metrics(summary, samples)
    return {
        "source": {
            "log_dir": str(log_dir),
            "sample_count": int(summary.get("sample_count") or len(samples)),
            "event_count": int(summary.get("event_count") or len(events)),
            "duration_s": summary.get("duration_s"),
        },
        "available_signals": {
            "raw_samples": "samples.csv",
            "raw_events": "events.csv",
            "raw_summary": "summary.json",
            "groups": SIGNAL_GROUPS,
        },
        "questions_to_judge": QUESTIONS_TO_JUDGE,
        "key_metrics": metrics,
        "diagnostic_hints": summary.get("diagnostic_hints", []),
        "events": compact_events(events, limit=30),
        "compact_samples": compact_samples,
        "recommended_reading_order": ["agent_packet.md", "summary.json", "events.csv", "samples.csv only around cited timestamps"],
    }


def extract_key_metrics(summary: Dict[str, object], samples: Sequence[Dict[str, object]]) -> Dict[str, object]:
    metrics = {
        "vr_rpy_peak_rad": summary.get("vr_rpy_peak_rad", {}),
        "twist_angular_peak_unitless": summary.get("twist_angular_peak_unitless", {}),
        "ee_rpy_peak_rad": summary.get("ee_rpy_peak_rad", {}),
        "estimated_lag_s": summary.get("estimated_lag_s", {}),
        "wrist_joint_velocity_share": summary.get("wrist_joint_velocity_share"),
        "servo_warning_counts": summary.get("servo_warning_counts", {}),
    }
    metrics["j5_j6_j7_velocity_peak"] = {
        "Joint5": max_abs(row.get("traj_Joint5_velocity") for row in samples),
        "Joint6": max_abs(row.get("traj_Joint6_velocity") for row in samples),
        "Joint7": max_abs(row.get("traj_Joint7_velocity") for row in samples),
    }
    metrics["control_debug_peak"] = {
        "position_error_norm": max_abs(row.get("control_position_error_norm") for row in samples),
        "rotation_error_norm": max_abs(row.get("control_rotation_error_norm") for row in samples),
        "linear_cmd_norm": max_abs(row.get("control_linear_cmd_norm") for row in samples),
        "angular_cmd_norm": max_abs(row.get("control_angular_cmd_norm") for row in samples),
    }
    metrics["raw_q_dot_peak"] = {
        joint: max_abs(row.get(f"raw_q_dot_{joint}_velocity") for row in samples)
        for joint in JOINT_NAMES
    }
    metrics["unitless_joint_cmd_peak"] = {
        joint: max_abs(row.get(f"unitless_joint_cmd_{joint}_velocity") for row in samples)
        for joint in JOINT_NAMES
    }
    metrics["data_presence"] = {
        "has_vr_pose": any(row.get("vr_roll") is not None for row in samples),
        "has_twist": any(row.get("twist_angular_x") is not None for row in samples),
        "has_control_debug": any(row.get("control_rotation_error_norm") is not None for row in samples),
        "has_hardware_debug": any(row.get("hw_debug_Joint1_position") is not None for row in samples),
        "has_trajectory": any(row.get("traj_Joint1_velocity") is not None for row in samples),
        "has_ee_tf": any(row.get("ee_roll") is not None for row in samples),
        "has_servo_status": any(row.get("servo_status_name") for row in samples),
    }
    return metrics


def select_representative_indices(
    samples: Sequence[Dict[str, object]], events: Sequence[Dict[str, object]], max_rows: int
) -> List[int]:
    if not samples or max_rows <= 0:
        return []
    candidates = {0, len(samples) - 1}
    time_values = [to_float(row.get("time_s")) for row in samples]
    for field in [
        "vr_roll",
        "vr_pitch",
        "vr_yaw",
        "twist_angular_x",
        "twist_angular_y",
        "twist_angular_z",
        "ee_roll",
        "ee_pitch",
        "ee_yaw",
        "traj_Joint5_velocity",
        "traj_Joint6_velocity",
        "traj_Joint7_velocity",
    ]:
        index = index_of_peak_abs(samples, field)
        if index is not None:
            candidates.add(index)
    for event in events[:20]:
        event_time = to_float(event.get("time_s"))
        nearest = nearest_time_index(time_values, event_time)
        if nearest is not None:
            candidates.add(nearest)
            if nearest > 0:
                candidates.add(nearest - 1)
            if nearest + 1 < len(samples):
                candidates.add(nearest + 1)
    return downsample_indices(sorted(candidates), max_rows)


def downsample_indices(indices: List[int], max_rows: int) -> List[int]:
    if len(indices) <= max_rows:
        return indices
    if max_rows == 1:
        return [indices[0]]
    step = (len(indices) - 1) / float(max_rows - 1)
    return [indices[round(i * step)] for i in range(max_rows)]


def compact_row(row: Dict[str, object]) -> Dict[str, object]:
    return {key: normalize_value(row.get(key)) for key in COMPACT_COLUMNS if key in row}


def compact_events(events: Sequence[Dict[str, object]], limit: int) -> List[Dict[str, object]]:
    return [{key: normalize_value(value) for key, value in event.items()} for event in events[:limit]]


def normalize_value(value: object) -> object:
    if isinstance(value, float):
        if math.isfinite(value):
            return round(value, 6)
        return None
    return value


def max_abs(values) -> float:
    usable = [abs(value) for value in (to_float(value) for value in values) if value is not None]
    return round(max(usable), 6) if usable else 0.0


def index_of_peak_abs(rows: Sequence[Dict[str, object]], field: str) -> Optional[int]:
    best_index = None
    best_value = -1.0
    for index, row in enumerate(rows):
        value = to_float(row.get(field))
        if value is None:
            continue
        abs_value = abs(value)
        if abs_value > best_value:
            best_value = abs_value
            best_index = index
    return best_index


def nearest_time_index(times: Sequence[Optional[float]], target: Optional[float]) -> Optional[int]:
    if target is None:
        return None
    best: Tuple[float, Optional[int]] = (float("inf"), None)
    for index, value in enumerate(times):
        if value is None:
            continue
        distance = abs(value - target)
        if distance < best[0]:
            best = (distance, index)
    return best[1]


def to_float(value: object) -> Optional[float]:
    if isinstance(value, (int, float)):
        return float(value) if math.isfinite(float(value)) else None
    if isinstance(value, str):
        try:
            return float(value)
        except ValueError:
            return None
    return None


def write_agent_packet(log_dir: Path, packet: Dict[str, object]) -> Tuple[Path, Path]:
    log_dir = Path(log_dir)
    json_path = log_dir / "agent_packet.json"
    md_path = log_dir / "agent_packet.md"
    with json_path.open("w", encoding="utf-8") as handle:
        json.dump(packet, handle, indent=2, ensure_ascii=False)
    md_path.write_text(render_markdown(packet), encoding="utf-8")
    return json_path, md_path


def render_markdown(packet: Dict[str, object]) -> str:
    lines = ["# VR Motion Agent Packet", ""]
    source = packet.get("source", {})
    lines.append("## Source")
    lines.append(f"- log_dir: `{source.get('log_dir', '')}`")
    lines.append(f"- samples: `{source.get('sample_count', 0)}`")
    lines.append(f"- events: `{source.get('event_count', 0)}`")
    lines.append(f"- duration_s: `{source.get('duration_s', '')}`")
    lines.append("")
    lines.append("## Questions To Judge")
    for question in packet.get("questions_to_judge", []):
        lines.append(f"- `{question}`")
    lines.append("")
    lines.append("## Key Metrics")
    lines.append("```json")
    lines.append(json.dumps(packet.get("key_metrics", {}), indent=2, ensure_ascii=False))
    lines.append("```")
    hints = packet.get("diagnostic_hints", [])
    if hints:
        lines.append("")
        lines.append("## Diagnostic Hints")
        for hint in hints:
            lines.append(f"- {hint}")
    lines.append("")
    lines.append("## Events")
    for event in packet.get("events", []):
        lines.append(f"- `{event.get('time_s', '')}` `{event.get('kind', '')}` {event.get('detail', '')}")
    lines.append("")
    lines.append("## Compact Samples")
    lines.append("Only representative rows are included. Read raw `samples.csv` only near cited timestamps.")
    lines.append("```json")
    lines.append(json.dumps(packet.get("compact_samples", []), indent=2, ensure_ascii=False))
    lines.append("```")
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description="Create compact agent packets from vr_motion_logger output.")
    parser.add_argument("log_dir", type=Path, help="Directory containing samples.csv, events.csv, and summary.json")
    parser.add_argument("--max-rows", type=int, default=80, help="Maximum representative sample rows to include")
    parser.add_argument("--print-md", action="store_true", help="Print markdown packet to stdout")
    args = parser.parse_args()

    packet = build_agent_packet(args.log_dir, max_rows=args.max_rows)
    json_path, md_path = write_agent_packet(args.log_dir, packet)
    if args.print_md:
        print(md_path.read_text(encoding="utf-8"))
    else:
        print(f"Wrote {json_path}")
        print(f"Wrote {md_path}")


if __name__ == "__main__":
    main()
