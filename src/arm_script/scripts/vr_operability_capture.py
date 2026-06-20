#!/usr/bin/env python3
"""Capture and summarize real Pico VR teleoperation operability runs."""

import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


JOINT_NAMES = [f"Joint{i}" for i in range(1, 8)]
DEFAULT_OUTPUT_ROOT = Path("logs/vr_operability")


def parse_cell(value: Optional[str]) -> object:
    if value is None or value == "":
        return None
    try:
        return float(value)
    except ValueError:
        return value


def read_csv_rows(path: Path) -> List[Dict[str, object]]:
    if not path.exists():
        return []
    with path.open("r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        return [{key: parse_cell(value) for key, value in row.items()} for row in reader]


def read_json(path: Path) -> Dict[str, object]:
    if not path.exists():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return {}
    return data if isinstance(data, dict) else {}


def write_json(path: Path, data: Dict[str, object]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")


def to_float(value: object) -> Optional[float]:
    if isinstance(value, (int, float)):
        number = float(value)
        return number if math.isfinite(number) else None
    if isinstance(value, str):
        try:
            number = float(value)
        except ValueError:
            return None
        return number if math.isfinite(number) else None
    return None


def max_abs(values: Iterable[object]) -> float:
    usable = [abs(value) for value in (to_float(value) for value in values) if value is not None]
    return round(max(usable), 6) if usable else 0.0


def vector_motion_peak(samples: Sequence[Dict[str, object]], fields: Sequence[str]) -> float:
    first = None
    peak = 0.0
    for row in samples:
        values = [to_float(row.get(field)) for field in fields]
        if any(value is None for value in values):
            continue
        vector = [float(value) for value in values]
        if first is None:
            first = vector
        delta = [value - base for value, base in zip(vector, first)]
        peak = max(peak, math.sqrt(sum(value * value for value in delta)))
    return round(peak, 6)


def data_presence(samples: Sequence[Dict[str, object]]) -> Dict[str, bool]:
    return {
        "has_vr_pose": any(row.get("vr_x") is not None or row.get("vr_roll") is not None for row in samples),
        "has_trigger": any(row.get("trigger_value") is not None for row in samples),
        "has_twist": any(row.get("twist_linear_x") is not None or row.get("twist_angular_x") is not None for row in samples),
        "has_control_debug": any(row.get("control_rotation_error_norm") is not None for row in samples),
        "has_hardware_debug": any(row.get("hw_debug_Joint1_position") is not None for row in samples),
        "has_joint_jog": any(row.get("joint_jog_Joint1_velocity") is not None for row in samples),
        "has_trajectory": any(row.get("traj_Joint1_velocity") is not None for row in samples),
        "has_joint_state": any(row.get("state_Joint1_position") is not None for row in samples),
        "has_ee_tf": any(row.get("ee_x") is not None or row.get("ee_roll") is not None for row in samples),
        "has_servo_status": any(bool(row.get("servo_status_name")) for row in samples),
    }


def joint_travel(samples: Sequence[Dict[str, object]], joint: str) -> float:
    values = [to_float(row.get(f"state_{joint}_position")) for row in samples]
    usable = [value for value in values if value is not None]
    if len(usable) < 2:
        return 0.0
    return round(sum(abs(b - a) for a, b in zip(usable, usable[1:])), 6)


def derived_joint_velocity(
    samples: Sequence[Dict[str, object]], index: int, joint: str
) -> Optional[float]:
    if index == 0:
        return None
    current = to_float(samples[index].get(f"state_{joint}_position"))
    previous = to_float(samples[index - 1].get(f"state_{joint}_position"))
    current_time = to_float(samples[index].get("time_s"))
    previous_time = to_float(samples[index - 1].get("time_s"))
    if current is None or previous is None or current_time is None or previous_time is None:
        return None
    dt = current_time - previous_time
    if dt <= 1e-9:
        return None
    return (current - previous) / dt


def observed_joint_velocity(samples: Sequence[Dict[str, object]], index: int, joint: str) -> float:
    state_velocity = to_float(samples[index].get(f"state_{joint}_velocity"))
    derived_velocity = derived_joint_velocity(samples, index, joint)
    candidates = [abs(value) for value in (state_velocity, derived_velocity) if value is not None]
    return max(candidates) if candidates else 0.0


def per_joint_metrics(
    samples: Sequence[Dict[str, object]],
    command_threshold: float = 0.05,
    response_velocity_threshold: float = 0.01,
) -> Dict[str, Dict[str, object]]:
    result: Dict[str, Dict[str, object]] = {}
    for joint in JOINT_NAMES:
        trajectory_field = f"traj_{joint}_velocity"
        state_velocity_field = f"state_{joint}_velocity"
        commanded_samples = 0
        stalled_samples = 0
        for index, row in enumerate(samples):
            command_velocity = abs(to_float(row.get(trajectory_field)) or 0.0)
            if command_velocity <= command_threshold:
                continue
            commanded_samples += 1
            if observed_joint_velocity(samples, index, joint) < response_velocity_threshold:
                stalled_samples += 1
        stall_ratio = stalled_samples / commanded_samples if commanded_samples else 0.0
        result[joint] = {
            "trajectory_velocity_peak": max_abs(row.get(trajectory_field) for row in samples),
            "state_velocity_peak": max_abs(row.get(state_velocity_field) for row in samples),
            "travel_rad": joint_travel(samples, joint),
            "commanded_samples": commanded_samples,
            "stalled_samples": stalled_samples,
            "stall_ratio": round(stall_ratio, 6),
        }
    return result


def suspicious_joint_ranking(per_joint: Dict[str, Dict[str, object]]) -> List[Dict[str, object]]:
    ranking = []
    for joint, metrics in per_joint.items():
        stall_ratio = float(metrics.get("stall_ratio") or 0.0)
        commanded_samples = int(metrics.get("commanded_samples") or 0)
        trajectory_peak = float(metrics.get("trajectory_velocity_peak") or 0.0)
        travel = float(metrics.get("travel_rad") or 0.0)
        score = stall_ratio * commanded_samples
        if commanded_samples > 0 and travel < 1e-6:
            score += 1.0
        if stall_ratio <= 0.0 and commanded_samples == 0:
            continue
        ranking.append({
            "joint": joint,
            "score": round(score, 6),
            "stall_ratio": round(stall_ratio, 6),
            "commanded_samples": commanded_samples,
            "trajectory_velocity_peak": round(trajectory_peak, 6),
            "travel_rad": round(travel, 6),
        })
    return sorted(
        ranking,
        key=lambda item: (
            float(item["score"]),
            float(item["stall_ratio"]),
            float(item["trajectory_velocity_peak"]),
        ),
        reverse=True,
    )


def compact_events(events: Sequence[Dict[str, object]], limit: int = 20) -> List[Dict[str, object]]:
    return [dict(event) for event in events[:limit]]


def compute_operability_metrics(
    samples: Sequence[Dict[str, object]],
    events: Sequence[Dict[str, object]],
    summary: Dict[str, object],
    packet: Dict[str, object],
    label: str = "manual",
    motion_log_dir: Optional[Path] = None,
) -> Dict[str, object]:
    per_joint = per_joint_metrics(samples)
    vr_position_peak = vector_motion_peak(samples, ["vr_x", "vr_y", "vr_z"])
    tcp_position_peak = vector_motion_peak(samples, ["ee_x", "ee_y", "ee_z"])
    vr_rotation_peak = vector_motion_peak(samples, ["vr_roll", "vr_pitch", "vr_yaw"])
    tcp_rotation_peak = vector_motion_peak(samples, ["ee_roll", "ee_pitch", "ee_yaw"])
    motion_log = str(motion_log_dir) if motion_log_dir is not None else ""
    return {
        "run": {
            "label": label,
            "duration_s": summary.get("duration_s"),
            "sample_count": summary.get("sample_count", len(samples)),
            "event_count": summary.get("event_count", len(events)),
        },
        "motion_log_dir": motion_log,
        "agent_packet": str(Path(motion_log) / "agent_packet.md") if motion_log else "",
        "data_presence": data_presence(samples),
        "mapping": {
            "vr_position_peak_m": vr_position_peak,
            "tcp_position_peak_m": tcp_position_peak,
            "tcp_position_per_vr_position": round(tcp_position_peak / vr_position_peak, 6)
            if vr_position_peak > 1e-9 else None,
            "vr_rotation_peak_rad": vr_rotation_peak,
            "tcp_rotation_peak_rad": tcp_rotation_peak,
            "tcp_rotation_per_vr_rotation": round(tcp_rotation_peak / vr_rotation_peak, 6)
            if vr_rotation_peak > 1e-9 else None,
        },
        "estimated_lag_s": summary.get("estimated_lag_s", {}),
        "servo_warning_counts": summary.get("servo_warning_counts", {}),
        "packet_key_metrics": packet.get("key_metrics", {}) if isinstance(packet.get("key_metrics"), dict) else {},
        "per_joint": per_joint,
        "suspicious_joints": suspicious_joint_ranking(per_joint),
        "events": compact_events(events),
    }


def render_operability_report(metrics: Dict[str, object]) -> str:
    run = metrics.get("run", {}) if isinstance(metrics.get("run"), dict) else {}
    lines = [
        "# VR Operability Report",
        "",
        "## Run",
        f"- label: `{run.get('label', '')}`",
        f"- duration_s: `{run.get('duration_s', '')}`",
        f"- samples: `{run.get('sample_count', '')}`",
        f"- events: `{run.get('event_count', '')}`",
        f"- motion_log_dir: `{metrics.get('motion_log_dir', '')}`",
        f"- agent_packet: `{metrics.get('agent_packet', '')}`",
        "",
        "## Data Presence",
        "```json",
        json.dumps(metrics.get("data_presence", {}), indent=2, ensure_ascii=False),
        "```",
        "",
        "## VR To TCP Mapping",
        "```json",
        json.dumps(metrics.get("mapping", {}), indent=2, ensure_ascii=False),
        "```",
        "",
        "## Lag And Servo Status",
        "```json",
        json.dumps({
            "estimated_lag_s": metrics.get("estimated_lag_s", {}),
            "servo_warning_counts": metrics.get("servo_warning_counts", {}),
        }, indent=2, ensure_ascii=False),
        "```",
        "",
        "## Suspicious Joints",
        "",
        "| Rank | Joint | score | stall_ratio | commanded_samples | trajectory_velocity_peak | travel_rad |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    suspicious = metrics.get("suspicious_joints", [])
    if isinstance(suspicious, list) and suspicious:
        for index, item in enumerate(suspicious, start=1):
            if not isinstance(item, dict):
                continue
            lines.append(
                f"| {index} | {item.get('joint', '')} | {item.get('score', '')} | "
                f"{item.get('stall_ratio', '')} | {item.get('commanded_samples', '')} | "
                f"{item.get('trajectory_velocity_peak', '')} | {item.get('travel_rad', '')} |"
            )
    else:
        lines.append("|  | none | 0 | 0 | 0 | 0 | 0 |")
    lines.extend([
        "",
        "## Per Joint Metrics",
        "```json",
        json.dumps(metrics.get("per_joint", {}), indent=2, ensure_ascii=False),
        "```",
        "",
        "## Events",
    ])
    events = metrics.get("events", [])
    if isinstance(events, list) and events:
        for event in events:
            if isinstance(event, dict):
                lines.append(f"- `{event.get('time_s', '')}` `{event.get('kind', '')}` {event.get('detail', '')}")
    else:
        lines.append("- none")
    lines.extend([
        "",
        "## Agent Reading Order",
        "1. Use `skills/vr-motion-diagnostics`.",
        "2. Read the generated `agent_packet.md` first.",
        "3. Then read `agent_packet.json`, `summary.json`, and `events.csv`.",
        "4. Inspect `samples.csv` only around timestamps cited by events or the packet.",
    ])
    return "\n".join(lines) + "\n"


def newest_child_dir(root: Path) -> Optional[Path]:
    if not root.exists():
        return None
    candidates = [path for path in root.iterdir() if path.is_dir()]
    if not candidates:
        return None
    return max(candidates, key=lambda path: path.stat().st_mtime)


def build_logger_command(output_dir: Path, sample_hz: float) -> List[str]:
    return [
        "ros2",
        "run",
        "arm_script",
        "vr_motion_logger",
        "--ros-args",
        "-p",
        f"output_dir:={output_dir}",
        "-p",
        f"sample_hz:={sample_hz}",
    ]


def build_summarize_command(log_dir: Path, max_rows: int = 80) -> List[str]:
    return ["ros2", "run", "arm_script", "vr_motion_summarize", str(log_dir), "--max-rows", str(max_rows)]


def build_child_environment() -> Dict[str, str]:
    env = dict(os.environ)
    env["ROS_LOCALHOST_ONLY"] = "1"
    return env


def start_logger(command: Sequence[str], log_path: Path, cwd: Path) -> Tuple[subprocess.Popen, object]:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    handle = log_path.open("w", encoding="utf-8")
    handle.write("$ " + " ".join(str(part) for part in command) + "\n\n")
    handle.flush()
    process = subprocess.Popen(
        list(command),
        cwd=str(cwd),
        stdout=handle,
        stderr=subprocess.STDOUT,
        text=True,
        env=build_child_environment(),
        preexec_fn=os.setsid,
    )
    return process, handle


def stop_process(process: subprocess.Popen, timeout_s: float = 8.0) -> None:
    if process.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(process.pid), signal.SIGINT)
        process.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(process.pid), signal.SIGTERM)
        try:
            process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(process.pid), signal.SIGKILL)
            process.wait(timeout=3.0)
    except ProcessLookupError:
        pass


def run_command_to_log(command: Sequence[str], log_path: Path, cwd: Path) -> int:
    with log_path.open("a", encoding="utf-8") as handle:
        handle.write("\n$ " + " ".join(str(part) for part in command) + "\n\n")
        handle.flush()
        return subprocess.call(
            list(command),
            cwd=str(cwd),
            stdout=handle,
            stderr=subprocess.STDOUT,
            text=True,
            env=build_child_environment(),
        )


def run_capture(args: argparse.Namespace, cwd: Path) -> int:
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    safe_label = "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in args.label)
    run_dir = args.output_root / f"{timestamp}_{safe_label}"
    motion_root = run_dir / "vr_motion"
    run_dir.mkdir(parents=True, exist_ok=True)
    commands = {
        "logger": build_logger_command(motion_root, args.sample_hz),
    }
    write_json(run_dir / "commands.json", commands)
    if args.dry_run:
        print(f"Dry run written to {run_dir}")
        return 0

    process, handle = start_logger(commands["logger"], run_dir / "capture.log", cwd)
    interrupted = False
    try:
        if args.duration <= 0.0:
            print(f"Recording until Ctrl+C. Output: {run_dir}")
            while process.poll() is None:
                time.sleep(0.5)
        else:
            print(f"Recording {args.duration:.1f}s. Output: {run_dir}")
            deadline = time.time() + args.duration
            while time.time() < deadline and process.poll() is None:
                time.sleep(0.25)
    except KeyboardInterrupt:
        interrupted = True
        print("Stopping capture and finalizing logs...", file=sys.stderr)
    finally:
        stop_process(process)
        handle.flush()
        handle.close()

    motion_log_dir = newest_child_dir(motion_root)
    if motion_log_dir is None:
        print(f"No vr_motion log directory found under {motion_root}", file=sys.stderr)
        return 2

    summary_code = run_command_to_log(build_summarize_command(motion_log_dir), run_dir / "capture.log", cwd)
    samples = read_csv_rows(motion_log_dir / "samples.csv")
    events = read_csv_rows(motion_log_dir / "events.csv")
    summary = read_json(motion_log_dir / "summary.json")
    packet = read_json(motion_log_dir / "agent_packet.json")
    metrics = compute_operability_metrics(
        samples=samples,
        events=events,
        summary=summary,
        packet=packet,
        label=args.label,
        motion_log_dir=motion_log_dir,
    )
    metrics["summary_status"] = "ok" if summary_code == 0 else f"summarize_failed_{summary_code}"
    metrics["interrupted"] = interrupted
    write_json(run_dir / "operability_metrics.json", metrics)
    (run_dir / "operability_report.md").write_text(render_operability_report(metrics), encoding="utf-8")
    print(f"Motion log: {motion_log_dir}")
    print(f"Agent packet: {motion_log_dir / 'agent_packet.md'}")
    print(f"Operability report: {run_dir / 'operability_report.md'}")
    return 0 if summary_code == 0 else summary_code


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Record an already-running real Pico VR simulation and write operability diagnostics.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Before running this command, start pico4_pose_ros2.py and sim_vr_servo.launch.py manually.\n"
            "Example:\n"
            "  ros2 run arm_script vr_operability_capture --duration 60 --label real_pico_test"
        ),
    )
    parser.add_argument("--duration", type=float, default=60.0, help="Seconds to record; 0 means until Ctrl+C")
    parser.add_argument("--label", default="manual", help="Short label appended to the output directory")
    parser.add_argument("--output-root", type=Path, default=DEFAULT_OUTPUT_ROOT)
    parser.add_argument("--sample-hz", type=float, default=50.0)
    parser.add_argument("--dry-run", action="store_true", help="Only write commands.json; do not start the logger")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    return run_capture(args, Path.cwd())


if __name__ == "__main__":
    raise SystemExit(main())
