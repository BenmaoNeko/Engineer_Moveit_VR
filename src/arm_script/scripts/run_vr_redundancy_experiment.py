#!/usr/bin/env python3
"""Run VR redundancy experiments with real Pico or generated input."""

import argparse
import csv
import json
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence


MOTIONS = ("hold", "updown", "leftright", "forward", "pitch", "roll", "yaw", "release")
INPUT_SOURCES = ("pico", "fake")
TIP_COMMAND = (
    "ros2 run arm_script run_vr_redundancy_experiment "
    "--input pico --mode redundant --duration 0"
)


@dataclass(frozen=True)
class ExperimentRun:
    label: str
    use_joint_servo_output: bool


@dataclass(frozen=True)
class RunResult:
    label: str
    run_dir: Path
    motion_log_dir: Optional[Path]
    summary_status: str = "not_run"


@dataclass
class ManagedProcess:
    name: str
    command: List[str]
    process: subprocess.Popen
    log_handle: object


def expand_mode(mode: str) -> List[ExperimentRun]:
    normalized = mode.strip().lower()
    if normalized in ("twist", "a", "false"):
        return [ExperimentRun("A_twist", False)]
    if normalized in ("redundant", "redundancy", "ik", "b", "true"):
        return [ExperimentRun("B_redundant_ik", True)]
    if normalized == "both":
        return [ExperimentRun("A_twist", False), ExperimentRun("B_redundant_ik", True)]
    raise ValueError(f"unsupported mode: {mode}")


def build_sim_launch_command(use_joint_servo_output: bool) -> List[str]:
    value = "true" if use_joint_servo_output else "false"
    return [
        "ros2",
        "launch",
        "arm_script",
        "sim_vr_servo.launch.py",
        f"use_joint_servo_output:={value}",
    ]


def build_fake_vr_command(motion: str, period_s: float, amplitude: float) -> List[str]:
    return [
        "ros2",
        "run",
        "arm_script",
        "fake_vr_publisher",
        "--motion",
        motion,
        "--period",
        format_float(period_s),
        "--amplitude",
        format_float(amplitude),
    ]


def build_pico_receiver_command(workspace_root: Path) -> List[str]:
    return ["python3", str(workspace_root / "pico4" / "pico4_pose_ros2.py")]


def build_joint_monitor_command() -> List[str]:
    return ["ros2", "run", "arm_script", "joint_monitor"]


def build_motion_logger_command(output_dir: Path) -> List[str]:
    return [
        "ros2",
        "run",
        "arm_script",
        "vr_motion_logger",
        "--ros-args",
        "-p",
        f"output_dir:={output_dir}",
    ]


def build_summarize_command(log_dir: Path) -> List[str]:
    return ["ros2", "run", "arm_script", "vr_motion_summarize", str(log_dir), "--max-rows", "80"]


def format_float(value: float) -> str:
    return ("%s" % float(value)).rstrip("0").rstrip(".") if "." in "%s" % float(value) else "%s" % float(value)


def build_manifest(
    mode: str,
    input_source: str,
    motion: str,
    duration_s: float,
    period_s: float,
    amplitude: float,
    startup_settle_s: float,
    output_root: Path,
) -> Dict[str, object]:
    return {
        "experiment_kind": "simulation",
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "mode": mode,
        "input_source": input_source,
        "motion": motion,
        "duration_s": duration_s,
        "period_s": period_s,
        "amplitude": amplitude,
        "startup_settle_s": startup_settle_s,
        "output_root": str(output_root),
        "tip_command": TIP_COMMAND,
        "signals_recorded": [
            "VR input /pico4/right_controller and /pico4/right_joy",
            "Servo input /delta_twist_cmds and /delta_joint_cmds",
            "Servo output /arm_controller/joint_trajectory",
            "Robot state /joint_states",
            "TCP TF base_link -> planning_tip_link",
            "Servo status /moveit_servo/status and /vr_servo_node/status",
        ],
    }


def build_run_commands(
    run: ExperimentRun,
    input_source: str,
    motion: str,
    period_s: float,
    amplitude: float,
    motion_output_root: Path,
    workspace_root: Path,
) -> Dict[str, List[str]]:
    commands = {
        "launch": build_sim_launch_command(run.use_joint_servo_output),
        "logger": build_motion_logger_command(motion_output_root),
        "joint_monitor": build_joint_monitor_command(),
    }
    if input_source == "pico":
        commands["pico_receiver"] = build_pico_receiver_command(workspace_root)
    elif input_source == "fake":
        commands["fake_vr"] = build_fake_vr_command(motion, period_s, amplitude)
    else:
        raise ValueError(f"unsupported input source: {input_source}")
    return commands


def write_json(path: Path, data: Dict[str, object]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")


def read_json(path: Path) -> Dict[str, object]:
    if not path or not path.exists():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return {}
    return data if isinstance(data, dict) else {}


def newest_motion_log_dir(root: Path) -> Optional[Path]:
    if not root.exists():
        return None
    candidates = [path for path in root.iterdir() if path.is_dir()]
    if not candidates:
        return None
    return max(candidates, key=lambda path: path.stat().st_mtime)


def build_child_environment(base_env: Optional[Dict[str, str]] = None) -> Dict[str, str]:
    env = dict(os.environ if base_env is None else base_env)
    # sim_vr_servo.launch.py sets the same value inside launch. All helper
    # processes must match it or DDS discovery splits into two invisible groups.
    env["ROS_LOCALHOST_ONLY"] = "1"
    return env


def start_process(name: str, command: Sequence[str], log_path: Path, cwd: Path) -> ManagedProcess:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_handle = log_path.open("w", encoding="utf-8")
    log_handle.write("$ " + " ".join(str(part) for part in command) + "\n\n")
    log_handle.flush()
    process = subprocess.Popen(
        list(command),
        cwd=str(cwd),
        stdout=log_handle,
        stderr=subprocess.STDOUT,
        text=True,
        env=build_child_environment(),
        preexec_fn=os.setsid,
    )
    return ManagedProcess(name=name, command=list(command), process=process, log_handle=log_handle)


def stop_process(managed: ManagedProcess, timeout_s: float = 8.0) -> None:
    process = managed.process
    if process.poll() is None:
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
    managed.log_handle.flush()
    managed.log_handle.close()


def stop_all(processes: Iterable[ManagedProcess]) -> None:
    for managed in reversed(list(processes)):
        stop_process(managed)


def run_command_to_log(command: Sequence[str], log_path: Path, cwd: Path) -> int:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("w", encoding="utf-8") as handle:
        handle.write("$ " + " ".join(str(part) for part in command) + "\n\n")
        handle.flush()
        return subprocess.call(
            list(command),
            cwd=str(cwd),
            stdout=handle,
            stderr=subprocess.STDOUT,
            text=True,
            env=build_child_environment(),
        )


def run_one_experiment(
    run: ExperimentRun,
    experiment_dir: Path,
    input_source: str,
    motion: str,
    duration_s: float,
    period_s: float,
    amplitude: float,
    startup_settle_s: float,
    cwd: Path,
    dry_run: bool = False,
) -> RunResult:
    run_dir = experiment_dir / run.label
    run_dir.mkdir(parents=True, exist_ok=True)
    motion_output_root = run_dir / "vr_motion"
    commands = build_run_commands(
        run=run,
        input_source=input_source,
        motion=motion,
        period_s=period_s,
        amplitude=amplitude,
        motion_output_root=motion_output_root,
        workspace_root=cwd,
    )
    write_json(run_dir / "commands.json", commands)
    if dry_run:
        return RunResult(label=run.label, run_dir=run_dir, motion_log_dir=None, summary_status="dry_run")

    processes: List[ManagedProcess] = []
    try:
        processes.append(start_process("launch", commands["launch"], run_dir / "launch.log", cwd))
        time.sleep(startup_settle_s)
        processes.append(start_process("logger", commands["logger"], run_dir / "logger.log", cwd))
        processes.append(start_process("joint_monitor", commands["joint_monitor"], run_dir / "joint_monitor.log", cwd))
        time.sleep(1.0)
        if input_source == "pico":
            processes.append(start_process("pico_receiver", commands["pico_receiver"], run_dir / "pico_receiver.log", cwd))
        else:
            processes.append(start_process("fake_vr", commands["fake_vr"], run_dir / "fake_vr.log", cwd))
        if duration_s <= 0.0:
            while True:
                time.sleep(1.0)
        else:
            time.sleep(duration_s)
    finally:
        stop_all(processes)

    motion_log_dir = newest_motion_log_dir(motion_output_root)
    summary_status = "missing_log_dir"
    if motion_log_dir is not None:
        code = run_command_to_log(build_summarize_command(motion_log_dir), run_dir / "summarize.log", cwd)
        summary_status = "ok" if code == 0 else f"summarize_failed_{code}"
    result = RunResult(label=run.label, run_dir=run_dir, motion_log_dir=motion_log_dir, summary_status=summary_status)
    write_json(run_dir / "result.json", run_result_to_dict(result))
    return result


def run_result_to_dict(result: RunResult) -> Dict[str, object]:
    return {
        "label": result.label,
        "run_dir": str(result.run_dir),
        "motion_log_dir": str(result.motion_log_dir) if result.motion_log_dir else None,
        "summary_status": result.summary_status,
    }


def read_samples(path: Path) -> List[Dict[str, object]]:
    if not path.exists():
        return []
    with path.open("r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        return [{key: parse_cell(value) for key, value in row.items()} for row in reader]


def parse_cell(value: Optional[str]) -> object:
    if value is None or value == "":
        return None
    try:
        return float(value)
    except ValueError:
        return value


def max_abs(values: Iterable[object]) -> float:
    usable = [abs(value) for value in values if isinstance(value, (int, float))]
    return max(usable) if usable else 0.0


def joint_travel(samples: Sequence[Dict[str, object]], joint: str) -> float:
    field = f"state_{joint}_position"
    values = [row.get(field) for row in samples if isinstance(row.get(field), (int, float))]
    if len(values) < 2:
        return 0.0
    return sum(abs(b - a) for a, b in zip(values, values[1:]))


def load_run_metrics(result: RunResult) -> Dict[str, object]:
    if result.motion_log_dir is None:
        return {"label": result.label, "status": result.summary_status}
    summary = read_json(result.motion_log_dir / "summary.json")
    packet = read_json(result.motion_log_dir / "agent_packet.json")
    samples = read_samples(result.motion_log_dir / "samples.csv")
    key_metrics = packet.get("key_metrics", {}) if isinstance(packet.get("key_metrics"), dict) else {}
    return {
        "label": result.label,
        "status": result.summary_status,
        "duration_s": summary.get("duration_s"),
        "estimated_lag_s": summary.get("estimated_lag_s", {}),
        "servo_warning_counts": summary.get("servo_warning_counts", {}),
        "wrist_joint_velocity_share": summary.get("wrist_joint_velocity_share"),
        "j5_j6_j7_velocity_peak": key_metrics.get("j5_j6_j7_velocity_peak", {}),
        "data_presence": key_metrics.get("data_presence", {}),
        "joint_travel": {
            "Joint5": joint_travel(samples, "Joint5"),
            "Joint6": joint_travel(samples, "Joint6"),
            "Joint7": joint_travel(samples, "Joint7"),
        },
        "motion_log_dir": str(result.motion_log_dir),
    }


def render_comparison_report(results: Sequence[RunResult]) -> str:
    metrics = [load_run_metrics(result) for result in results]
    lines = [
        "# VR Redundancy Experiment Comparison",
        "",
        "## Runs",
        "",
        "| Run | Status | Motion log |",
        "|---|---|---|",
    ]
    for item in metrics:
        lines.append(f"| {item['label']} | {item.get('status', '')} | `{item.get('motion_log_dir', '')}` |")
    lines.extend([
        "",
        "## VR to TCP mapping evidence",
        "",
        "| Run | Data presence | Estimated lag s |",
        "|---|---|---|",
    ])
    for item in metrics:
        lines.append(
            f"| {item['label']} | `{json.dumps(item.get('data_presence', {}), ensure_ascii=False)}` | "
            f"`{json.dumps(item.get('estimated_lag_s', {}), ensure_ascii=False)}` |"
        )
    lines.extend([
        "",
        "## Joint stall evidence",
        "",
        "| Run | J5/J6/J7 velocity peak | J5/J6/J7 travel | Wrist velocity share | Servo warnings |",
        "|---|---|---|---|---|",
    ])
    for item in metrics:
        lines.append(
            f"| {item['label']} | `{json.dumps(item.get('j5_j6_j7_velocity_peak', {}), ensure_ascii=False)}` | "
            f"`{json.dumps(round_dict(item.get('joint_travel', {})), ensure_ascii=False)}` | "
            f"`{item.get('wrist_joint_velocity_share')}` | "
            f"`{json.dumps(item.get('servo_warning_counts', {}), ensure_ascii=False)}` |"
        )
    lines.extend([
        "",
        "## Reading order",
        "",
        "1. Read `comparison.md` for the A/B overview.",
        "2. Read each run's `agent_packet.md` for compact diagnostics.",
        "3. Read `events.csv` near status changes or joint velocity flips.",
        "4. Read `samples.csv` only around cited timestamps.",
    ])
    return "\n".join(lines) + "\n"


def round_dict(values: object) -> Dict[str, float]:
    if not isinstance(values, dict):
        return {}
    return {
        str(key): round(float(value), 6)
        for key, value in values.items()
        if isinstance(value, (int, float))
    }


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run VR redundancy experiments and collect motion diagnostics.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Tip:\n"
            f"  {TIP_COMMAND}\n\n"
            "This starts RViz/MoveIt/vr_servo_node plus the real Pico UDP receiver, then records "
            "hand input, TCP motion, Servo commands, joint states, and status signals."
        ),
    )
    parser.add_argument("--input", choices=INPUT_SOURCES, default="pico", help="pico=real Pico UDP receiver, fake=generated VR motion")
    parser.add_argument("--mode", choices=["twist", "redundant", "both"], default="redundant")
    parser.add_argument("--motion", choices=MOTIONS, default="updown")
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds to record per mode; 0 means run until Ctrl+C")
    parser.add_argument("--period", type=float, default=4.0, help="Fake VR motion period in seconds")
    parser.add_argument("--amplitude", type=float, default=0.10, help="Fake VR translation meters or rotation radians")
    parser.add_argument("--startup-settle", type=float, default=8.0, help="Seconds to wait after launching simulation")
    parser.add_argument("--between-run-settle", type=float, default=3.0, help="Seconds to wait between A/B runs")
    parser.add_argument(
        "--output-root",
        type=Path,
        default=Path("logs/vr_redundancy_experiments"),
        help="Root directory for experiment logs",
    )
    parser.add_argument("--dry-run", action="store_true", help="Write commands/manifests without starting ROS processes")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    runs = expand_mode(args.mode)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    experiment_dir = args.output_root / f"{timestamp}_{args.motion}"
    experiment_dir.mkdir(parents=True, exist_ok=True)
    manifest = build_manifest(
        mode=args.mode,
        input_source=args.input,
        motion=args.motion,
        duration_s=args.duration,
        period_s=args.period,
        amplitude=args.amplitude,
        startup_settle_s=args.startup_settle,
        output_root=args.output_root,
    )
    write_json(experiment_dir / "manifest.json", manifest)
    print(f"Experiment directory: {experiment_dir}")
    print(f"Tip command: {TIP_COMMAND}")

    results: List[RunResult] = []
    try:
        for index, run in enumerate(runs):
            if index > 0 and not args.dry_run:
                time.sleep(args.between_run_settle)
            print(f"Running {run.label} (use_joint_servo_output={run.use_joint_servo_output})")
            result = run_one_experiment(
                run=run,
                experiment_dir=experiment_dir,
                input_source=args.input,
                motion=args.motion,
                duration_s=args.duration,
                period_s=args.period,
                amplitude=args.amplitude,
                startup_settle_s=args.startup_settle,
                cwd=Path.cwd(),
                dry_run=args.dry_run,
            )
            results.append(result)
            print(f"Result {run.label}: {result.summary_status}")
    except KeyboardInterrupt:
        print("Interrupted; partial logs remain in experiment directory.", file=sys.stderr)
        return 130

    report = render_comparison_report(results)
    (experiment_dir / "comparison.md").write_text(report, encoding="utf-8")
    write_json(experiment_dir / "results.json", {"runs": [run_result_to_dict(result) for result in results]})
    print(f"Wrote {experiment_dir / 'comparison.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
