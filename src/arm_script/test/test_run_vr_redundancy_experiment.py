#!/usr/bin/env python3

import importlib.util
import json
from pathlib import Path


def load_experiment_module():
    script = Path(__file__).resolve().parents[1] / "scripts" / "run_vr_redundancy_experiment.py"
    spec = importlib.util.spec_from_file_location("run_vr_redundancy_experiment", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_mode_both_expands_to_twist_and_redundant_runs():
    experiment = load_experiment_module()

    runs = experiment.expand_mode("both")

    assert [run.label for run in runs] == ["A_twist", "B_redundant_ik"]
    assert [run.use_joint_servo_output for run in runs] == [False, True]


def test_command_builders_use_launch_override_and_fake_vr_parameters():
    experiment = load_experiment_module()

    assert experiment.build_sim_launch_command(True) == [
        "ros2",
        "launch",
        "arm_script",
        "sim_vr_servo.launch.py",
        "use_joint_servo_output:=true",
    ]
    assert experiment.build_fake_vr_command("pitch", 3.5, 0.25) == [
        "ros2",
        "run",
        "arm_script",
        "fake_vr_publisher",
        "--motion",
        "pitch",
        "--period",
        "3.5",
        "--amplitude",
        "0.25",
    ]
    assert experiment.build_pico_receiver_command(Path("/ws")) == [
        "python3",
        "/ws/pico4/pico4_pose_ros2.py",
    ]


def test_manifest_marks_simulation_experiment_and_tip_command():
    experiment = load_experiment_module()

    manifest = experiment.build_manifest(
        mode="both",
        input_source="pico",
        motion="updown",
        duration_s=60.0,
        period_s=4.0,
        amplitude=0.10,
        startup_settle_s=8.0,
        output_root=Path("logs/vr_redundancy_experiments"),
    )

    assert manifest["experiment_kind"] == "simulation"
    assert manifest["input_source"] == "pico"
    assert manifest["motion"] == "updown"
    assert "ros2 run arm_script run_vr_redundancy_experiment" in experiment.TIP_COMMAND
    assert "--input pico" in experiment.TIP_COMMAND


def test_process_plan_uses_pico_receiver_for_real_input():
    experiment = load_experiment_module()
    run = experiment.ExperimentRun("B_redundant_ik", True)

    commands = experiment.build_run_commands(
        run=run,
        input_source="pico",
        motion="updown",
        period_s=4.0,
        amplitude=0.10,
        motion_output_root=Path("logs/run/vr_motion"),
        workspace_root=Path("/ws"),
    )

    assert "fake_vr" not in commands
    assert commands["pico_receiver"] == ["python3", "/ws/pico4/pico4_pose_ros2.py"]


def test_child_ros_environment_matches_sim_launch_localhost_discovery():
    experiment = load_experiment_module()

    env = experiment.build_child_environment({"PATH": "/usr/bin"})

    assert env["PATH"] == "/usr/bin"
    assert env["ROS_LOCALHOST_ONLY"] == "1"


def test_comparison_report_surfaces_mapping_and_joint_stall_metrics(tmp_path):
    experiment = load_experiment_module()
    run_a = tmp_path / "A_twist" / "vr_motion" / "20260518_120000"
    run_b = tmp_path / "B_redundant_ik" / "vr_motion" / "20260518_120100"
    run_a.mkdir(parents=True)
    run_b.mkdir(parents=True)
    (run_a / "summary.json").write_text(json.dumps({
        "duration_s": 60.0,
        "estimated_lag_s": {"roll": 0.02, "pitch": 0.04, "yaw": 0.03},
        "servo_warning_counts": {"JOINT_BOUND": 2},
        "wrist_joint_velocity_share": 0.72,
    }), encoding="utf-8")
    (run_b / "summary.json").write_text(json.dumps({
        "duration_s": 60.0,
        "estimated_lag_s": {"roll": 0.01, "pitch": 0.02, "yaw": 0.02},
        "servo_warning_counts": {},
        "wrist_joint_velocity_share": 0.41,
    }), encoding="utf-8")
    (run_a / "agent_packet.json").write_text(json.dumps({
        "key_metrics": {
            "j5_j6_j7_velocity_peak": {"Joint5": 0.8, "Joint6": 0.7, "Joint7": 0.2},
            "data_presence": {"has_vr_pose": True, "has_ee_tf": True, "has_trajectory": True},
        }
    }), encoding="utf-8")
    (run_b / "agent_packet.json").write_text(json.dumps({
        "key_metrics": {
            "j5_j6_j7_velocity_peak": {"Joint5": 0.4, "Joint6": 0.3, "Joint7": 0.2},
            "data_presence": {"has_vr_pose": True, "has_ee_tf": True, "has_trajectory": True},
        }
    }), encoding="utf-8")

    report = experiment.render_comparison_report([
        experiment.RunResult(label="A_twist", run_dir=tmp_path / "A_twist", motion_log_dir=run_a),
        experiment.RunResult(label="B_redundant_ik", run_dir=tmp_path / "B_redundant_ik", motion_log_dir=run_b),
    ])

    assert "VR to TCP mapping evidence" in report
    assert "Joint stall evidence" in report
    assert "JOINT_BOUND" in report
    assert "Joint5" in report
    assert "A_twist" in report and "B_redundant_ik" in report
