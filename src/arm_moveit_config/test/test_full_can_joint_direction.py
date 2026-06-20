#!/usr/bin/env python3

from pathlib import Path
import re
import sys


PACKAGE_DIR = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE_DIR / "config/arm_description_full_can.ros2_control.xacro"


def hardware_param_value(text: str, param_name: str) -> str:
    match = re.search(
        rf'<hardware>.*?<param\s+name="{re.escape(param_name)}">(?P<value>[^<]+)</param>.*?</hardware>',
        text,
        re.DOTALL,
    )
    if not match:
        raise AssertionError(f"{param_name} not found in hardware block")
    return match.group("value").strip()


def joint_block(text: str, joint_name: str) -> str:
    match = re.search(
        rf'<joint\s+name="{re.escape(joint_name)}">(?P<body>.*?)</joint>',
        text,
        re.DOTALL,
    )
    if not match:
        raise AssertionError(f"{joint_name} block not found in {CONFIG}")
    return match.group("body")


def param_value(block: str, param_name: str) -> str:
    match = re.search(
        rf'<param\s+name="{re.escape(param_name)}">(?P<value>[^<]+)</param>',
        block,
    )
    if not match:
        raise AssertionError(f"{param_name} not found in joint block")
    return match.group("value").strip()


def main() -> int:
    text = CONFIG.read_text(encoding="utf-8")
    if hardware_param_value(text, "ignore_velocity_commands") != "true":
        print(
            "Expected full_can hardware to ignore velocity commands so DM MIT v_des "
            "does not amplify Servo/controller velocity spikes on the real arm."
        )
        return 1

    joint2_direction = float(param_value(joint_block(text, "Joint2"), "joint_direction"))
    if joint2_direction != -1.0:
        print(
            "Expected full_can Joint2 joint_direction to stay -1.0. A +1.0 "
            "mapping made RViz fold the real-arm feedback into Link2/Link5 collision."
        )
        print(f"Actual Joint2 joint_direction: {joint2_direction}")
        return 1

    joint1_direction = float(param_value(joint_block(text, "Joint1"), "joint_direction"))
    if joint1_direction != -1.0:
        print(
            "Expected full_can Joint1 joint_direction to stay -1.0. The old lower-controller "
            "mapping and real-arm observation both show positive raw J1 feedback renders mirrored "
            "in RViz when passed through as +1.0."
        )
        print(f"Actual Joint1 joint_direction: {joint1_direction}")
        return 1

    expected_joint_directions = {
        "Joint4": -1.0,
        "Joint5": -1.0,
        "Joint7": -1.0,
    }
    for joint_name, expected_direction in expected_joint_directions.items():
        actual_direction = float(param_value(joint_block(text, joint_name), "joint_direction"))
        if actual_direction != expected_direction:
            print(
                f"Expected full_can {joint_name} joint_direction to stay {expected_direction}. "
                "The old lower-controller mapping used this sign for both feedback and command; "
                "leaving it positive lets RViz follow the planned wrist motion while the real wrist "
                "moves in the opposite direction."
            )
            print(f"Actual {joint_name} joint_direction: {actual_direction}")
            return 1

    expected_mit_gains = {
        "Joint1": (80.0, 5.0),
        "Joint2": (100.0, 5.0),
        "Joint3": (350.0, 5.0),
        "Joint4": (40.0, 2.0),
        "Joint5": (70.0, 5.0),
        "Joint6": (20.0, 2.0),
        "Joint7": (20.0, 2.0),
    }
    for joint_name, (expected_kp, expected_kd) in expected_mit_gains.items():
        block = joint_block(text, joint_name)
        actual_kp = float(param_value(block, "mit_kp"))
        actual_kd = float(param_value(block, "mit_kd"))
        if actual_kp != expected_kp or actual_kd != expected_kd:
            print(
                f"Expected {joint_name} MIT gains to match the old stable "
                f"lower-controller values: kp={expected_kp}, kd={expected_kd}."
            )
            print(f"Actual {joint_name}: kp={actual_kp}, kd={actual_kd}")
            return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
