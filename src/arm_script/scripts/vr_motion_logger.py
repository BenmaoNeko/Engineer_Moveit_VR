#!/usr/bin/env python3
"""Record the VR teleoperation signal path for rotation-following diagnosis."""

import atexit
import csv
import json
import math
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence


JOINT_NAMES = [f"Joint{i}" for i in range(1, 8)]
WRIST_JOINTS = {"Joint5", "Joint6", "Joint7"}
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
STATUS_NAMES = {
    -1: "INVALID",
    0: "NO_WARNING",
    1: "DECELERATE_FOR_APPROACHING_SINGULARITY",
    2: "HALT_FOR_SINGULARITY",
    3: "DECELERATE_FOR_COLLISION",
    4: "HALT_FOR_COLLISION",
    5: "JOINT_BOUND",
    6: "DECELERATE_FOR_LEAVING_SINGULARITY",
}


def quaternion_to_rpy(x: float, y: float, z: float, w: float) -> tuple:
    """Convert a ROS xyzw quaternion to roll, pitch, yaw radians."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def unwrap_angle_series(values: Sequence[float]) -> List[float]:
    if not values:
        return []
    result = [values[0]]
    offset = 0.0
    previous = values[0]
    for value in values[1:]:
        delta = value - previous
        if delta > math.pi:
            offset -= 2.0 * math.pi
        elif delta < -math.pi:
            offset += 2.0 * math.pi
        result.append(value + offset)
        previous = value
    return result


def estimate_lag_seconds(
    command: Sequence[float], response: Sequence[float], dt: float, max_lag_s: float = 0.5
) -> Optional[float]:
    """Estimate positive response lag by maximizing normalized correlation."""
    count = min(len(command), len(response))
    if count < 3 or dt <= 0.0:
        return None

    max_lag = min(int(max_lag_s / dt), count - 2)
    best_lag = 0
    best_score = None
    for lag in range(max_lag + 1):
        a = command[: count - lag]
        b = response[lag:count]
        score = _correlation_score(a, b)
        if score is None:
            continue
        if best_score is None or score > best_score:
            best_score = score
            best_lag = lag
    return best_lag * dt if best_score is not None else None


def _correlation_score(a_values: Sequence[float], b_values: Sequence[float]) -> Optional[float]:
    if len(a_values) != len(b_values) or len(a_values) < 2:
        return None
    mean_a = sum(a_values) / len(a_values)
    mean_b = sum(b_values) / len(b_values)
    centered_a = [value - mean_a for value in a_values]
    centered_b = [value - mean_b for value in b_values]
    norm_a = math.sqrt(sum(value * value for value in centered_a))
    norm_b = math.sqrt(sum(value * value for value in centered_b))
    if norm_a < 1e-9 or norm_b < 1e-9:
        return None
    return sum(a * b for a, b in zip(centered_a, centered_b)) / (norm_a * norm_b)


def max_abs(values: Iterable[Optional[float]]) -> float:
    usable = [abs(value) for value in values if value is not None and math.isfinite(value)]
    return max(usable) if usable else 0.0


@dataclass
class SampleBuffer:
    rows: List[Dict[str, Optional[float]]] = field(default_factory=list)

    def append(self, row: Dict[str, Optional[float]]) -> None:
        self.rows.append(row)

    def summary(self, sample_hz: float, events: List[Dict[str, str]]) -> Dict[str, object]:
        dt = 1.0 / sample_hz if sample_hz > 0.0 else 0.0
        wrist_velocity_sum = 0.0
        all_joint_velocity_sum = 0.0
        for row in self.rows:
            for joint in JOINT_NAMES:
                velocity = row.get(f"traj_{joint}_velocity")
                if velocity is None:
                    continue
                abs_velocity = abs(velocity)
                all_joint_velocity_sum += abs_velocity
                if joint in WRIST_JOINTS:
                    wrist_velocity_sum += abs_velocity

        command_roll = [row.get("twist_angular_x") or 0.0 for row in self.rows]
        response_roll = unwrap_angle_series([row.get("ee_roll") or 0.0 for row in self.rows])
        command_pitch = [row.get("twist_angular_y") or 0.0 for row in self.rows]
        response_pitch = unwrap_angle_series([row.get("ee_pitch") or 0.0 for row in self.rows])
        command_yaw = [row.get("twist_angular_z") or 0.0 for row in self.rows]
        response_yaw = unwrap_angle_series([row.get("ee_yaw") or 0.0 for row in self.rows])

        warning_counts: Dict[str, int] = {}
        for row in self.rows:
            status_code = row.get("servo_status")
            if status_code is None or int(status_code) == 0:
                continue
            name = STATUS_NAMES.get(int(status_code), f"UNKNOWN_{int(status_code)}")
            warning_counts[name] = warning_counts.get(name, 0) + 1

        return {
            "sample_count": len(self.rows),
            "event_count": len(events),
            "duration_s": (len(self.rows) - 1) * dt if len(self.rows) > 1 else 0.0,
            "vr_rpy_peak_rad": {
                "roll": max_abs(row.get("vr_roll") for row in self.rows),
                "pitch": max_abs(row.get("vr_pitch") for row in self.rows),
                "yaw": max_abs(row.get("vr_yaw") for row in self.rows),
            },
            "twist_angular_peak_unitless": {
                "x": max_abs(row.get("twist_angular_x") for row in self.rows),
                "y": max_abs(row.get("twist_angular_y") for row in self.rows),
                "z": max_abs(row.get("twist_angular_z") for row in self.rows),
            },
            "ee_rpy_peak_rad": {
                "roll": max_abs(response_roll),
                "pitch": max_abs(response_pitch),
                "yaw": max_abs(response_yaw),
            },
            "estimated_lag_s": {
                "roll": estimate_lag_seconds(command_roll, response_roll, dt),
                "pitch": estimate_lag_seconds(command_pitch, response_pitch, dt),
                "yaw": estimate_lag_seconds(command_yaw, response_yaw, dt),
            },
            "wrist_joint_velocity_share": (
                wrist_velocity_sum / all_joint_velocity_sum if all_joint_velocity_sum > 1e-9 else None
            ),
            "servo_warning_counts": warning_counts,
            "diagnostic_hints": build_diagnostic_hints(self.rows, warning_counts),
        }


def build_diagnostic_hints(rows: List[Dict[str, Optional[float]]], warning_counts: Dict[str, int]) -> List[str]:
    hints = []
    vr_peak = max(
        max_abs(row.get("vr_roll") for row in rows),
        max_abs(row.get("vr_pitch") for row in rows),
        max_abs(row.get("vr_yaw") for row in rows),
    )
    twist_peak = max(
        max_abs(row.get("twist_angular_x") for row in rows),
        max_abs(row.get("twist_angular_y") for row in rows),
        max_abs(row.get("twist_angular_z") for row in rows),
    )
    ee_peak = max(
        max_abs(row.get("ee_roll") for row in rows),
        max_abs(row.get("ee_pitch") for row in rows),
        max_abs(row.get("ee_yaw") for row in rows),
    )
    if vr_peak > 0.15 and twist_peak < 0.05:
        hints.append("VR handle rotation is visible, but angular twist is weak; inspect vr_servo_node quaternion delta and frame alignment.")
    if twist_peak > 0.10 and ee_peak < 0.05:
        hints.append("Angular twist reaches Servo, but end-effector rotation is weak; inspect IK, singularity scaling, and joint limits.")
    if any("SINGULARITY" in name or "JOINT_BOUND" in name for name in warning_counts):
        hints.append("Servo reported singularity or joint-bound warnings; prioritize robot posture and Servo thresholds before changing VR input.")
    return hints


def _ros_main() -> None:
    import rclpy
    from control_msgs.msg import JointJog
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import JointState, Joy
    from std_msgs.msg import Int8
    from std_msgs.msg import Float64MultiArray
    from tf2_ros import Buffer, TransformException, TransformListener
    from trajectory_msgs.msg import JointTrajectory

    class VrMotionLogger(Node):
        def __init__(self) -> None:
            super().__init__("vr_motion_logger")
            self.declare_parameter("output_dir", "logs/vr_motion")
            self.declare_parameter("sample_hz", 50.0)
            self.declare_parameter("base_frame", "base_link")
            self.declare_parameter("ee_frame", "planning_tip_link")
            self.declare_parameter("servo_status_topic", "/moveit_servo/status")
            self.declare_parameter("extra_servo_status_topic", "/vr_servo_node/status")
            self.declare_parameter("control_debug_topic", "/vr_servo_node/control_debug")
            self.declare_parameter("hardware_debug_topic", "/arm_full_dm_can/debug")
            self.declare_parameter("trajectory_timeout_s", 0.25)

            self.sample_hz = float(self.get_parameter("sample_hz").value)
            self.base_frame = str(self.get_parameter("base_frame").value)
            self.ee_frame = str(self.get_parameter("ee_frame").value)
            self.trajectory_timeout_s = float(self.get_parameter("trajectory_timeout_s").value)

            root = Path(str(self.get_parameter("output_dir").value))
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.output_dir = root / timestamp
            self.output_dir.mkdir(parents=True, exist_ok=True)

            self.samples = SampleBuffer()
            self.events: List[Dict[str, str]] = []
            self.started_at = self.get_clock().now()
            self.finalized = False

            self.latest_pose = None
            self.latest_joy = None
            self.latest_twist = None
            self.latest_joint_jog = None
            self.latest_trajectory = None
            self.latest_trajectory_time = None
            self.latest_joint_state = None
            self.latest_status = None
            self.latest_status_source = None
            self.latest_control_debug = None
            self.latest_hardware_debug = None
            self.last_trigger_active = None
            self.last_status = None
            self.last_tf_ok = None
            self.last_traj_missing = None
            self.previous_wrist_velocities = None

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

            self._topic_subscriptions = [
                self.create_subscription(PoseStamped, "/pico4/right_controller", self._pose_cb, 20),
                self.create_subscription(Joy, "/pico4/right_joy", self._joy_cb, 20),
                self.create_subscription(TwistStamped, "/delta_twist_cmds", self._twist_cb, 20),
                self.create_subscription(JointJog, "/delta_joint_cmds", self._joint_jog_cb, 20),
                self.create_subscription(JointTrajectory, "/arm_controller/joint_trajectory", self._trajectory_cb, 20),
                self.create_subscription(JointState, "/joint_states", self._joint_state_cb, 20),
            ]
            control_debug_topic = str(self.get_parameter("control_debug_topic").value)
            if control_debug_topic:
                self._topic_subscriptions.append(
                    self.create_subscription(Float64MultiArray, control_debug_topic, self._control_debug_cb, 20)
                )
            hardware_debug_topic = str(self.get_parameter("hardware_debug_topic").value)
            if hardware_debug_topic:
                self._topic_subscriptions.append(
                    self.create_subscription(
                        Float64MultiArray,
                        hardware_debug_topic,
                        self._hardware_debug_cb,
                        QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE),
                    )
                )

            status_topic = str(self.get_parameter("servo_status_topic").value)
            extra_status_topic = str(self.get_parameter("extra_servo_status_topic").value)
            self._topic_subscriptions.append(
                self.create_subscription(Int8, status_topic, lambda msg: self._status_cb(msg, status_topic), 20)
            )
            if extra_status_topic and extra_status_topic != status_topic:
                self._topic_subscriptions.append(
                    self.create_subscription(
                        Int8, extra_status_topic, lambda msg: self._status_cb(msg, extra_status_topic), 20
                    )
                )

            period = 1.0 / self.sample_hz if self.sample_hz > 0.0 else 0.02
            self.timer = self.create_timer(period, self._sample)
            atexit.register(self.finalize)
            self.get_logger().info(f"VR motion logger writing to {self.output_dir}")

        def _pose_cb(self, msg) -> None:
            self.latest_pose = msg

        def _joy_cb(self, msg) -> None:
            self.latest_joy = msg
            trigger_value = msg.axes[2] if len(msg.axes) > 2 else 0.0
            trigger_active = trigger_value > 0.5
            if self.last_trigger_active is None:
                self.last_trigger_active = trigger_active
            elif trigger_active != self.last_trigger_active:
                self._event("trigger_changed", f"active={trigger_active} value={trigger_value:.3f}")
                self.last_trigger_active = trigger_active

        def _twist_cb(self, msg) -> None:
            self.latest_twist = msg
            angular_norm = math.sqrt(
                msg.twist.angular.x**2 + msg.twist.angular.y**2 + msg.twist.angular.z**2
            )
            if self.latest_joy is not None and len(self.latest_joy.axes) > 2 and self.latest_joy.axes[2] > 0.5:
                if angular_norm < 0.02:
                    self._event("angular_twist_near_zero", f"norm={angular_norm:.5f}")

        def _joint_jog_cb(self, msg) -> None:
            self.latest_joint_jog = msg

        def _trajectory_cb(self, msg) -> None:
            self.latest_trajectory = msg
            self.latest_trajectory_time = self.get_clock().now()
            wrist = self._trajectory_wrist_velocities(msg)
            if self.previous_wrist_velocities is not None and wrist:
                flips = [
                    name for name, value in wrist.items()
                    if abs(value) > 0.05 and self.previous_wrist_velocities.get(name, 0.0) * value < -0.0025
                ]
                if flips:
                    self._event("wrist_velocity_direction_flip", ",".join(flips))
            self.previous_wrist_velocities = wrist

        def _joint_state_cb(self, msg) -> None:
            self.latest_joint_state = msg

        def _control_debug_cb(self, msg) -> None:
            self.latest_control_debug = list(msg.data)

        def _hardware_debug_cb(self, msg) -> None:
            self.latest_hardware_debug = list(msg.data)

        def _status_cb(self, msg, source: str) -> None:
            self.latest_status = int(msg.data)
            self.latest_status_source = source
            if self.last_status is None:
                self.last_status = self.latest_status
            elif self.latest_status != self.last_status:
                name = STATUS_NAMES.get(self.latest_status, f"UNKNOWN_{self.latest_status}")
                self._event("servo_status_changed", f"{source}:{self.latest_status}:{name}")
                self.last_status = self.latest_status

        def _sample(self) -> None:
            now = self.get_clock().now()
            row = self._base_row(now)
            self._fill_pose(row)
            self._fill_joy(row)
            self._fill_twist(row)
            self._fill_joint_jog(row)
            self._fill_trajectory(row, now)
            self._fill_joint_state(row)
            self._fill_control_debug(row)
            self._fill_hardware_debug(row)
            self._fill_status(row)
            self._fill_tf(row)
            self.samples.append(row)

        def _base_row(self, now) -> Dict[str, Optional[float]]:
            return {
                "time_s": (now - self.started_at).nanoseconds / 1e9,
            }

        def _fill_pose(self, row) -> None:
            if self.latest_pose is None:
                return
            pose = self.latest_pose.pose
            row.update({
                "vr_x": pose.position.x,
                "vr_y": pose.position.y,
                "vr_z": pose.position.z,
            })
            roll, pitch, yaw = quaternion_to_rpy(
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
            )
            row.update({"vr_roll": roll, "vr_pitch": pitch, "vr_yaw": yaw})

        def _fill_joy(self, row) -> None:
            if self.latest_joy is None:
                return
            axes = list(self.latest_joy.axes)
            buttons = list(self.latest_joy.buttons)
            row.update({
                "trigger_value": axes[2] if len(axes) > 2 else None,
                "squeeze_value": axes[3] if len(axes) > 3 else None,
                "thumbstick_x": axes[0] if len(axes) > 0 else None,
                "thumbstick_y": axes[1] if len(axes) > 1 else None,
                "button_a": buttons[6] if len(buttons) > 6 else None,
                "button_b": buttons[7] if len(buttons) > 7 else None,
                "button_x": buttons[8] if len(buttons) > 8 else None,
                "button_y": buttons[9] if len(buttons) > 9 else None,
                "button_menu": buttons[5] if len(buttons) > 5 else None,
            })

        def _fill_twist(self, row) -> None:
            if self.latest_twist is None:
                return
            t = self.latest_twist.twist
            row.update({
                "twist_linear_x": t.linear.x,
                "twist_linear_y": t.linear.y,
                "twist_linear_z": t.linear.z,
                "twist_angular_x": t.angular.x,
                "twist_angular_y": t.angular.y,
                "twist_angular_z": t.angular.z,
            })

        def _fill_joint_jog(self, row) -> None:
            for joint in JOINT_NAMES:
                row[f"joint_jog_{joint}_velocity"] = None
            if self.latest_joint_jog is None:
                return
            for name, value in zip(self.latest_joint_jog.joint_names, self.latest_joint_jog.velocities):
                if name in JOINT_NAMES:
                    row[f"joint_jog_{name}_velocity"] = value

        def _fill_trajectory(self, row, now) -> None:
            for joint in JOINT_NAMES:
                row[f"traj_{joint}_position"] = None
                row[f"traj_{joint}_velocity"] = None
            if self.latest_trajectory is None or not self.latest_trajectory.points:
                self._track_trajectory_timeout(now, missing=True)
                return
            self._track_trajectory_timeout(now, missing=False)
            point = self.latest_trajectory.points[0]
            for index, name in enumerate(self.latest_trajectory.joint_names):
                if name not in JOINT_NAMES:
                    continue
                if index < len(point.positions):
                    row[f"traj_{name}_position"] = point.positions[index]
                if index < len(point.velocities):
                    row[f"traj_{name}_velocity"] = point.velocities[index]

        def _fill_joint_state(self, row) -> None:
            for joint in JOINT_NAMES:
                row[f"state_{joint}_position"] = None
                row[f"state_{joint}_velocity"] = None
            if self.latest_joint_state is None:
                return
            for index, name in enumerate(self.latest_joint_state.name):
                if name not in JOINT_NAMES:
                    continue
                if index < len(self.latest_joint_state.position):
                    row[f"state_{name}_position"] = self.latest_joint_state.position[index]
                if index < len(self.latest_joint_state.velocity):
                    row[f"state_{name}_velocity"] = self.latest_joint_state.velocity[index]

        def _fill_status(self, row) -> None:
            row["servo_status"] = self.latest_status
            row["servo_status_name"] = STATUS_NAMES.get(self.latest_status, "") if self.latest_status is not None else ""
            row["servo_status_source"] = self.latest_status_source or ""

        def _fill_control_debug(self, row) -> None:
            for field in CONTROL_DEBUG_FIELDS:
                row[field] = None
            if self.latest_control_debug is None:
                return
            for index, field in enumerate(CONTROL_DEBUG_FIELDS):
                if index < len(self.latest_control_debug):
                    row[field] = self.latest_control_debug[index]

        def _fill_hardware_debug(self, row) -> None:
            for field in HARDWARE_DEBUG_FIELDS:
                row[field] = None
            if self.latest_hardware_debug is None:
                return
            for index, field in enumerate(HARDWARE_DEBUG_FIELDS):
                if index < len(self.latest_hardware_debug):
                    row[field] = self.latest_hardware_debug[index]

        def _fill_tf(self, row) -> None:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame, self.ee_frame, Time(), timeout=Duration(seconds=0.01)
                )
            except TransformException as exc:
                if self.last_tf_ok is not False:
                    self._event("tf_lookup_failed", str(exc))
                    self.last_tf_ok = False
                return
            if self.last_tf_ok is False:
                self._event("tf_lookup_recovered", f"{self.base_frame}->{self.ee_frame}")
            self.last_tf_ok = True
            tr = transform.transform.translation
            q = transform.transform.rotation
            roll, pitch, yaw = quaternion_to_rpy(q.x, q.y, q.z, q.w)
            row.update({
                "ee_x": tr.x,
                "ee_y": tr.y,
                "ee_z": tr.z,
                "ee_roll": roll,
                "ee_pitch": pitch,
                "ee_yaw": yaw,
            })

        def _track_trajectory_timeout(self, now, missing: bool) -> None:
            if not missing and self.latest_trajectory_time is not None:
                age_s = (now - self.latest_trajectory_time).nanoseconds / 1e9
                missing = age_s > self.trajectory_timeout_s
            if self.last_traj_missing is None:
                self.last_traj_missing = missing
            elif missing != self.last_traj_missing:
                self._event("trajectory_output_missing" if missing else "trajectory_output_recovered", "")
                self.last_traj_missing = missing

        def _trajectory_wrist_velocities(self, msg) -> Dict[str, float]:
            if not msg.points:
                return {}
            point = msg.points[0]
            result = {}
            for index, name in enumerate(msg.joint_names):
                if name in WRIST_JOINTS and index < len(point.velocities):
                    result[name] = point.velocities[index]
            return result

        def _event(self, kind: str, detail: str) -> None:
            now = self.get_clock().now()
            self.events.append({
                "time_s": f"{(now - self.started_at).nanoseconds / 1e9:.6f}",
                "kind": kind,
                "detail": detail,
            })

        def finalize(self) -> None:
            if self.finalized:
                return
            self.finalized = True
            self._write_samples()
            self._write_events()
            summary = self.samples.summary(self.sample_hz, self.events)
            with (self.output_dir / "summary.json").open("w", encoding="utf-8") as handle:
                json.dump(summary, handle, indent=2, ensure_ascii=False)
            if rclpy.ok():
                self.get_logger().info(f"VR motion log finalized: {self.output_dir}")
            else:
                print(f"VR motion log finalized: {self.output_dir}")

        def _write_samples(self) -> None:
            fields = sample_fieldnames()
            with (self.output_dir / "samples.csv").open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
                writer.writeheader()
                for row in self.samples.rows:
                    writer.writerow({field: row.get(field) for field in fields})

        def _write_events(self) -> None:
            with (self.output_dir / "events.csv").open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=["time_s", "kind", "detail"])
                writer.writeheader()
                writer.writerows(self.events)

    rclpy.init()
    node = VrMotionLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.finalize()
        finally:
            try:
                node.destroy_node()
            except Exception:
                pass
            if rclpy.ok():
                rclpy.shutdown()


def sample_fieldnames() -> List[str]:
    fields = [
        "time_s",
        "vr_x",
        "vr_y",
        "vr_z",
        "vr_roll",
        "vr_pitch",
        "vr_yaw",
        "trigger_value",
        "squeeze_value",
        "thumbstick_x",
        "thumbstick_y",
        "button_a",
        "button_b",
        "button_x",
        "button_y",
        "button_menu",
        "twist_linear_x",
        "twist_linear_y",
        "twist_linear_z",
        "twist_angular_x",
        "twist_angular_y",
        "twist_angular_z",
    ]
    for prefix in ("joint_jog", "traj", "state"):
        for joint in JOINT_NAMES:
            if prefix == "traj":
                fields.extend([f"{prefix}_{joint}_position", f"{prefix}_{joint}_velocity"])
            elif prefix == "state":
                fields.extend([f"{prefix}_{joint}_position", f"{prefix}_{joint}_velocity"])
            else:
                fields.append(f"{prefix}_{joint}_velocity")
    fields.extend([
        *CONTROL_DEBUG_FIELDS,
        *HARDWARE_DEBUG_FIELDS,
        "ee_x",
        "ee_y",
        "ee_z",
        "ee_roll",
        "ee_pitch",
        "ee_yaw",
        "servo_status",
        "servo_status_name",
        "servo_status_source",
    ])
    return fields


if __name__ == "__main__":
    _ros_main()
