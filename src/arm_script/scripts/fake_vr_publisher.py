#!/usr/bin/env python3
"""
Fake VR Publisher — 仿真验证用的 VR 位姿/手柄发生器

模拟 pico4_pose_ros2.py 输出，但位姿来自预设运动而非真实 Pico。
用于在没有实际 VR 设备的情况下，验证 vr_servo_node 的位姿跟随、
冗余 IK 路径是否正常。

发布:
  /pico4/right_controller  (geometry_msgs/PoseStamped) @ 50Hz
  /pico4/right_joy         (sensor_msgs/Joy)            @ 50Hz

预设运动 (--motion):
  hold      静止于初始位姿，trigger 持续按下（基线测试）
  updown    沿 +Z 上下平移 ±A，验证文档 11.1 上下移动测试
  leftright 沿 +Y 左右平移 ±A
  forward   沿 +X 前后平移 ±A
  pitch     绕手腕 Y 轴 (pitch) ±A 摆动，验证文档 11.2 手腕 pitch
  roll      绕手腕 X 轴 (roll)  ±A 摆动，验证文档 11.3 手腕 roll
  yaw       绕手腕 Z 轴 (yaw)   ±A 摆动
  release   trigger 始终未按下（用于发空数据观察 idle 路径）

注意:
  本脚本发布的位姿已经是 ROS frame（X 前 Y 左 Z 上），与
  pico4_pose_ros2.py 完成 OpenXR→ROS 转换后输出的语义一致。
"""

import argparse
import math

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Joy
from scipy.spatial.transform import Rotation


MOTION_CHOICES = (
    "hold",
    "updown",
    "leftright",
    "forward",
    "pitch",
    "roll",
    "yaw",
    "release",
)


class FakeVrPublisher(Node):

    def __init__(self, motion: str, period_s: float, amplitude: float):
        super().__init__("fake_vr_publisher")
        self._motion = motion
        self._period = period_s
        self._amplitude = amplitude

        self._pose_pub = self.create_publisher(PoseStamped, "/pico4/right_controller", 10)
        self._joy_pub = self.create_publisher(Joy, "/pico4/right_joy", 10)

        # 50Hz，与真实 Pico4 接近
        self._timer = self.create_timer(0.02, self._tick)
        self._t0 = self.get_clock().now()

        self._base_pos = np.array([0.40, 0.00, 0.20])  # 任意 ROS frame 基础位姿
        self._base_quat_xyzw = np.array([0.0, 0.0, 0.0, 1.0])  # identity

        self.get_logger().info(
            f"FakeVrPublisher started: motion={motion} period={period_s}s amp={amplitude}"
        )

    def _phase(self) -> float:
        elapsed = (self.get_clock().now() - self._t0).nanoseconds * 1e-9
        return 2.0 * math.pi * elapsed / max(self._period, 1e-3)

    def _compute_pose(self):
        """根据 motion 类型计算当前位姿。返回 (pos, quat_xyzw)。"""
        phi = self._phase()
        s = math.sin(phi)
        a = self._amplitude

        pos = self._base_pos.copy()
        rot = Rotation.from_quat(self._base_quat_xyzw)

        if self._motion == "hold" or self._motion == "release":
            pass
        elif self._motion == "updown":
            pos[2] += a * s
        elif self._motion == "leftright":
            pos[1] += a * s
        elif self._motion == "forward":
            pos[0] += a * s
        elif self._motion == "pitch":
            rot = Rotation.from_euler("y", a * s) * rot
        elif self._motion == "roll":
            rot = Rotation.from_euler("x", a * s) * rot
        elif self._motion == "yaw":
            rot = Rotation.from_euler("z", a * s) * rot

        return pos, rot.as_quat()

    def _tick(self):
        stamp = self.get_clock().now().to_msg()

        pos, quat = self._compute_pose()
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = "pico4_world"
        pose_msg.pose.position.x = float(pos[0])
        pose_msg.pose.position.y = float(pos[1])
        pose_msg.pose.position.z = float(pos[2])
        pose_msg.pose.orientation.x = float(quat[0])
        pose_msg.pose.orientation.y = float(quat[1])
        pose_msg.pose.orientation.z = float(quat[2])
        pose_msg.pose.orientation.w = float(quat[3])
        self._pose_pub.publish(pose_msg)

        joy_msg = Joy()
        joy_msg.header.stamp = stamp
        joy_msg.header.frame_id = "right_controller"
        # 与 pico4_pose_ros2.py axes 顺序一致:
        #   axes[0] thumbstick_x
        #   axes[1] thumbstick_y
        #   axes[2] trigger
        #   axes[3] squeeze
        trigger_val = 0.0 if self._motion == "release" else 1.0
        joy_msg.axes = [0.0, 0.0, trigger_val, 0.0]
        # buttons: trigger_click, trigger_touch, squeeze_click, thumbstick_click,
        #          thumbstick_touch, menu_click, A, B, X, Y
        joy_msg.buttons = [int(trigger_val > 0.5), 0, 0, 0, 0, 0, 0, 0, 0, 0]
        self._joy_pub.publish(joy_msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--motion", choices=MOTION_CHOICES, default="hold",
                        help="预设运动模式")
    parser.add_argument("--period", type=float, default=4.0,
                        help="运动周期（秒）")
    parser.add_argument("--amplitude", type=float, default=0.10,
                        help="平移幅度（米）或旋转幅度（弧度）")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = FakeVrPublisher(args.motion, args.period, args.amplitude)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
