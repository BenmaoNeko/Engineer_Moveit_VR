#!/usr/bin/env python3
"""
Joint Monitor — 仿真验证 J5/J6 漂移行为的轻量监视器

订阅 /joint_states，按 1Hz throttle 打印：
  - 当前 J5/J6 角度 (rad / deg)
  - 距 ±1.57 限位的距离
  - 启动以来 J5/J6 的最大绝对值
  - 启动以来 J5/J6 的速度积分（绝对位置变化量），反映腕部被调用总量

同时订阅 /servo_node/status，统计非 0 状态计数（JOINT_BOUND 等）。

用法:
  ros2 run arm_script joint_monitor
"""

import math
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8


JOINT_LIMIT_RAD = 1.57


class JointMonitor(Node):

    def __init__(self):
        super().__init__("joint_monitor")

        self._sub_joint = self.create_subscription(
            JointState, "/joint_states", self._on_joint, 50)
        self._sub_status = self.create_subscription(
            Int8, "/servo_node/status", self._on_status, 10)

        self._last_pos = {"Joint5": None, "Joint6": None}
        self._abs_max = {"Joint5": 0.0, "Joint6": 0.0}
        self._travel = {"Joint5": 0.0, "Joint6": 0.0}
        self._status_counts: dict[int, int] = {}

        self._latest_q5: Optional[float] = None
        self._latest_q6: Optional[float] = None

        self._timer = self.create_timer(1.0, self._report)
        self.get_logger().info("JointMonitor started; reporting every 1s")

    def _on_joint(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name not in ("Joint5", "Joint6"):
                continue
            prev = self._last_pos[name]
            if prev is not None:
                self._travel[name] += abs(pos - prev)
            self._last_pos[name] = pos
            self._abs_max[name] = max(self._abs_max[name], abs(pos))
            if name == "Joint5":
                self._latest_q5 = pos
            else:
                self._latest_q6 = pos

    def _on_status(self, msg: Int8):
        s = int(msg.data)
        self._status_counts[s] = self._status_counts.get(s, 0) + 1

    def _report(self):
        if self._latest_q5 is None or self._latest_q6 is None:
            self.get_logger().info("waiting for /joint_states ...")
            return

        q5, q6 = self._latest_q5, self._latest_q6
        margin5 = JOINT_LIMIT_RAD - abs(q5)
        margin6 = JOINT_LIMIT_RAD - abs(q6)

        status_summary = ", ".join(
            f"s{k}={v}" for k, v in sorted(self._status_counts.items()))
        if not status_summary:
            status_summary = "no servo status yet"

        self.get_logger().info(
            f"J5={q5:+.3f}rad ({math.degrees(q5):+6.1f}deg, margin={margin5:+.3f}) "
            f"J6={q6:+.3f}rad ({math.degrees(q6):+6.1f}deg, margin={margin6:+.3f}) | "
            f"|J5|max={self._abs_max['Joint5']:.3f} |J6|max={self._abs_max['Joint6']:.3f} "
            f"travel J5={self._travel['Joint5']:.3f} J6={self._travel['Joint6']:.3f} | "
            f"servo: {status_summary}"
        )


def main():
    rclpy.init()
    node = JointMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
