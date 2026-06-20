#!/usr/bin/env python3
"""
Pico 4 Controller 6DOF Pose → ROS 2 Publisher + Foxglove 可视化

接收 Pico 4 UDP 位姿数据，发布为 ROS 2 Topic：
  - /pico4/left_controller   (geometry_msgs/PoseStamped)
  - /pico4/right_controller  (geometry_msgs/PoseStamped)
  - /pico4/head              (geometry_msgs/PoseStamped)
  - /tf                      (tf2 坐标变换)

Foxglove 3D 面板中可直接可视化。

用法:
  1. 启动 foxglove_bridge:  ros2 launch foxglove_bridge foxglove_bridge_launch.xml
  2. 运行本脚本:            python3 pico4_pose_ros2.py
  3. 在 Foxglove Studio 中打开 ws://localhost:8765 并添加 3D 面板
"""
import socket
import threading
import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from sensor_msgs.msg import Joy
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster
from builtin_interfaces.msg import Time


# =============================================
# OpenXR → ROS 坐标系转换
# OpenXR: +X=右, +Y=上, +Z=后 (朝向用户)
# ROS:    +X=前, +Y=左, +Z=上
# =============================================
_R_openxr_to_ros = np.array([
    [ 0,  0, -1],   # ros_x = -openxr_z
    [-1,  0,  0],   # ros_y = -openxr_x
    [ 0,  1,  0],   # ros_z =  openxr_y
])
_R_frame = Rotation.from_matrix(_R_openxr_to_ros)


def openxr_to_ros(pos, quat_xyzw):
    """将 OpenXR 坐标系的位姿转换到 ROS 坐标系

    Args:
        pos: np.array [x, y, z] in OpenXR frame
        quat_xyzw: np.array [qx, qy, qz, qw] in OpenXR frame
    Returns:
        ros_pos: np.array [x, y, z] in ROS frame
        ros_quat: np.array [qx, qy, qz, qw] in ROS frame
    """
    ros_pos = _R_openxr_to_ros @ pos
    r_obj = Rotation.from_quat(quat_xyzw)  # scipy uses [x,y,z,w]
    ros_quat = (_R_frame * r_obj).as_quat()  # [x,y,z,w]
    return ros_pos, ros_quat


class Pico4PoseNode(Node):
    def __init__(self):
        super().__init__('pico4_pose_node')

        # 参数
        self.declare_parameter('udp_port', 12345)
        self.udp_port = self.get_parameter('udp_port').value

        # Publishers
        self.pub_left = self.create_publisher(PoseStamped, '/pico4/left_controller', 10)
        self.pub_right = self.create_publisher(PoseStamped, '/pico4/right_controller', 10)
        self.pub_head = self.create_publisher(PoseStamped, '/pico4/head', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/pico4/markers', 10)
        self.pub_left_joy = self.create_publisher(Joy, '/pico4/left_joy', 10)
        self.pub_right_joy = self.create_publisher(Joy, '/pico4/right_joy', 10)

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # UDP socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', self.udp_port))
        self.sock.settimeout(0.1)

        self.get_logger().info(f'Pico 4 Pose Node started, listening on UDP port {self.udp_port}')
        self.get_logger().info('Topics: /pico4/left_controller, /pico4/right_controller, /pico4/head')
        self.get_logger().info('TF frames: pico4_world → left_controller, right_controller, head')

        # 帧计数
        self.frame_count = 0

        # 启动 UDP 接收线程
        self.running = True
        self.udp_thread = threading.Thread(target=self._udp_loop, daemon=True)
        self.udp_thread.start()

        # 定时打印状态
        self.create_timer(2.0, self._status_callback)

    def _status_callback(self):
        self.get_logger().info(f'Frames received: {self.frame_count}')

    def _udp_loop(self):
        """UDP 接收循环（独立线程）"""
        while self.running:
            try:
                data, addr = self.sock.recvfrom(1024)
            except socket.timeout:
                continue
            except Exception as e:
                self.get_logger().error(f'UDP error: {e}')
                continue

            pose = self._parse_packet(data)
            if pose is None:
                continue

            self.frame_count += 1
            stamp = self.get_clock().now().to_msg()

            # OpenXR → ROS 坐标系转换
            if pose['left']['valid']:
                pose['left']['pos'], pose['left']['quat'] = openxr_to_ros(
                    pose['left']['pos'], pose['left']['quat'])
            if pose['right']['valid']:
                pose['right']['pos'], pose['right']['quat'] = openxr_to_ros(
                    pose['right']['pos'], pose['right']['quat'])
            pose['head']['pos'], pose['head']['quat'] = openxr_to_ros(
                pose['head']['pos'], pose['head']['quat'])

            # 发布 PoseStamped
            if pose['left']['valid']:
                self._publish_pose(self.pub_left, 'pico4_world', stamp,
                                   pose['left']['pos'], pose['left']['quat'])
                self._broadcast_tf(stamp, 'pico4_world', 'left_controller',
                                   pose['left']['pos'], pose['left']['quat'])
                self._publish_joy(self.pub_left_joy, stamp, 'left_controller',
                                  pose['buttons']['left'])

            if pose['right']['valid']:
                self._publish_pose(self.pub_right, 'pico4_world', stamp,
                                   pose['right']['pos'], pose['right']['quat'])
                self._broadcast_tf(stamp, 'pico4_world', 'right_controller',
                                   pose['right']['pos'], pose['right']['quat'])
                self._publish_joy(self.pub_right_joy, stamp, 'right_controller',
                                  pose['buttons']['right'])

            self._publish_pose(self.pub_head, 'pico4_world', stamp,
                               pose['head']['pos'], pose['head']['quat'])
            self._broadcast_tf(stamp, 'pico4_world', 'head',
                               pose['head']['pos'], pose['head']['quat'])

            # 发布可视化 Markers
            self._publish_markers(stamp, pose)

    def _parse_packet(self, data: bytes):
        """解析 UDP 数据包"""
        try:
            fields = data.decode('ascii').strip().split(',')
            if len(fields) < 24:
                return None

            idx = 0
            timestamp_us = int(fields[idx]); idx += 1

            left_valid = int(fields[idx]); idx += 1
            left_pos = np.array([float(fields[idx+i]) for i in range(3)]); idx += 3
            left_quat = np.array([float(fields[idx+i]) for i in range(4)]); idx += 4

            right_valid = int(fields[idx]); idx += 1
            right_pos = np.array([float(fields[idx+i]) for i in range(3)]); idx += 3
            right_quat = np.array([float(fields[idx+i]) for i in range(4)]); idx += 4

            head_pos = np.array([float(fields[idx+i]) for i in range(3)]); idx += 3
            head_quat = np.array([float(fields[idx+i]) for i in range(4)]); idx += 4

            def default_controller():
                return {
                    'trigger_value': 0.0,
                    'trigger_click': False,
                    'trigger_touch': False,
                    'squeeze_value': 0.0,
                    'squeeze_click': False,
                    'thumbstick_x': 0.0,
                    'thumbstick_y': 0.0,
                    'thumbstick_click': False,
                    'thumbstick_touch': False,
                    'menu_click': False,
                    'a_click': False,
                    'b_click': False,
                    'x_click': False,
                    'y_click': False,
                    'a_touch': False,
                    'b_touch': False,
                    'x_touch': False,
                    'y_touch': False,
                }

            def parse_controller(start_idx):
                c = default_controller()
                c['trigger_value'] = float(fields[start_idx]); start_idx += 1
                c['trigger_click'] = bool(int(fields[start_idx])); start_idx += 1
                c['trigger_touch'] = bool(int(fields[start_idx])); start_idx += 1
                c['squeeze_value'] = float(fields[start_idx]); start_idx += 1
                c['squeeze_click'] = bool(int(fields[start_idx])); start_idx += 1
                c['thumbstick_x'] = float(fields[start_idx]); start_idx += 1
                c['thumbstick_y'] = float(fields[start_idx]); start_idx += 1
                c['thumbstick_click'] = bool(int(fields[start_idx])); start_idx += 1
                c['thumbstick_touch'] = bool(int(fields[start_idx])); start_idx += 1
                c['menu_click'] = bool(int(fields[start_idx])); start_idx += 1
                c['a_click'] = bool(int(fields[start_idx])); start_idx += 1
                c['b_click'] = bool(int(fields[start_idx])); start_idx += 1
                c['x_click'] = bool(int(fields[start_idx])); start_idx += 1
                c['y_click'] = bool(int(fields[start_idx])); start_idx += 1
                c['a_touch'] = bool(int(fields[start_idx])); start_idx += 1
                c['b_touch'] = bool(int(fields[start_idx])); start_idx += 1
                c['x_touch'] = bool(int(fields[start_idx])); start_idx += 1
                c['y_touch'] = bool(int(fields[start_idx])); start_idx += 1
                return c, start_idx

            seq = None
            left_buttons = default_controller()
            right_buttons = default_controller()
            # 新格式向后兼容：前 24 个字段仍是旧 pose 格式，后面追加 seq + 左/右手柄输入状态。
            if len(fields) >= idx + 1 + 18 + 18:
                seq = int(fields[idx]); idx += 1
                left_buttons, idx = parse_controller(idx)
                right_buttons, idx = parse_controller(idx)

            return {
                'timestamp_us': timestamp_us,
                'seq': seq,
                'left': {'valid': bool(left_valid), 'pos': left_pos, 'quat': left_quat},
                'right': {'valid': bool(right_valid), 'pos': right_pos, 'quat': right_quat},
                'head': {'pos': head_pos, 'quat': head_quat},
                'buttons': {'left': left_buttons, 'right': right_buttons},
            }
        except (ValueError, IndexError):
            return None

    def _publish_pose(self, publisher, frame_id, stamp, pos, quat):
        """发布 PoseStamped 消息"""
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.pose.position.x = float(pos[0])
        msg.pose.position.y = float(pos[1])
        msg.pose.position.z = float(pos[2])
        msg.pose.orientation.x = float(quat[0])
        msg.pose.orientation.y = float(quat[1])
        msg.pose.orientation.z = float(quat[2])
        msg.pose.orientation.w = float(quat[3])
        publisher.publish(msg)

    def _publish_joy(self, publisher, stamp, frame_id, buttons):
        """发布手柄按键/扳机状态为 sensor_msgs/Joy。

        axes:
          [0]=thumbstick_x, [1]=thumbstick_y, [2]=trigger_value, [3]=squeeze_value
        buttons:
          [0]=trigger_click, [1]=trigger_touch, [2]=squeeze_click,
          [3]=thumbstick_click, [4]=thumbstick_touch, [5]=menu_click,
          [6]=A, [7]=B, [8]=X, [9]=Y,
          [10]=A_touch, [11]=B_touch, [12]=X_touch, [13]=Y_touch
        """
        msg = Joy()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.axes = [
            float(buttons['thumbstick_x']),
            float(buttons['thumbstick_y']),
            float(buttons['trigger_value']),
            float(buttons['squeeze_value']),
        ]
        msg.buttons = [
            int(buttons['trigger_click']),
            int(buttons['trigger_touch']),
            int(buttons['squeeze_click']),
            int(buttons['thumbstick_click']),
            int(buttons['thumbstick_touch']),
            int(buttons['menu_click']),
            int(buttons['a_click']),
            int(buttons['b_click']),
            int(buttons['x_click']),
            int(buttons['y_click']),
            int(buttons['a_touch']),
            int(buttons['b_touch']),
            int(buttons['x_touch']),
            int(buttons['y_touch']),
        ]
        publisher.publish(msg)

    def _broadcast_tf(self, stamp, parent_frame, child_frame, pos, quat):
        """广播 TF 变换"""
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = parent_frame
        t.child_frame_id = child_frame
        t.transform.translation.x = float(pos[0])
        t.transform.translation.y = float(pos[1])
        t.transform.translation.z = float(pos[2])
        t.transform.rotation.x = float(quat[0])
        t.transform.rotation.y = float(quat[1])
        t.transform.rotation.z = float(quat[2])
        t.transform.rotation.w = float(quat[3])
        self.tf_broadcaster.sendTransform(t)

    def _publish_markers(self, stamp, pose):
        """发布 3D 可视化 Markers（手柄用箭头+球体表示）"""
        markers = MarkerArray()

        # 左手柄 - 蓝色球体 + 坐标轴
        if pose['left']['valid']:
            m = self._make_controller_marker(
                stamp, 'left_controller', 0,
                pose['left']['pos'], pose['left']['quat'],
                r=0.2, g=0.5, b=1.0, label='L')
            markers.markers.append(m)

            # 左手柄方向箭头
            arrow = self._make_arrow_marker(
                stamp, 'left_controller', 1,
                r=0.2, g=0.5, b=1.0)
            markers.markers.append(arrow)

        # 右手柄 - 红色球体 + 坐标轴
        if pose['right']['valid']:
            m = self._make_controller_marker(
                stamp, 'right_controller', 2,
                pose['right']['pos'], pose['right']['quat'],
                r=1.0, g=0.3, b=0.2, label='R')
            markers.markers.append(m)

            arrow = self._make_arrow_marker(
                stamp, 'right_controller', 3,
                r=1.0, g=0.3, b=0.2)
            markers.markers.append(arrow)

        # 头部 - 绿色球体
        m_head = self._make_controller_marker(
            stamp, 'head', 4,
            pose['head']['pos'], pose['head']['quat'],
            r=0.2, g=1.0, b=0.3, label='Head', scale=0.08)
        markers.markers.append(m_head)

        arrow_head = self._make_arrow_marker(
            stamp, 'head', 5,
            r=0.2, g=1.0, b=0.3, length=0.15)
        markers.markers.append(arrow_head)

        self.pub_markers.publish(markers)

    def _make_controller_marker(self, stamp, frame_id, marker_id,
                                 pos, quat, r, g, b, label='', scale=0.05):
        """创建手柄球体 Marker"""
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = frame_id
        m.ns = 'pico4_controllers'
        m.id = marker_id
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        # 在 frame 的原点
        m.pose.orientation.w = 1.0
        m.scale.x = scale
        m.scale.y = scale
        m.scale.z = scale
        m.color.r = r
        m.color.g = g
        m.color.b = b
        m.color.a = 0.9
        m.lifetime.sec = 0
        m.lifetime.nanosec = 200_000_000  # 200ms
        return m

    def _make_arrow_marker(self, stamp, frame_id, marker_id,
                            r, g, b, length=0.1):
        """创建方向箭头 Marker（表示手柄指向）"""
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = frame_id
        m.ns = 'pico4_arrows'
        m.id = marker_id
        m.type = Marker.ARROW
        m.action = Marker.ADD
        # 箭头从原点指向 -Z（OpenXR 前方是 -Z）
        m.pose.orientation.w = 1.0
        m.scale.x = length      # 长度
        m.scale.y = 0.01        # 箭杆粗细
        m.scale.z = 0.02        # 箭头宽度
        m.color.r = r
        m.color.g = g
        m.color.b = b
        m.color.a = 0.8
        m.lifetime.sec = 0
        m.lifetime.nanosec = 200_000_000
        return m

    def destroy_node(self):
        self.running = False
        self.sock.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = Pico4PoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
