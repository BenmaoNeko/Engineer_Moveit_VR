#!/usr/bin/env python3
"""
Pico 4 Controller 6DOF Pose Receiver
接收从 Pico 4 OpenXR Demo 通过 UDP 发送的手柄和头部位姿数据

UDP 数据格式 (逗号分隔):
  timestamp_us,
  left_valid, lx, ly, lz, lqx, lqy, lqz, lqw,
  right_valid, rx, ry, rz, rqx, rqy, rqz, rqw,
  hx, hy, hz, hqx, hqy, hqz, hqw

用法: python3 pico4_pose_receiver.py [--port 12345]
"""
import socket
import argparse
import time
import sys
import numpy as np

try:
    from scipy.spatial.transform import Rotation
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False
    print("[WARN] scipy not installed, quaternion->euler conversion disabled")
    print("       Install with: pip install scipy")


def parse_pose_packet(data: bytes):
    """解析 UDP 数据包"""
    fields = data.decode('ascii').strip().split(',')
    if len(fields) < 24:
        return None

    idx = 0
    timestamp_us = int(fields[idx]); idx += 1

    left_valid = int(fields[idx]); idx += 1
    left_pos = np.array([float(fields[idx+i]) for i in range(3)]); idx += 3
    left_quat = np.array([float(fields[idx+i]) for i in range(4)]); idx += 4  # x,y,z,w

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
    # 新格式向后兼容：前 24 个字段仍是旧 pose 格式，后面追加 seq + 左/右手柄完整输入状态。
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


def quat_to_euler(quat_xyzw):
    """四元数(x,y,z,w) -> 欧拉角 (degrees)"""
    if not HAS_SCIPY:
        return np.zeros(3)
    # scipy expects [x,y,z,w]
    return Rotation.from_quat(quat_xyzw).as_euler('xyz', degrees=True)


def main():
    parser = argparse.ArgumentParser(description='Pico 4 Pose Receiver')
    parser.add_argument('--port', type=int, default=12345, help='UDP port (default: 12345)')
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(1.0)

    print(f"=" * 60)
    print(f"  Pico 4 Controller Pose Receiver")
    print(f"  Listening on UDP port {args.port}")
    print(f"  Waiting for data from Pico 4...")
    print(f"=" * 60)

    frame_count = 0
    start_time = None
    last_print = 0

    try:
        while True:
            try:
                data, addr = sock.recvfrom(1024)
            except socket.timeout:
                continue

            if start_time is None:
                start_time = time.time()
                print(f"\n  Connected! Receiving from {addr[0]}:{addr[1]}\n")

            pose = parse_pose_packet(data)
            if pose is None:
                continue

            frame_count += 1
            now = time.time()

            # 每 0.1 秒打印一次（约 10Hz 显示）
            if now - last_print >= 0.1:
                last_print = now
                elapsed = now - start_time
                fps = frame_count / elapsed if elapsed > 0 else 0

                # 清屏效果
                sys.stdout.write('\033[2J\033[H')

                print(f"{'='*60}")
                seq_text = f" | Seq: {pose['seq']}" if pose.get('seq') is not None else ""
                print(f"  Pico 4 Pose Receiver | FPS: {fps:.1f} | Frames: {frame_count}{seq_text}")
                print(f"{'='*60}")

                # 左手柄
                L = pose['left']
                if L['valid']:
                    le = quat_to_euler(L['quat'])
                    LB = pose['buttons']['left']
                    print(f"\n  🎮 Left Controller  [ACTIVE]")
                    print(f"     Position:  x={L['pos'][0]:+.4f}  y={L['pos'][1]:+.4f}  z={L['pos'][2]:+.4f} m")
                    print(f"     Quaternion: x={L['quat'][0]:+.4f} y={L['quat'][1]:+.4f} z={L['quat'][2]:+.4f} w={L['quat'][3]:+.4f}")
                    if HAS_SCIPY:
                        print(f"     Euler(xyz): roll={le[0]:+.1f}° pitch={le[1]:+.1f}° yaw={le[2]:+.1f}°")
                    print(f"     Input: trig={LB['trigger_value']:.2f} grip={LB['squeeze_value']:.2f} "
                          f"stick=({LB['thumbstick_x']:+.2f},{LB['thumbstick_y']:+.2f}) "
                          f"X={int(LB['x_click'])} Y={int(LB['y_click'])}")
                else:
                    print(f"\n  🎮 Left Controller  [INACTIVE]")

                # 右手柄
                R = pose['right']
                if R['valid']:
                    re = quat_to_euler(R['quat'])
                    RB = pose['buttons']['right']
                    print(f"\n  🎮 Right Controller [ACTIVE]")
                    print(f"     Position:  x={R['pos'][0]:+.4f}  y={R['pos'][1]:+.4f}  z={R['pos'][2]:+.4f} m")
                    print(f"     Quaternion: x={R['quat'][0]:+.4f} y={R['quat'][1]:+.4f} z={R['quat'][2]:+.4f} w={R['quat'][3]:+.4f}")
                    if HAS_SCIPY:
                        print(f"     Euler(xyz): roll={re[0]:+.1f}° pitch={re[1]:+.1f}° yaw={re[2]:+.1f}°")
                    print(f"     Input: trig={RB['trigger_value']:.2f} grip={RB['squeeze_value']:.2f} "
                          f"stick=({RB['thumbstick_x']:+.2f},{RB['thumbstick_y']:+.2f}) "
                          f"A={int(RB['a_click'])} B={int(RB['b_click'])}")
                else:
                    print(f"\n  🎮 Right Controller [INACTIVE]")

                # 头部
                H = pose['head']
                he = quat_to_euler(H['quat'])
                print(f"\n  🥽 Head (HMD)")
                print(f"     Position:  x={H['pos'][0]:+.4f}  y={H['pos'][1]:+.4f}  z={H['pos'][2]:+.4f} m")
                if HAS_SCIPY:
                    print(f"     Euler(xyz): roll={he[0]:+.1f}° pitch={he[1]:+.1f}° yaw={he[2]:+.1f}°")

                print(f"\n  {'─'*56}")
                print(f"  Press Ctrl+C to stop")
                sys.stdout.flush()

    except KeyboardInterrupt:
        print(f"\n\nStopped. Total frames received: {frame_count}")
    finally:
        sock.close()


if __name__ == '__main__':
    main()
