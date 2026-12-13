#!/usr/bin/env python3
"""
FIKA Robot Project — Read-Only Dual-Robot Joint & Gripper State Mirror

Connects to physical UR controllers over:
1. Real-time telemetry stream (port 30003) for arm joint positions.
2. Robotiq URCap daemon (port 63352) for live gripper finger positions.

Guaranteed read-only:
- Never sends motion commands, URScript, play, power, or trajectories.
- Streams live measured joint and gripper positions directly to `/joint_states`
  driving `robot_state_publisher` and RViz.
- Robot A: UR10e (kettle, 192.168.50.101)
- Robot B: UR10 (mug, 192.168.50.102)
"""

import socket
import struct
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class URRealTimeReader:
    """Reads live physical joint positions from UR port 30003 in pure read-only mode."""

    def __init__(self, host: str, default_q: list[float], timeout: float = 0.5):
        self.host = host
        self.timeout = timeout
        self.last_q = list(default_q)
        self.connected = False
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def _worker(self):
        while self._running:
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(self.timeout)
                sock.connect((self.host, 30003))
                self.connected = True

                while self._running:
                    raw_len = self._recv_exact(sock, 4)
                    if not raw_len:
                        break
                    msg_len = struct.unpack(">i", raw_len)[0]
                    if msg_len < 300:
                        break

                    payload = self._recv_exact(sock, msg_len - 4)
                    if not payload:
                        break

                    # q_actual is at payload offset 248 (bytes 252..300 of total message)
                    q_actual = struct.unpack(">6d", payload[248:296])
                    with self._lock:
                        self.last_q = list(q_actual)

            except Exception:
                self.connected = False
            finally:
                self.connected = False
                if sock:
                    try:
                        sock.close()
                    except Exception:
                        pass
            time.sleep(0.5)

    def _recv_exact(self, sock: socket.socket, n: int) -> bytes:
        data = bytearray()
        while len(data) < n and self._running:
            try:
                chunk = sock.recv(min(4096, n - len(data)))
                if not chunk:
                    return b""
                data.extend(chunk)
            except Exception:
                return b""
        return bytes(data)

    def get_q(self) -> tuple[list[float], bool]:
        with self._lock:
            return list(self.last_q), self.connected

    def stop(self):
        self._running = False


class RobotiqLiveReader:
    """Reads live gripper status from Robotiq URCap daemon on port 63352."""

    def __init__(self, host: str, port: int = 63352, poll_interval: float = 0.1):
        self.host = host
        self.port = port
        self.poll_interval = poll_interval
        self.pos_rad = 0.0  # 0.0 rad (open) to 0.8 rad (closed)
        self.raw_pos = 0
        self.connected = False
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def _worker(self):
        while self._running:
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(1.0)
                sock.connect((self.host, self.port))
                self.connected = True

                while self._running:
                    sock.sendall(b"GET POS\n")
                    resp = sock.recv(128).decode("utf-8", errors="ignore").strip()
                    parts = resp.split()
                    if len(parts) == 2 and parts[0] == "POS":
                        try:
                            raw = int(parts[1])
                            # 2F-85: raw 0 (fully open) to 255 (fully closed = 0.8 rad)
                            rad = (raw / 255.0) * 0.8
                            with self._lock:
                                self.raw_pos = raw
                                self.pos_rad = rad
                        except ValueError:
                            pass
                    time.sleep(self.poll_interval)

            except Exception:
                self.connected = False
            finally:
                self.connected = False
                if sock:
                    try:
                        sock.close()
                    except Exception:
                        pass
            time.sleep(1.0)

    def get_pos(self) -> tuple[float, int, bool]:
        with self._lock:
            return self.pos_rad, self.raw_pos, self.connected

    def stop(self):
        self._running = False


class ReadOnlyJointMirror(Node):

    def __init__(self):
        super().__init__("read_only_joint_mirror")

        self.declare_parameter("robot_a_ip", "192.168.50.101")
        self.declare_parameter("robot_b_ip", "192.168.50.102")
        self.declare_parameter("rate_hz", 50.0)

        robot_a_ip = self.get_parameter("robot_a_ip").get_parameter_value().string_value
        robot_b_ip = self.get_parameter("robot_b_ip").get_parameter_value().string_value
        rate_hz = self.get_parameter("rate_hz").get_parameter_value().double_value

        # Default fallback home positions
        home_q = [0.0, -1.5707963, 0.0, 0.0, 0.0, 0.0]
        self.reader_a = URRealTimeReader(robot_a_ip, home_q)
        self.reader_b = URRealTimeReader(robot_b_ip, home_q)

        # Robotiq Gripper live readers
        self.gripper_a = RobotiqLiveReader(robot_a_ip, port=63352)
        self.gripper_b = RobotiqLiveReader(robot_b_ip, port=63352)

        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.timer = self.create_timer(1.0 / rate_hz, self.timer_cb)

        self.get_logger().info(
            f"FIKA Read-Only Mirror running. Robot A: {robot_a_ip}, Robot B: {robot_b_ip}."
        )
        self.get_logger().info("ARM & GRIPPER TELEMETRY: Live streaming arm joints (port 30003) & gripper fingers (port 63352).")
        self.get_logger().info("SAFETY GUARANTEE: Pure read-only telemetry. Zero motion command authority.")

    def timer_cb(self):
        q_a, conn_a = self.reader_a.get_q()
        q_b, conn_b = self.reader_b.get_q()

        g_a, raw_a, g_conn_a = self.gripper_a.get_pos()
        g_b, raw_b, g_conn_b = self.gripper_b.get_pos()

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [
            # Robot B (UR10)
            "ur10_shoulder_pan_joint",
            "ur10_shoulder_lift_joint",
            "ur10_elbow_joint",
            "ur10_wrist_1_joint",
            "ur10_wrist_2_joint",
            "ur10_wrist_3_joint",
            "ur10_robotiq_85_left_knuckle_joint",
            "ur10_robotiq_85_right_knuckle_joint",
            "ur10_robotiq_85_left_inner_knuckle_joint",
            "ur10_robotiq_85_right_inner_knuckle_joint",
            "ur10_robotiq_85_left_finger_tip_joint",
            "ur10_robotiq_85_right_finger_tip_joint",
            # Robot A (UR10e)
            "ur10e_shoulder_pan_joint",
            "ur10e_shoulder_lift_joint",
            "ur10e_elbow_joint",
            "ur10e_wrist_1_joint",
            "ur10e_wrist_2_joint",
            "ur10e_wrist_3_joint",
            "ur10e_robotiq_85_left_knuckle_joint",
            "ur10e_robotiq_85_right_knuckle_joint",
            "ur10e_robotiq_85_left_inner_knuckle_joint",
            "ur10e_robotiq_85_right_inner_knuckle_joint",
            "ur10e_robotiq_85_left_finger_tip_joint",
            "ur10e_robotiq_85_right_finger_tip_joint",
        ]
        msg.position = [
            # UR10 arm joints
            q_b[0], q_b[1], q_b[2], q_b[3], q_b[4], q_b[5],
            # UR10 Robotiq gripper mimic joints
            g_b, -g_b, g_b, -g_b, -g_b, g_b,
            # UR10e arm joints
            q_a[0], q_a[1], q_a[2], q_a[3], q_a[4], q_a[5],
            # UR10e Robotiq gripper mimic joints
            g_a, -g_a, g_a, -g_a, -g_a, g_a,
        ]
        self.pub.publish(msg)

    def destroy_node(self):
        self.reader_a.stop()
        self.reader_b.stop()
        self.gripper_a.stop()
        self.gripper_b.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ReadOnlyJointMirror()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
