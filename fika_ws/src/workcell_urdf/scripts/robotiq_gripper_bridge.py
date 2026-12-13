#!/usr/bin/env python3
"""
Robotiq Gripper Bridge Node
Publishes Robotiq 2F-85 finger & mimic joint states to /joint_states
for real-hardware mode so RViz and MoveIt have complete TF transforms for the grippers.
Reads live gripper status from port 63352 (Robotiq URCap daemon).
Provides:
  - Standard MoveIt GripperCommand action servers:
      /ur10_robotiq_controller/gripper_cmd
      /ur10e_robotiq_controller/gripper_cmd
  - Command topics:
      /ur10_gripper/command, /ur10e_gripper/command (std_msgs/String: "open", "close", "activate")
  - Position topics:
      /ur10_gripper/set_position, /ur10e_gripper/set_position (std_msgs/Float64: 0.0=open to 0.8=closed)
"""

import socket
import threading
import time
from queue import Empty, Queue

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionServer
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String


class RobotiqLiveController:
    """Reads live gripper status and sends commands via Robotiq URCap daemon on port 63352."""

    def __init__(self, host: str, port: int = 63352, poll_interval: float = 0.02):
        self.host = host
        self.port = port
        self.poll_interval = poll_interval
        self.pos_rad = 0.0
        self.connected = False
        self.activated = False
        self._lock = threading.Lock()
        self._cmd_queue = Queue()
        self._running = True
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def _send_line(self, sock, line: str):
        try:
            sock.sendall((line.strip() + "\n").encode("utf-8"))
            sock.recv(128)  # Read back 'ack'
        except Exception:
            pass

    def _worker(self):
        while self._running:
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(2.0)
                sock.connect((self.host, self.port))
                self.connected = True

                # Check activation state
                sock.sendall(b"GET ACT\n")
                act_resp = sock.recv(128).decode("utf-8", errors="ignore").strip()
                if "ACT 1" in act_resp:
                    self.activated = True
                else:
                    # Auto-activate if not yet active
                    self._send_line(sock, "SET ACT 1")
                    self._send_line(sock, "SET GTO 1")
                    time.sleep(1.0)
                    self.activated = True

                while self._running:
                    # Process any pending command
                    try:
                        cmd = self._cmd_queue.get_nowait()
                        if cmd == "activate":
                            self._send_line(sock, "SET ACT 1")
                            self._send_line(sock, "SET GTO 1")
                            self.activated = True
                        elif isinstance(cmd, int):
                            if not self.activated:
                                self._send_line(sock, "SET ACT 1")
                                self._send_line(sock, "SET GTO 1")
                                self.activated = True
                            raw = max(0, min(255, cmd))
                            self._send_line(sock, "SET SPE 255")
                            self._send_line(sock, "SET FOR 150")
                            self._send_line(sock, f"SET POS {raw}")
                            self._send_line(sock, "SET GTO 1")
                    except Empty:
                        pass

                    # Poll current position
                    try:
                        sock.sendall(b"GET POS\n")
                        resp = sock.recv(128).decode("utf-8", errors="ignore").strip()
                        parts = resp.split()
                        if len(parts) == 2 and parts[0] == "POS":
                            raw = int(parts[1])
                            # 2F-85: raw 0 (fully open) to 255 (fully closed = 0.8 rad)
                            rad = (raw / 255.0) * 0.8
                            with self._lock:
                                self.pos_rad = rad
                    except Exception:
                        break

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

    def get_pos(self) -> float:
        with self._lock:
            return self.pos_rad

    def activate(self):
        self._cmd_queue.put("activate")

    def set_pos_raw(self, pos_raw: int):
        self._cmd_queue.put(int(pos_raw))

    def set_pos_rad(self, pos_rad: float):
        raw = int((pos_rad / 0.8) * 255.0)
        self.set_pos_raw(raw)

    def wait_for_pos(self, target_rad: float, tolerance: float = 0.05, timeout: float = 3.0) -> bool:
        start = time.time()
        last_pos = self.get_pos()
        stall_count = 0
        while time.time() - start < timeout:
            curr = self.get_pos()
            if abs(curr - target_rad) <= tolerance:
                return True
            if abs(curr - last_pos) < 0.005:
                stall_count += 1
                if stall_count > 10:  # ~0.5s stable => grasped/stalled
                    return True
            else:
                stall_count = 0
            last_pos = curr
            time.sleep(0.05)
        return True

    def stop(self):
        self._running = False


class RobotiqGripperBridge(Node):

    def __init__(self):
        super().__init__("robotiq_gripper_bridge")

        self.declare_parameter("ur10_ip", "192.168.50.102")
        self.declare_parameter("ur10e_ip", "192.168.50.101")
        self.declare_parameter("publish_rate", 100.0)

        ur10_ip = self.get_parameter("ur10_ip").value
        ur10e_ip = self.get_parameter("ur10e_ip").value
        rate = self.get_parameter("publish_rate").value

        self.gripper_ur10 = RobotiqLiveController(ur10_ip)
        self.gripper_ur10e = RobotiqLiveController(ur10e_ip)

        # Joint state publisher
        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.timer = self.create_timer(1.0 / rate, self._publish_callback)

        # MoveIt GripperCommand Action Servers
        self._as_ur10 = ActionServer(
            self,
            GripperCommand,
            "/ur10_robotiq_controller/gripper_cmd",
            execute_callback=self._execute_ur10_action,
        )
        self._as_ur10e = ActionServer(
            self,
            GripperCommand,
            "/ur10e_robotiq_controller/gripper_cmd",
            execute_callback=self._execute_ur10e_action,
        )

        # Gripper command subscriptions
        self.sub_ur10_cmd = self.create_subscription(
            String, "/ur10_gripper/command", self._ur10_cmd_cb, 10
        )
        self.sub_ur10e_cmd = self.create_subscription(
            String, "/ur10e_gripper/command", self._ur10e_cmd_cb, 10
        )
        self.sub_ur10_pos = self.create_subscription(
            Float64, "/ur10_gripper/set_position", self._ur10_pos_cb, 10
        )
        self.sub_ur10e_pos = self.create_subscription(
            Float64, "/ur10e_gripper/set_position", self._ur10e_pos_cb, 10
        )

        self.get_logger().info(
            f"Robotiq gripper bridge started at {rate} Hz. Monitoring UR10 ({ur10_ip}) and UR10e ({ur10e_ip})."
        )
        self.get_logger().info("Action servers active: /ur10_robotiq_controller/gripper_cmd, /ur10e_robotiq_controller/gripper_cmd")
        self.get_logger().info("Control topics: /ur10_gripper/command, /ur10e_gripper/command ('open', 'close', 'activate')")
        self.get_logger().info("Position topics: /ur10_gripper/set_position, /ur10e_gripper/set_position (0.0 - 0.8 rad)")

    def _execute_ur10_action(self, goal_handle):
        pos_rad = goal_handle.request.command.position
        self.get_logger().info(f"[UR10 Gripper Action] Executing target: {pos_rad:.3f} rad")
        self.gripper_ur10.set_pos_rad(pos_rad)
        self.gripper_ur10.wait_for_pos(pos_rad, timeout=2.5)
        goal_handle.succeed()
        res = GripperCommand.Result()
        res.position = self.gripper_ur10.get_pos()
        res.effort = 0.0
        res.stalled = False
        res.reached_goal = True
        return res

    def _execute_ur10e_action(self, goal_handle):
        pos_rad = goal_handle.request.command.position
        self.get_logger().info(f"[UR10e Gripper Action] Executing target: {pos_rad:.3f} rad")
        self.gripper_ur10e.set_pos_rad(pos_rad)
        self.gripper_ur10e.wait_for_pos(pos_rad, timeout=2.5)
        goal_handle.succeed()
        res = GripperCommand.Result()
        res.position = self.gripper_ur10e.get_pos()
        res.effort = 0.0
        res.stalled = False
        res.reached_goal = True
        return res

    def _ur10_cmd_cb(self, msg: String):
        text = msg.data.lower().strip()
        if text == "open":
            self.gripper_ur10.set_pos_raw(0)
            self.get_logger().info("Commanded UR10 gripper OPEN")
        elif text == "close":
            self.gripper_ur10.set_pos_raw(255)
            self.get_logger().info("Commanded UR10 gripper CLOSE")
        elif text == "activate":
            self.gripper_ur10.activate()
            self.get_logger().info("Commanded UR10 gripper ACTIVATE")

    def _ur10e_cmd_cb(self, msg: String):
        text = msg.data.lower().strip()
        if text == "open":
            self.gripper_ur10e.set_pos_raw(0)
            self.get_logger().info("Commanded UR10e gripper OPEN")
        elif text == "close":
            self.gripper_ur10e.set_pos_raw(255)
            self.get_logger().info("Commanded UR10e gripper CLOSE")
        elif text == "activate":
            self.gripper_ur10e.activate()
            self.get_logger().info("Commanded UR10e gripper ACTIVATE")

    def _ur10_pos_cb(self, msg: Float64):
        self.gripper_ur10.set_pos_rad(msg.data)
        self.get_logger().info(f"Commanded UR10 gripper pos: {msg.data:.3f} rad")

    def _ur10e_pos_cb(self, msg: Float64):
        self.gripper_ur10e.set_pos_rad(msg.data)
        self.get_logger().info(f"Commanded UR10e gripper pos: {msg.data:.3f} rad")

    def _publish_callback(self):
        g_b = self.gripper_ur10.get_pos()
        g_a = self.gripper_ur10e.get_pos()

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [
            # UR10 Robotiq gripper mimic joints
            "ur10_robotiq_85_left_knuckle_joint",
            "ur10_robotiq_85_right_knuckle_joint",
            "ur10_robotiq_85_left_inner_knuckle_joint",
            "ur10_robotiq_85_right_inner_knuckle_joint",
            "ur10_robotiq_85_left_finger_tip_joint",
            "ur10_robotiq_85_right_finger_tip_joint",
            # UR10e Robotiq gripper mimic joints
            "ur10e_robotiq_85_left_knuckle_joint",
            "ur10e_robotiq_85_right_knuckle_joint",
            "ur10e_robotiq_85_left_inner_knuckle_joint",
            "ur10e_robotiq_85_right_inner_knuckle_joint",
            "ur10e_robotiq_85_left_finger_tip_joint",
            "ur10e_robotiq_85_right_finger_tip_joint",
        ]
        msg.position = [
            g_b, -g_b, g_b, -g_b, -g_b, g_b,
            g_a, -g_a, g_a, -g_a, -g_a, g_a,
        ]
        self.pub.publish(msg)

    def destroy_node(self):
        try:
            self._as_ur10.destroy()
            self._as_ur10e.destroy()
        except Exception:
            pass
        self.gripper_ur10.stop()
        self.gripper_ur10e.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RobotiqGripperBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

