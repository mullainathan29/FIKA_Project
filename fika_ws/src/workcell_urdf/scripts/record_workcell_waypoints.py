#!/usr/bin/env python3
"""
FIKA Workcell - Manual Waypoint & Sequence Recorder

Continuously reads joint states and gripper positions for both UR10 (kettle arm)
and UR10e (cup arm). Provides an interactive prompt to capture and save poses
with custom names and task comments directly into a CSV (and companion JSON) file.

Usage:
    ros2 run workcell_urdf record_workcell_waypoints.py
    # or directly:
    python3 record_workcell_waypoints.py [--output my_waypoints.csv]
"""

import argparse
import csv
import datetime
import json
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState

try:
    from moveit_msgs.srv import GetPositionFK
    HAS_MOVEIT_FK = True
except ImportError:
    HAS_MOVEIT_FK = False

UR10_JOINTS = [
    "ur10_shoulder_pan_joint",
    "ur10_shoulder_lift_joint",
    "ur10_elbow_joint",
    "ur10_wrist_1_joint",
    "ur10_wrist_2_joint",
    "ur10_wrist_3_joint",
]

UR10E_JOINTS = [
    "ur10e_shoulder_pan_joint",
    "ur10e_shoulder_lift_joint",
    "ur10e_elbow_joint",
    "ur10e_wrist_1_joint",
    "ur10e_wrist_2_joint",
    "ur10e_wrist_3_joint",
]

UR10_GRIPPER_JOINTS = [
    "ur10_robotiq_85_left_knuckle_joint",
]

UR10E_GRIPPER_JOINTS = [
    "ur10e_robotiq_85_left_knuckle_joint",
]

CSV_HEADERS = [
    "timestamp",
    "waypoint_name",
    "comments",
    # UR10 Radians
    "ur10_shoulder_pan_rad",
    "ur10_shoulder_lift_rad",
    "ur10_elbow_rad",
    "ur10_wrist_1_rad",
    "ur10_wrist_2_rad",
    "ur10_wrist_3_rad",
    # UR10 Degrees
    "ur10_shoulder_pan_deg",
    "ur10_shoulder_lift_deg",
    "ur10_elbow_deg",
    "ur10_wrist_1_deg",
    "ur10_wrist_2_deg",
    "ur10_wrist_3_deg",
    # UR10 Gripper & Cartesian
    "ur10_gripper_pos",
    "ur10_tool0_x",
    "ur10_tool0_y",
    "ur10_tool0_z",
    "ur10_tool0_roll_deg",
    "ur10_tool0_pitch_deg",
    "ur10_tool0_yaw_deg",
    # UR10e Radians
    "ur10e_shoulder_pan_rad",
    "ur10e_shoulder_lift_rad",
    "ur10e_elbow_rad",
    "ur10e_wrist_1_rad",
    "ur10e_wrist_2_rad",
    "ur10e_wrist_3_rad",
    # UR10e Degrees
    "ur10e_shoulder_pan_deg",
    "ur10e_shoulder_lift_deg",
    "ur10e_elbow_deg",
    "ur10e_wrist_1_deg",
    "ur10e_wrist_2_deg",
    "ur10e_wrist_3_deg",
    # UR10e Gripper & Cartesian
    "ur10e_gripper_pos",
    "ur10e_tool0_x",
    "ur10e_tool0_y",
    "ur10e_tool0_z",
    "ur10e_tool0_roll_deg",
    "ur10e_tool0_pitch_deg",
    "ur10e_tool0_yaw_deg",
]


def quat_to_rpy(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    """Converts quaternion to Euler Roll, Pitch, Yaw in radians."""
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


class WaypointRecorderNode(Node):
    """ROS 2 Node to subscribe to joint states and query forward kinematics."""

    def __init__(self):
        super().__init__("fika_waypoint_recorder")
        self._lock = threading.Lock()
        self.joint_positions: Dict[str, float] = {}

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.sub = self.create_subscription(
            JointState, "/joint_states", self._joint_state_cb, qos
        )

        self.fk_client = None
        if HAS_MOVEIT_FK:
            self.fk_client = self.create_client(GetPositionFK, "/compute_fk")

        self.get_logger().info("Waypoint Recorder node initialized. Listening to /joint_states...")

    def _joint_state_cb(self, msg: JointState):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self.joint_positions[name] = float(pos)

    def get_current_snapshot(self) -> Dict[str, float]:
        with self._lock:
            return dict(self.joint_positions)

    def compute_fk(self, link_name: str, joint_names: List[str], joint_values: List[float]) -> Optional[Dict[str, float]]:
        """Queries MoveIt Forward Kinematics service for Cartesian link pose in workcell_link frame."""
        if not self.fk_client or not self.fk_client.service_is_ready():
            return None

        req = GetPositionFK.Request()
        req.header.frame_id = "workcell_link"
        req.fk_link_names = [link_name]

        js = JointState()
        js.name = joint_names
        js.position = joint_values
        req.robot_state.joint_state = js

        fut = self.fk_client.call_async(req)
        start = time.time()
        while not fut.done() and time.time() - start < 1.0:
            time.sleep(0.01)

        if fut.done() and fut.result() and fut.result().pose_stamped:
            pose = fut.result().pose_stamped[0].pose
            roll, pitch, yaw = quat_to_rpy(
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
            )
            return {
                "x": round(pose.position.x, 4),
                "y": round(pose.position.y, 4),
                "z": round(pose.position.z, 4),
                "roll_deg": round(math.degrees(roll), 2),
                "pitch_deg": round(math.degrees(pitch), 2),
                "yaw_deg": round(math.degrees(yaw), 2),
            }
        return None


class WaypointRecorderCLI:
    """Interactive command-line interface for capturing waypoints and saving to CSV/JSON."""

    def __init__(self, node: WaypointRecorderNode, csv_path: Path):
        self.node = node
        self.csv_path = csv_path
        self.json_path = csv_path.with_suffix(".json")
        self.recorded_list: List[Dict] = []

        # Initialize CSV file with headers if it does not exist
        if not self.csv_path.exists():
            self.csv_path.parent.mkdir(parents=True, exist_ok=True)
            with open(self.csv_path, mode="w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(CSV_HEADERS)
            print(f"[OK] Initialized new CSV file: {self.csv_path}")
        else:
            print(f"[INFO] Appending to existing CSV file: {self.csv_path}")

        # Load existing JSON records if present
        if self.json_path.exists():
            try:
                with open(self.json_path, "r", encoding="utf-8") as f:
                    self.recorded_list = json.load(f)
                print(f"[INFO] Loaded {len(self.recorded_list)} existing waypoints from JSON.")
            except Exception:
                pass

    def run(self):
        print("\n" + "=" * 70)
        print("     FIKA DUAL-ARM REAL-TIME WAYPOINT RECORDER & SEQUENCE BUILDER   ")
        print("=" * 70)
        print(f"Target CSV file : {self.csv_path}")
        print(f"Target JSON file: {self.json_path}")
        print("\nCommands:")
        print("  [s] or [Enter] : Save current robot & gripper positions")
        print("  [v]            : View live joint & Cartesian positions (single read)")
        print("  [p]            : Print all recorded waypoints summary & Python dict")
        print("  [c]            : Clear / reset recorded file (confirmation required)")
        print("  [q]            : Quit recorder")
        print("-" * 70)

        # Wait until joint states are received
        print("Waiting for /joint_states topic...")
        for _ in range(50):
            snap = self.node.get_current_snapshot()
            if any(k.startswith("ur10_") for k in snap) and any(k.startswith("ur10e_") for k in snap):
                break
            time.sleep(0.1)

        snap = self.node.get_current_snapshot()
        if not snap:
            print("\n[WARN] No joint states received yet!")
            print("Please ensure your robot workcell or MoveIt is running in a separate terminal:")
            print("  - For Real Robots:  ros2 launch workcell_urdf workcell_moveit.launch.py use_mock_hardware:=false")
            print("  - For Simulation:   ros2 launch workcell_urdf workcell_moveit.launch.py use_mock_hardware:=true")
        else:
            print("[OK] Connected to /joint_states. Ready to record.")

        while rclpy.ok():
            try:
                cmd = input("\n[s:save, v:view, p:print, q:quit] > ").strip().lower()
                if cmd in ("", "s", "save"):
                    self.save_waypoint()
                elif cmd in ("v", "view", "live"):
                    self.view_current_state()
                elif cmd in ("p", "print", "list"):
                    self.print_recorded_summary()
                elif cmd in ("c", "clear"):
                    self.clear_file()
                elif cmd in ("q", "quit", "exit"):
                    print("Exiting Waypoint Recorder. Happy brewing!")
                    break
                else:
                    print(f"Unknown command: '{cmd}'. Press Enter or 's' to save, 'v' to view, 'q' to quit.")
            except (KeyboardInterrupt, EOFError):
                print("\nExiting Waypoint Recorder.")
                break

    def view_current_state(self):
        """Displays the instantaneous joint angles and Cartesian coordinates."""
        snap = self.node.get_current_snapshot()
        if not snap:
            print("[WARN] No joint states received yet. Start MoveIt or the robot driver in another terminal:")
            print("       ros2 launch workcell_urdf workcell_moveit.launch.py use_mock_hardware:=false (or true for sim)")
            return
        ur10_q = [snap.get(j, 0.0) for j in UR10_JOINTS]
        ur10e_q = [snap.get(j, 0.0) for j in UR10E_JOINTS]
        ur10_grip = snap.get("ur10_robotiq_85_left_knuckle_joint", 0.0)
        ur10e_grip = snap.get("ur10e_robotiq_85_left_knuckle_joint", 0.0)

        print("\n--- CURRENT WORKCELL POSE SNAPSHOT ---")
        print(f"UR10 (Kettle Arm)  Joints (rad): {[round(x, 4) for x in ur10_q]}")
        print(f"UR10 (Kettle Arm)  Joints (deg): {[round(math.degrees(x), 2) for x in ur10_q]}")
        print(f"UR10 Gripper Pos: {ur10_grip:.4f} ({'CLOSED' if ur10_grip > 0.4 else 'OPEN'})")

        ur10_fk = self.node.compute_fk("ur10_tool0", UR10_JOINTS, ur10_q)
        if ur10_fk:
            print(f"UR10 tool0 XYZ (m) : X={ur10_fk['x']}, Y={ur10_fk['y']}, Z={ur10_fk['z']}")
            print(f"UR10 tool0 RPY(deg): Roll={ur10_fk['roll_deg']}°, Pitch={ur10_fk['pitch_deg']}°, Yaw={ur10_fk['yaw_deg']}°")

        print(f"\nUR10e (Cup Arm)    Joints (rad): {[round(x, 4) for x in ur10e_q]}")
        print(f"UR10e (Cup Arm)    Joints (deg): {[round(math.degrees(x), 2) for x in ur10e_q]}")
        print(f"UR10e Gripper Pos: {ur10e_grip:.4f} ({'CLOSED' if ur10e_grip > 0.4 else 'OPEN'})")

        ur10e_fk = self.node.compute_fk("ur10e_tool0", UR10E_JOINTS, ur10e_q)
        if ur10e_fk:
            print(f"UR10e tool0 XYZ (m) : X={ur10e_fk['x']}, Y={ur10e_fk['y']}, Z={ur10e_fk['z']}")
            print(f"UR10e tool0 RPY(deg): Roll={ur10e_fk['roll_deg']}°, Pitch={ur10e_fk['pitch_deg']}°, Yaw={ur10e_fk['yaw_deg']}°")
        print("--------------------------------------")

    def save_waypoint(self):
        """Captures the current state and prompts user for name and comments."""
        snap = self.node.get_current_snapshot()
        if not snap:
            print("[ERROR] No joint state data received from /joint_states yet.")
            print("Please start MoveIt or the robot driver in another terminal:")
            print("  ros2 launch workcell_urdf workcell_moveit.launch.py use_mock_hardware:=false (or true for sim)")
            return

        ur10_q = [snap.get(j, 0.0) for j in UR10_JOINTS]
        ur10e_q = [snap.get(j, 0.0) for j in UR10E_JOINTS]
        ur10_grip = snap.get("ur10_robotiq_85_left_knuckle_joint", 0.0)
        ur10e_grip = snap.get("ur10e_robotiq_85_left_knuckle_joint", 0.0)

        ur10_fk = self.node.compute_fk("ur10_tool0", UR10_JOINTS, ur10_q) or {
            "x": 0.0, "y": 0.0, "z": 0.0, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 0.0
        }
        ur10e_fk = self.node.compute_fk("ur10e_tool0", UR10E_JOINTS, ur10e_q) or {
            "x": 0.0, "y": 0.0, "z": 0.0, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 0.0
        }

        print("\n>>> CAPTURING WAYPOINT <<<")
        name = input("Enter Waypoint Name (e.g., kettle_grip, cup_approach, pour_tilt): ").strip()
        if not name:
            name = f"waypoint_{len(self.recorded_list) + 1}"
            print(f"Using default name: '{name}'")

        comments = input("Enter Comments/Description for this task: ").strip()

        ts = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")

        row = [
            ts,
            name,
            comments,
            # UR10 Rad
            *[round(x, 5) for x in ur10_q],
            # UR10 Deg
            *[round(math.degrees(x), 2) for x in ur10_q],
            # UR10 Gripper & FK
            round(ur10_grip, 4),
            ur10_fk["x"], ur10_fk["y"], ur10_fk["z"],
            ur10_fk["roll_deg"], ur10_fk["pitch_deg"], ur10_fk["yaw_deg"],
            # UR10e Rad
            *[round(x, 5) for x in ur10e_q],
            # UR10e Deg
            *[round(math.degrees(x), 2) for x in ur10e_q],
            # UR10e Gripper & FK
            round(ur10e_grip, 4),
            ur10e_fk["x"], ur10e_fk["y"], ur10e_fk["z"],
            ur10e_fk["roll_deg"], ur10e_fk["pitch_deg"], ur10e_fk["yaw_deg"],
        ]

        # 1. Append directly to CSV and flush to disk
        with open(self.csv_path, mode="a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(row)
            f.flush()

        # 2. Append to JSON structure
        record_obj = {
            "timestamp": ts,
            "name": name,
            "comments": comments,
            "ur10": {
                "joints_rad": [round(x, 5) for x in ur10_q],
                "joints_deg": [round(math.degrees(x), 2) for x in ur10_q],
                "gripper_pos": round(ur10_grip, 4),
                "cartesian": ur10_fk,
            },
            "ur10e": {
                "joints_rad": [round(x, 5) for x in ur10e_q],
                "joints_deg": [round(math.degrees(x), 2) for x in ur10e_q],
                "gripper_pos": round(ur10e_grip, 4),
                "cartesian": ur10e_fk,
            },
        }
        self.recorded_list.append(record_obj)
        with open(self.json_path, mode="w", encoding="utf-8") as f:
            json.dump(self.recorded_list, f, indent=2)

        print(f"[SAVED] Waypoint '{name}' successfully appended to CSV and JSON!")
        print(f"        UR10  : rad={[round(x, 4) for x in ur10_q]}")
        print(f"        UR10e : rad={[round(x, 4) for x in ur10e_q]}")
        print(f"        UR10 TCP : ({ur10_fk['x']}, {ur10_fk['y']}, {ur10_fk['z']})")
        print(f"        UR10e TCP: ({ur10e_fk['x']}, {ur10e_fk['y']}, {ur10e_fk['z']})")

    def print_recorded_summary(self):
        """Prints a table of all recorded waypoints and ready-to-paste Python dictionary."""
        if not self.recorded_list:
            print("\n[INFO] No waypoints recorded yet.")
            return

        print("\n" + "=" * 80)
        print(f" RECORDED WAYPOINTS SUMMARY ({len(self.recorded_list)} Total)")
        print("=" * 80)
        print(f"{'#':<3} {'Name':<20} {'UR10 Grip':<10} {'UR10e Grip':<10} {'Comments'}")
        print("-" * 80)
        for idx, item in enumerate(self.recorded_list, 1):
            g10 = "CLOSE" if item["ur10"]["gripper_pos"] > 0.4 else "OPEN"
            g10e = "CLOSE" if item["ur10e"]["gripper_pos"] > 0.4 else "OPEN"
            print(f"{idx:<3} {item['name']:<20} {g10:<10} {g10e:<10} {item['comments']}")

        print("\n--- READY-TO-PASTE PYTHON DICTIONARY ---")
        print("POSES_UR10 = {")
        for item in self.recorded_list:
            print(f'    "{item["name"]}": {item["ur10"]["joints_rad"]},  # {item["comments"]}')
        print("}")

        print("\nPOSES_UR10E = {")
        for item in self.recorded_list:
            print(f'    "{item["name"]}": {item["ur10e"]["joints_rad"]},  # {item["comments"]}')
        print("}")
        print("=" * 80)

    def clear_file(self):
        confirm = input("Are you sure you want to clear all recorded waypoints? (type 'yes'): ").strip().lower()
        if confirm == "yes":
            with open(self.csv_path, mode="w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(CSV_HEADERS)
            self.recorded_list = []
            if self.json_path.exists():
                self.json_path.unlink()
            print("[OK] Reset waypoint files.")
        else:
            print("[CANCELLED] Files not cleared.")


def main(args=None):
    parser = argparse.ArgumentParser(description="FIKA Real-Time Dual-Arm Waypoint Recorder")
    parser.add_argument(
        "-o", "--output",
        default="/home/mullai/fika/fika_recorded_waypoints.csv",
        help="Path to output CSV file (default: /home/mullai/fika/fika_recorded_waypoints.csv)",
    )
    parsed_args, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = WaypointRecorderNode()

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    cli = WaypointRecorderCLI(node, Path(parsed_args.output).resolve())
    try:
        cli.run()
    finally:
        try:
            executor.shutdown()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
