#!/usr/bin/env python3
"""
Interactive & single-shot waypoint recorder for UR10 + UR10e.
Keeps ROS2 /joint_states and FK loaded once so recording each move is instant.
Saves directly to fika_recorded_waypoints.json.
"""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import JointState

FIKA_DIR = Path(__file__).resolve().parents[1]
if str(FIKA_DIR) not in sys.path:
    sys.path.insert(0, str(FIKA_DIR))

from fika_autonomous_core.config import UR10_JOINTS, UR10E_JOINTS  # noqa: E402
from fika_autonomous_core.kinematics import KinematicsEngine  # noqa: E402
from fika_autonomous_core.scene import UnifiedPlanningScene  # noqa: E402

WAYPOINTS_FILE = FIKA_DIR / "fika_recorded_waypoints.json"


class JointSnapshotNode(Node):
    """Continuously tracks latest joint positions from /joint_states."""

    def __init__(self):
        super().__init__("fika_waypoint_recorder")
        self.lock = threading.Lock()
        self.joints = {}
        self.create_subscription(JointState, "/joint_states", self._cb, 10)

    def _cb(self, msg: JointState):
        with self.lock:
            for name, pos in zip(msg.name, msg.position):
                self.joints[name] = float(pos)

    def get_snapshot(self) -> dict:
        with self.lock:
            return dict(self.joints)

    def has_all_arm_joints(self) -> bool:
        with self.lock:
            return all(j in self.joints for j in UR10_JOINTS) and all(
                j in self.joints for j in UR10E_JOINTS
            )


def format_arm_entry(kin: KinematicsEngine, robot_name: str, q_rad: list[float], gripper_pos: float) -> dict:
    pos, quat = kin.fk(robot_name, q_rad)
    rpy = R.from_quat(quat).as_euler("xyz", degrees=True)
    return {
        "joints_rad": [round(float(x), 5) for x in q_rad],
        "joints_deg": [round(math.degrees(float(x)), 2) for x in q_rad],
        "gripper_pos": round(float(gripper_pos), 4),
        "cartesian": {
            "x": round(float(pos[0]), 4),
            "y": round(float(pos[1]), 4),
            "z": round(float(pos[2]), 4),
            "roll_deg": round(float(rpy[0]), 2),
            "pitch_deg": round(float(rpy[1]), 2),
            "yaw_deg": round(float(rpy[2]), 2),
        },
    }


def save_waypoint(kin: KinematicsEngine, joints: dict, name: str, comments: str):
    q_ur10 = [joints[j] for j in UR10_JOINTS]
    q_ur10e = [joints[j] for j in UR10E_JOINTS]
    g_ur10 = joints.get("ur10_robotiq_85_left_knuckle_joint", 0.0)
    g_ur10e = joints.get("ur10e_robotiq_85_left_knuckle_joint", 0.0)

    entry = {
        "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "name": name,
        "comments": comments,
        "ur10": format_arm_entry(kin, "ur10", q_ur10, g_ur10),
        "ur10e": format_arm_entry(kin, "ur10e", q_ur10e, g_ur10e),
    }

    data = []
    if WAYPOINTS_FILE.exists():
        with open(WAYPOINTS_FILE, "r") as f:
            data = json.load(f)

    updated = False
    for idx, item in enumerate(data):
        if item.get("name") == name:
            data[idx] = entry
            updated = True
            break
    if not updated:
        data.append(entry)

    with open(WAYPOINTS_FILE, "w") as f:
        json.dump(data, f, indent=2)

    action = "Updated" if updated else "Saved"
    print(f"\n[{action}] '{name}' ({comments or 'no description'})")
    print(f"  UR10  deg: {entry['ur10']['joints_deg']} | xyz=({entry['ur10']['cartesian']['x']}, {entry['ur10']['cartesian']['y']}, {entry['ur10']['cartesian']['z']})")
    print(f"  UR10e deg: {entry['ur10e']['joints_deg']} | xyz=({entry['ur10e']['cartesian']['x']}, {entry['ur10e']['cartesian']['y']}, {entry['ur10e']['cartesian']['z']})\n")


def main():
    parser = argparse.ArgumentParser(description="Interactive & single-shot waypoint recorder")
    parser.add_argument("--name", default=None, help="Optional single-shot waypoint name")
    parser.add_argument("--comments", default="", help="Optional single-shot description")
    args = parser.parse_args()

    print("Loading FK & connecting to /joint_states...")
    scene = UnifiedPlanningScene(gui=False)
    kin = KinematicsEngine(scene)

    rclpy.init()
    node = JointSnapshotNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        t0 = time.time()
        while not node.has_all_arm_joints():
            if time.time() - t0 > 6.0:
                missing = [j for j in (UR10_JOINTS + UR10E_JOINTS) if j not in node.get_snapshot()]
                raise TimeoutError(f"Timed out waiting for /joint_states (missing: {missing})")
            time.sleep(0.05)

        if args.name:
            save_waypoint(kin, node.get_snapshot(), args.name, args.comments)
            return

        print("\nReady! Move the robot(s) to each pose and enter the waypoint details.")
        print("Type 'q' as the name to quit.\n")
        while True:
            name = input("Waypoint name (or 'q' to quit): ").strip()
            if not name or name.lower() == "q":
                break
            comments = input("Description: ").strip()
            save_waypoint(kin, node.get_snapshot(), name, comments)
    finally:
        rclpy.shutdown()
        scene.close()


if __name__ == "__main__":
    main()
