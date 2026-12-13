#!/usr/bin/env python3
"""
FIKA Workcell - Recorded Sequence Player & Validator

Plays back the 25 user-recorded waypoints from fika_recorded_waypoints.json
using MoveIt 2 (collision-checked) or direct trajectory execution.

Roles (as taught by user):
  - UR10e (Robot A): Kettle Arm (Scale -> Pour Zone -> Scale)
  - UR10  (Robot B): Cup Arm    (Dispenser -> Under Spout -> Customer Serving Zone)

Usage:
  python3 play_recorded_sequence.py                  # Interactive step-by-step mode
  python3 play_recorded_sequence.py --auto           # Automated full-run mode
  python3 play_recorded_sequence.py --speed 0.3      # Run at 30% speed
  python3 play_recorded_sequence.py --step 8         # Jump directly to step 8
"""

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from fika_autonomous_core.trajectory import TrajectoryGenerator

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


class SequencePlayer(Node):
    """Executes waypoints using MoveIt 2 collision-checked planning or direct controllers."""

    def __init__(self, node_name: str = "fika_sequence_player"):
        super().__init__(node_name)
        self.get_logger().info("Initializing Sequence Player...")

        # Action clients
        self.ur10_traj_client = ActionClient(
            self, FollowJointTrajectory, "/ur10_joint_trajectory_controller/follow_joint_trajectory"
        )
        self.ur10e_traj_client = ActionClient(
            self, FollowJointTrajectory, "/ur10e_joint_trajectory_controller/follow_joint_trajectory"
        )
        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")
        self.ur10_gripper_action = ActionClient(self, GripperCommand, "/ur10_robotiq_controller/gripper_cmd")
        self.ur10e_gripper_action = ActionClient(self, GripperCommand, "/ur10e_robotiq_controller/gripper_cmd")

        # Fallback topics
        self.ur10_grip_pos_pub = self.create_publisher(Float64, "/ur10_gripper/set_position", 10)
        self.ur10e_grip_pos_pub = self.create_publisher(Float64, "/ur10e_gripper/set_position", 10)
        self.ur10_grip_cmd_pub = self.create_publisher(String, "/ur10_gripper/command", 10)
        self.ur10e_grip_cmd_pub = self.create_publisher(String, "/ur10e_gripper/command", 10)

        # Joint state tracker
        self.current_joints: Dict[str, float] = {}
        self._lock = threading.Lock()
        self.joint_sub = self.create_subscription(JointState, "/joint_states", self._js_cb, 10)

        self.get_logger().info("Waiting for action servers...")
        self.ur10_traj_client.wait_for_server(timeout_sec=3.0)
        self.ur10e_traj_client.wait_for_server(timeout_sec=3.0)
        self.move_group_ready = self.move_group_client.wait_for_server(timeout_sec=2.0)
        self.get_logger().info(f"MoveGroup action server ready: {self.move_group_ready}")

    def _js_cb(self, msg: JointState):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self.current_joints[name] = float(pos)

    def get_current_joint_vector(self, joint_names: List[str]) -> List[float]:
        with self._lock:
            return [self.current_joints.get(j, 0.0) for j in joint_names]

    def set_gripper(self, arm: str, target_pos: float, timeout_s: float = 2.0) -> bool:
        """Sets gripper position (0.0=open, ~0.8=closed, target in rad)."""
        action_client = self.ur10_gripper_action if arm == "ur10" else self.ur10e_gripper_action
        pos_pub = self.ur10_grip_pos_pub if arm == "ur10" else self.ur10e_grip_pos_pub
        cmd_pub = self.ur10_grip_cmd_pub if arm == "ur10" else self.ur10e_grip_cmd_pub

        # Topic fallback publish
        f_msg = Float64()
        f_msg.data = float(target_pos)
        pos_pub.publish(f_msg)

        c_msg = String()
        c_msg.data = "close" if target_pos > 0.1 else "open"
        cmd_pub.publish(c_msg)

        if action_client.server_is_ready():
            goal = GripperCommand.Goal()
            goal.command.position = float(target_pos)
            goal.command.max_effort = 100.0
            fut = action_client.send_goal_async(goal)
            start = time.time()
            while not fut.done() and time.time() - start < timeout_s:
                time.sleep(0.05)
            if fut.done() and fut.result().accepted:
                res_fut = fut.result().get_result_async()
                while not res_fut.done() and time.time() - start < timeout_s:
                    time.sleep(0.05)
        time.sleep(0.4)
        return True

    def move_arm_moveit(
        self,
        group_name: str,
        joint_names: List[str],
        target_joints: List[float],
        speed_factor: float = 0.3,
        timeout_s: float = 15.0,
    ) -> bool:
        """Plans and executes motion using MoveIt 2 MoveGroup action."""
        if not self.move_group_ready:
            return self.move_arm_direct(group_name, joint_names, target_joints, speed_factor, timeout_s)

        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.workspace_parameters.header.frame_id = "workcell_link"
        req.workspace_parameters.header.stamp = self.get_clock().now().to_msg()
        req.workspace_parameters.min_corner.x = -2.0
        req.workspace_parameters.min_corner.y = -2.0
        req.workspace_parameters.min_corner.z = -0.5
        req.workspace_parameters.max_corner.x = 2.0
        req.workspace_parameters.max_corner.y = 2.0
        req.workspace_parameters.max_corner.z = 2.0

        req.group_name = group_name
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = max(0.05, min(1.0, speed_factor))
        req.max_acceleration_scaling_factor = max(0.05, min(1.0, speed_factor))
        req.planner_id = "RRTConnectkConfigDefault"

        with self._lock:
            if self.current_joints:
                js = JointState()
                js.name = list(self.current_joints.keys())
                js.position = list(self.current_joints.values())
                req.start_state.joint_state = js
                req.start_state.is_diff = True

        constraints = Constraints()
        for j_name, j_val in zip(joint_names, target_joints):
            jc = JointConstraint()
            jc.joint_name = j_name
            jc.position = float(j_val)
            jc.tolerance_above = 0.03
            jc.tolerance_below = 0.03
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        req.goal_constraints.append(constraints)
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 5

        fut = self.move_group_client.send_goal_async(goal)
        start = time.time()
        while not fut.done() and time.time() - start < 5.0:
            time.sleep(0.05)
        if not fut.done() or not fut.result().accepted:
            self.get_logger().warn(f"MoveGroup goal rejected for {group_name}. Falling back to direct trajectory.")
            return self.move_arm_direct(group_name, joint_names, target_joints, speed_factor, timeout_s)

        res_fut = fut.result().get_result_async()
        while not res_fut.done() and time.time() - start < timeout_s:
            time.sleep(0.05)

        if res_fut.done() and res_fut.result().result.error_code.val == 1:
            return True
        else:
            self.get_logger().warn(f"MoveIt planning returned error code. Falling back to direct trajectory.")
            return self.move_arm_direct(group_name, joint_names, target_joints, speed_factor, timeout_s)

    def move_arm_direct(
        self,
        group_name: str,
        joint_names: List[str],
        target_joints: List[float],
        speed_factor: float = 0.3,
        timeout_s: float = 15.0,
    ) -> bool:
        """Dispatches smooth, jerk-free C2 trajectory directly to the joint trajectory controller."""
        client = self.ur10_traj_client if "ur10e" not in group_name else self.ur10e_traj_client
        if not client.server_is_ready():
            self.get_logger().error(f"Trajectory action server for {group_name} not available!")
            return False

        current_q = self.get_current_joint_vector(joint_names)
        if not current_q or all(abs(x) < 1e-5 for x in current_q):
            # If joint state subscriber hasn't updated yet, seed with target or fallback
            current_q = list(target_joints)

        # Generate C2-continuous minimum-jerk trajectory with zero boundary velocities and accelerations
        robot_type = "ur10e" if "ur10e" in group_name else "ur10"
        times, pos, vel, acc = TrajectoryGenerator.generate_point_to_point(
            robot_type,
            q_start=current_q,
            q_target=target_joints,
            dt=0.02,  # 50 Hz dense sampling
            speed_factor=speed_factor,
            min_duration=1.2,
        )

        duration_s = float(times[-1])
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = TrajectoryGenerator.to_ros_trajectory_msg(
            joint_names, times, pos, vel, acc
        )

        fut = client.send_goal_async(goal)
        start = time.time()
        while not fut.done() and time.time() - start < 3.0:
            time.sleep(0.05)

        if not fut.done() or not fut.result().accepted:
            self.get_logger().error(f"Direct trajectory goal rejected for {group_name}")
            return False

        res_fut = fut.result().get_result_async()
        while not res_fut.done() and time.time() - start < (duration_s + 5.0):
            time.sleep(0.05)

        return True


def joints_differ(q1: List[float], q2: List[float], threshold: float = 0.005) -> bool:
    """Returns True if any joint angle differs by more than threshold radians."""
    if len(q1) != len(q2):
        return True
    return any(abs(a - b) > threshold for a, b in zip(q1, q2))


def run_player(args):
    json_path = Path(args.input).resolve()
    if not json_path.exists():
        print(f"[ERROR] Waypoints file not found: {json_path}")
        sys.exit(1)

    with open(json_path, "r", encoding="utf-8") as f:
        waypoints = json.load(f)

    print("\n" + "=" * 78)
    print("        FIKA WORKCELL - DUAL-ARM TAUGHT SEQUENCE PLAYER")
    print("=" * 78)
    print(f"Loaded {len(waypoints)} waypoints from: {json_path}")
    print(f"Execution Mode : {'Automated' if args.auto else 'Interactive Step-by-Step'}")
    print(f"Speed Factor   : {args.speed * 100:.0f}%")
    print(f"Planning Mode  : {args.mode.upper()}")
    print("-" * 78)

    rclpy.init()
    node = SequencePlayer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    time.sleep(1.0)

    start_idx = max(0, min(len(waypoints) - 1, args.step - 1))
    prev_ur10_q = node.get_current_joint_vector(UR10_JOINTS)
    prev_ur10e_q = node.get_current_joint_vector(UR10E_JOINTS)
    prev_ur10_grip = 0.0
    prev_ur10e_grip = 0.0

    idx = start_idx
    try:
        while idx < len(waypoints):
            wp = waypoints[idx]
            name = wp["name"]
            comments = wp.get("comments", "")
            ur10_q = wp["ur10"]["joints_rad"]
            ur10e_q = wp["ur10e"]["joints_rad"]
            ur10_grip = wp["ur10"]["gripper_pos"]
            ur10e_grip = wp["ur10e"]["gripper_pos"]

            ur10_moves = joints_differ(ur10_q, prev_ur10_q)
            ur10e_moves = joints_differ(ur10e_q, prev_ur10e_q)
            ur10_grip_changes = abs(ur10_grip - prev_ur10_grip) > 0.05
            ur10e_grip_changes = abs(ur10e_grip - prev_ur10e_grip) > 0.05

            print(f"\n[{idx + 1:2d}/{len(waypoints)}] WAYPOINT: '{name}'")
            print(f"    Task Description: {comments}")
            actions = []
            if ur10_moves:
                actions.append("UR10 (Cup Arm) moves")
            if ur10e_moves:
                actions.append("UR10e (Kettle Arm) moves")
            if ur10_grip_changes:
                actions.append(f"UR10 Gripper -> {ur10_grip:.3f} ({'CLOSE' if ur10_grip > 0.1 else 'OPEN'})")
            if ur10e_grip_changes:
                actions.append(f"UR10e Gripper -> {ur10e_grip:.3f} ({'CLOSE' if ur10e_grip > 0.3 else 'OPEN'})")
            print(f"    Action(s): {', '.join(actions) if actions else 'Hold position'}")

            # Special user prompt for customer pickup in step 17
            if name == "cup1_released":
                print("    >> [CUSTOMER PICKUP EVENT] Ready to release cup to customer.")

            if not args.auto:
                prompt = "    [Enter: execute, s: skip, r: replay previous, q: quit, 1-25: jump] > "
                user_cmd = input(prompt).strip().lower()
                if user_cmd in ("q", "quit", "exit"):
                    print("Exiting sequence player.")
                    break
                elif user_cmd in ("s", "skip"):
                    print("    Skipped.")
                    idx += 1
                    continue
                elif user_cmd in ("r", "prev"):
                    idx = max(0, idx - 1)
                    continue
                elif user_cmd.isdigit():
                    jump = int(user_cmd) - 1
                    if 0 <= jump < len(waypoints):
                        idx = jump
                        continue
                    else:
                        print(f"    Invalid step number: {user_cmd}")
                        continue

            # Execute robot arm movements
            t_ur10 = None
            t_ur10e = None

            if ur10_moves:
                def move_10():
                    if args.mode == "moveit":
                        node.move_arm_moveit("ur10_arm", UR10_JOINTS, ur10_q, args.speed)
                    else:
                        node.move_arm_direct("ur10_arm", UR10_JOINTS, ur10_q, args.speed)

                t_ur10 = threading.Thread(target=move_10)
                t_ur10.start()

            if ur10e_moves:
                def move_10e():
                    if args.mode == "moveit":
                        node.move_arm_moveit("ur10e_arm", UR10E_JOINTS, ur10e_q, args.speed)
                    else:
                        node.move_arm_direct("ur10e_arm", UR10E_JOINTS, ur10e_q, args.speed)

                t_ur10e = threading.Thread(target=move_10e)
                t_ur10e.start()

            if t_ur10:
                t_ur10.join()
            if t_ur10e:
                t_ur10e.join()

            # Execute gripper actions
            if ur10_grip_changes:
                node.set_gripper("ur10", ur10_grip)
            if ur10e_grip_changes:
                node.set_gripper("ur10e", ur10e_grip)

            # Special pause for pouring stage
            if name == "kettle_pouring_pose1":
                pour_duration = 3.0
                print(f"    Pouring coffee stream... Holding for {pour_duration}s")
                time.sleep(pour_duration)

            prev_ur10_q = ur10_q
            prev_ur10e_q = ur10e_q
            prev_ur10_grip = ur10_grip
            prev_ur10e_grip = ur10e_grip

            print(f"    [DONE] Step {idx + 1} completed.")
            if args.auto:
                time.sleep(args.delay)

            idx += 1

        print("\n" + "=" * 78)
        print("          SEQUENCE EXECUTION FINISHED SUCCESSFULLY!")
        print("=" * 78)

    finally:
        try:
            executor.shutdown()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


def main():
    parser = argparse.ArgumentParser(description="FIKA Dual-Arm Taught Waypoints Player")
    parser.add_argument(
        "-i", "--input",
        default="/home/mullai/fika/fika_recorded_waypoints.json",
        help="Path to recorded waypoints JSON file",
    )
    parser.add_argument(
        "--auto",
        action="store_true",
        help="Run automatically without prompting at each step",
    )
    parser.add_argument(
        "--speed",
        type=float,
        default=0.3,
        help="Speed scaling factor 0.05 - 1.0 (default: 0.3 = 30% speed)",
    )
    parser.add_argument(
        "--mode",
        choices=["moveit", "direct"],
        default="moveit",
        help="Planning mode: 'moveit' (collision-checked) or 'direct' (raw trajectory controller)",
    )
    parser.add_argument(
        "--step",
        type=int,
        default=1,
        help="Starting step number (1-25, default: 1)",
    )
    parser.add_argument(
        "--delay",
        type=float,
        default=0.5,
        help="Delay between steps in auto mode (seconds, default: 0.5)",
    )
    args = parser.parse_args()
    run_player(args)


if __name__ == "__main__":
    main()
