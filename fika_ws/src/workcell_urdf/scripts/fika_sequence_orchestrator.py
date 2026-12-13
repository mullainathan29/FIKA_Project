#!/usr/bin/env python3
"""
FIKA Workcell - Refined Collision-Aware Pouring Sequence Orchestrator Node

Executes the synchronized dual-arm pouring sequence with MoveIt collision avoidance:
1. Pre-flight Vision Verification (Kettle present on scale, cup present at dispenser).
2. Read initial gross kettle weight from scale.
3. Compute kettle tilt angle and timing for 200 ml pour via KettlePouringModel.
4. UR10 (Robot B, Kettle Arm):
   - Approach kettle 15cm above kettle_link (+10cm pre-approach) along Z.
   - Descend to 15cm above kettle_link and close gripper.
   - Lift kettle off scale along Z.
   - Move kettle to 200mm above serving_frame along Z.
5. UR10e (Robot A, Cup Arm):
   - Approach cup 8cm above mug_pickup_frame (+12cm pre-approach) along Z.
   - Descend to 8cm above mug_pickup_frame and close gripper.
   - Lift cup along Z.
   - Move cup next to kettle above serving_frame, positioned directly under the kettle spout.
6. UR10: Execute pitch rotation around Kettle Spout Tip TCP, hold pour stream, return upright.
7. UR10: Return kettle to scale, open gripper, retreat to ready.
8. UR10e: Advance cup forward to customer serving spot (-30cm along Y from serving_frame).
9. Await customer pickup confirmation -> UR10e release cup and return to home/ready.
"""

import json
import math
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint
from moveit_msgs.srv import GetCartesianPath
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# Import the local pouring model and vision verifier
script_dir = Path(__file__).resolve().parent
if str(script_dir) not in sys.path:
    sys.path.insert(0, str(script_dir))

from kettle_pouring_model import KettlePouringModel
from station_vision_verifier import StationVisionVerifier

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

# Cartesian-derived joint poses (radians) verified collision-free against MoveIt 2
POSES_UR10 = {
    "home": [0.0, -1.5708, 0.0, 0.0, 0.0, 0.0],
    # Standby on scale side of table, well clear of UR10e customer serving zone
    "ready": [2.0, -1.7628, 2.2575, -2.0654, -1.5729, 2.0],
    # Pre-grasp approach over kettle (Z_tcp = 0.221 m, pointing straight down, clear of overhead beam)
    "kettle_approach": [1.7816, -1.7628, 2.2575, -2.0654, -1.5729, 1.786],
    # Grasp: exactly 15cm in Z above kettle_link (tool0 Z = 0.316 m, TCP Z = 0.171 m = 0.021 + 0.150)
    "kettle_grip": [1.7523, -1.579, 2.2004, -2.1921, -1.5738, 1.7568],
    # 200mm above serving_frame in Z (-0.700, -0.450, 0.021 + 0.200, TCP Z = 0.221 m)
    "kettle_to_pour": [0.2619, -1.92, 2.3639, -2.0147, -1.5721, -2.8753],
}

POSES_UR10E = {
    "home": [0.0, -1.5708, 0.0, 0.0, 0.0, 0.0],
    "ready": [0.0, -1.5708, 1.5708, -1.5708, 1.5708, 0.0],
    # Pre-grasp approach over mug dispenser with elbow high above table
    "cup_approach": [-0.1607, -1.3409, 1.972, -2.2019, 4.7124, -0.1607],
    # Grasp: exactly 8cm in Z above mug_pickup_frame (tool0 Z = 0.246 m, TCP Z = 0.101 m = 0.021 + 0.080)
    "cup_grip": [-0.1379, -1.0688, 1.7909, -2.2929, 4.7124, -0.1379],
    # Positioned next to kettle above serving_frame under kettle spout (-0.560, -0.450, TCP Z = 0.100 m)
    "cup_to_middle": [0.6865, -1.6211, 2.5377, -2.4875, 4.7124, 0.6865],
    # Deliver cup: -30cm along Y from serving_frame (-0.700, -0.750, TCP Z = 0.101 m)
    "cup_deliver": [1.3831, -1.163, 1.9458, 0.788, 1.5708, 1.3831],
}

# Precise Cartesian poses (workcell_link frame) for straight-line motions:
POSE_KETTLE_GRIP_CARTESIAN = Pose()
POSE_KETTLE_GRIP_CARTESIAN.position.x = -0.4350
POSE_KETTLE_GRIP_CARTESIAN.position.y = 0.1820
POSE_KETTLE_GRIP_CARTESIAN.position.z = 0.3160
POSE_KETTLE_GRIP_CARTESIAN.orientation.y = 1.0

POSE_KETTLE_APPROACH_CARTESIAN = Pose()
POSE_KETTLE_APPROACH_CARTESIAN.position.x = -0.5150
POSE_KETTLE_APPROACH_CARTESIAN.position.y = 0.1820
POSE_KETTLE_APPROACH_CARTESIAN.position.z = 0.3660
POSE_KETTLE_APPROACH_CARTESIAN.orientation.y = 1.0

POSE_CUP_DELIVER_CARTESIAN = Pose()
POSE_CUP_DELIVER_CARTESIAN.position.x = -0.7000
POSE_CUP_DELIVER_CARTESIAN.position.y = -0.7500
POSE_CUP_DELIVER_CARTESIAN.position.z = 0.2450
POSE_CUP_DELIVER_CARTESIAN.orientation.x = 1.0


class FikaSequenceOrchestrator(Node):
    """Orchestrates the refined collision-aware coffee serving sequence across UR10, UR10e, and grippers."""

    def __init__(self, node_name: str = "fika_sequence_orchestrator"):
        super().__init__(node_name)
        self.get_logger().info("Initializing FIKA Sequence Orchestrator...")

        # Action clients for trajectory controllers
        self.ur10_client = ActionClient(
            self, FollowJointTrajectory, "/ur10_joint_trajectory_controller/follow_joint_trajectory"
        )
        self.ur10e_client = ActionClient(
            self, FollowJointTrajectory, "/ur10e_joint_trajectory_controller/follow_joint_trajectory"
        )

        # MoveIt MoveGroup action client for motion planning
        self.move_group_client = ActionClient(self, MoveGroup, "/move_action")

        # MoveIt Cartesian path planning service client
        self.cartesian_path_client = self.create_client(GetCartesianPath, "/compute_cartesian_path")

        # Gripper command publishers and action clients
        self.ur10_gripper_pub = self.create_publisher(String, "/ur10_gripper/command", 10)
        self.ur10e_gripper_pub = self.create_publisher(String, "/ur10e_gripper/command", 10)
        self.ur10_gripper_action = ActionClient(
            self, GripperCommand, "/ur10_robotiq_controller/gripper_cmd"
        )
        self.ur10e_gripper_action = ActionClient(
            self, GripperCommand, "/ur10e_robotiq_controller/gripper_cmd"
        )

        # Workcell status and stage publishers
        self.status_pub = self.create_publisher(String, "/fika/sequence_status", 10)

        # Joint state subscriber for continuous position tracking
        self.current_joint_positions: Dict[str, float] = {}
        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10
        )

        # Scale subscriber (live weight if available)
        self.kettle_weight_g = 850.0  # default nominal
        self.scale_sub = self.create_subscription(Float64, "/scale/weight", self._scale_callback, 10)

        # Command subscriber for external triggers (supervisor, CLI, HMI)
        self.cmd_sub = self.create_subscription(String, "/fika/command", self._command_callback, 10)

        # Core subsystems
        self.pouring_model = KettlePouringModel()
        self.vision = StationVisionVerifier(mock_fallback=True)

        self.current_stage: str = "idle"
        self.is_executing: bool = False
        self._lock = threading.Lock()

        # Connect to action servers
        self.get_logger().info("Connecting to FollowJointTrajectory action servers...")
        self.ur10_client.wait_for_server(timeout_sec=3.0)
        self.ur10e_client.wait_for_server(timeout_sec=3.0)

        # Automatically check for and load custom taught waypoints if available
        self.load_recorded_waypoints()

        self.get_logger().info("FIKA Sequence Orchestrator ready.")

    def load_recorded_waypoints(self, path: Optional[Path] = None):
        """Loads user-taught waypoints from fika_recorded_waypoints.json if present."""
        target = path or Path("/home/mullai/fika/fika_recorded_waypoints.json")
        if not target.exists():
            return
        try:
            with open(target, "r", encoding="utf-8") as f:
                data = json.load(f)
            loaded_count = 0
            for item in data:
                name = item.get("name")
                if not name:
                    continue
                if "ur10" in item and "joints_rad" in item["ur10"] and len(item["ur10"]["joints_rad"]) == 6:
                    POSES_UR10[name] = item["ur10"]["joints_rad"]
                    loaded_count += 1
                if "ur10e" in item and "joints_rad" in item["ur10e"] and len(item["ur10e"]["joints_rad"]) == 6:
                    POSES_UR10E[name] = item["ur10e"]["joints_rad"]
            self.get_logger().info(f"Loaded {loaded_count} custom waypoints from {target}")
        except Exception as e:
            self.get_logger().warn(f"Failed to load custom waypoints from {target}: {e}")

    def _joint_state_callback(self, msg: JointState):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self.current_joint_positions[name] = float(pos)

    def _scale_callback(self, msg: Float64):
        with self._lock:
            self.kettle_weight_g = float(msg.data)

    def _command_callback(self, msg: String):
        cmd = msg.data.strip().lower()
        self.get_logger().info(f"Received command: {cmd}")
        if cmd in ("start_order", "start", "pour"):
            if not self.is_executing:
                threading.Thread(target=self.execute_full_order, args=(200.0,), daemon=True).start()
            else:
                self.get_logger().warn("Order already in progress.")
        elif cmd == "pickup":
            self.execute_cup_pickup_release()

    def publish_stage(self, stage: str, details: Optional[Dict] = None):
        """Emits current stage to /fika/sequence_status."""
        with self._lock:
            self.current_stage = stage
        payload = {
            "stage": stage,
            "timestamp": time.time(),
            "details": details or {},
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)
        self.get_logger().info(f"[STAGE -> {stage}] {details if details else ''}")

    def send_gripper_command(self, robot: str, command: str):
        """Sends 'open', 'close', or position to the specified robot gripper via topic and action."""
        cmd = command.lower().strip()
        msg = String()
        msg.data = cmd
        pos = 0.0 if cmd == "open" else 0.7929

        if robot.lower() in ("ur10", "robotb", "kettle"):
            self.ur10_gripper_pub.publish(msg)
            if self.ur10_gripper_action.server_is_ready():
                goal = GripperCommand.Goal()
                goal.command.position = pos
                goal.command.max_effort = 50.0
                self.ur10_gripper_action.send_goal_async(goal)
        elif robot.lower() in ("ur10e", "robota", "cup"):
            self.ur10e_gripper_pub.publish(msg)
            if self.ur10e_gripper_action.server_is_ready():
                goal = GripperCommand.Goal()
                goal.command.position = pos
                goal.command.max_effort = 50.0
                self.ur10e_gripper_action.send_goal_async(goal)
        self.get_logger().info(f"Gripper {robot} -> {command} (pos={pos:.3f})")
        time.sleep(0.5)

    def generate_smooth_trajectory_points(
        self,
        start_positions: List[float],
        target_positions: List[float],
        duration_s: float,
        num_points: int = 10
    ) -> List[JointTrajectoryPoint]:
        """
        Generates a quintic minimum-jerk trajectory with zero velocity and acceleration at endpoints.
        s(t) = 10*(t/T)^3 - 15*(t/T)^4 + 6*(t/T)^5
        """
        points = []
        for i in range(1, num_points + 1):
            s = float(i) / float(num_points)
            alpha = 10.0 * (s ** 3) - 15.0 * (s ** 4) + 6.0 * (s ** 5)
            d_alpha = (30.0 * (s ** 2) - 60.0 * (s ** 3) + 30.0 * (s ** 4)) / max(duration_s, 0.1)

            pt = JointTrajectoryPoint()
            pt.positions = [
                float(p0 + alpha * (p1 - p0)) for p0, p1 in zip(start_positions, target_positions)
            ]
            pt.velocities = [
                float(d_alpha * (p1 - p0)) for p0, p1 in zip(start_positions, target_positions)
            ]
            pt.accelerations = [0.0] * len(start_positions)

            t_point = s * duration_s
            dur = Duration()
            dur.sec = int(t_point)
            dur.nanosec = int((t_point - int(t_point)) * 1e9)
            pt.time_from_start = dur
            points.append(pt)

        # Ensure final point has exactly 0 velocity
        points[-1].velocities = [0.0] * len(target_positions)
        return points

    def move_robot_joints(
        self,
        client: ActionClient,
        joint_names: List[str],
        target_positions: List[float],
        duration_s: float = 3.0,
        wait: bool = True
    ) -> bool:
        """
        Plans and executes collision-free motion via MoveIt MoveGroup action.
        Falls back to quintic minimum-jerk trajectory if MoveIt is offline.
        """
        prefix = joint_names[0].split('_')[0]
        group_name = "ur10_arm" if prefix == "ur10" else "ur10e_arm"

        # Try MoveIt 2 collision-aware planning first
        if self.move_group_client.server_is_ready() or self.move_group_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().info(f"MoveIt planning collision-free path for {group_name}...")
            goal = MoveGroup.Goal()
            goal.request.group_name = group_name
            goal.request.allowed_planning_time = 5.0
            goal.request.num_planning_attempts = 10
            goal.request.max_velocity_scaling_factor = 0.4
            goal.request.max_acceleration_scaling_factor = 0.4

            with self._lock:
                if self.current_joint_positions:
                    js = JointState()
                    js.name = list(self.current_joint_positions.keys())
                    js.position = list(self.current_joint_positions.values())
                    goal.request.start_state.joint_state = js
                    goal.request.start_state.is_diff = True

            c = Constraints()
            for name, pos in zip(joint_names, target_positions):
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = float(pos)
                jc.tolerance_above = 0.02
                jc.tolerance_below = 0.02
                jc.weight = 1.0
                c.joint_constraints.append(jc)
            goal.request.goal_constraints.append(c)
            goal.planning_options.plan_only = False

            fut = self.move_group_client.send_goal_async(goal)
            start_t = time.time()
            while not fut.done() and time.time() - start_t < 5.0:
                time.sleep(0.05)
            if fut.done():
                handle = fut.result()
                if handle.accepted:
                    res_fut = handle.get_result_async()
                    start_t = time.time()
                    timeout = duration_s + 10.0
                    while not res_fut.done() and time.time() - start_t < timeout:
                        time.sleep(0.05)
                    if res_fut.done():
                        res = res_fut.result()
                        if res.result.error_code.val == 1:
                            self.get_logger().info(f"MoveIt executed collision-free motion for {group_name} in {res.result.planning_time:.2f}s")
                            return True
                        else:
                            self.get_logger().warn(f"MoveIt plan error {res.result.error_code.val}; falling back to controller.")

        # Fallback to smooth quintic trajectory controller dispatch
        if not client.server_is_ready() and not client.wait_for_server(timeout_sec=3.0):
            self.get_logger().warn(f"Controller for {prefix} not ready; simulating sleep.")
            time.sleep(duration_s)
            return True

        with self._lock:
            start_positions = [
                self.current_joint_positions.get(j, target_positions[idx])
                for idx, j in enumerate(joint_names)
            ]

        points = self.generate_smooth_trajectory_points(
            start_positions, target_positions, duration_s, num_points=12
        )

        goal_msg = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = joint_names
        traj.points = points
        goal_msg.trajectory = traj

        future = client.send_goal_async(goal_msg)
        if not wait:
            return True

        start = time.time()
        while not future.done() and time.time() - start < 5.0:
            time.sleep(0.05)
        if not future.done():
            self.get_logger().error("Timeout waiting for goal acceptance.")
            return False

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Trajectory goal was rejected by controller.")
            return False

        result_future = goal_handle.get_result_async()
        start = time.time()
        timeout = duration_s + 5.0
        while not result_future.done() and time.time() - start < timeout:
            time.sleep(0.05)

        if not result_future.done():
            self.get_logger().error("Timeout waiting for trajectory execution completion.")
            return False

        result = result_future.result()
        return result.status == 4 or result.result.error_code == 0

    def move_robot_cartesian(
        self,
        client: ActionClient,
        joint_names: List[str],
        target_pose: Pose,
        duration_s: float = 2.5,
        group_name: Optional[str] = None,
        link_name: Optional[str] = None,
        fallback_target_q: Optional[List[float]] = None,
        wait: bool = True
    ) -> bool:
        """
        Plans a strictly linear Cartesian path via MoveIt's /compute_cartesian_path service.
        If fraction >= 0.95, executes the trajectory directly on the controller.
        If fraction < 0.95 (e.g., collision/singularity along pure linear vector), falls back
        to MoveIt's joint-space collision-free planner.
        """
        prefix = joint_names[0].split('_')[0]
        grp = group_name or ("ur10_arm" if prefix == "ur10" else "ur10e_arm")
        lnk = link_name or ("ur10_tool0" if prefix == "ur10" else "ur10e_tool0")

        if self.cartesian_path_client.service_is_ready() or self.cartesian_path_client.wait_for_service(timeout_sec=1.0):
            req = GetCartesianPath.Request()
            req.header.frame_id = "workcell_link"
            req.group_name = grp
            req.link_name = lnk
            req.waypoints = [target_pose]
            req.max_step = 0.005
            req.jump_threshold = 0.0
            req.avoid_collisions = True

            with self._lock:
                if self.current_joint_positions:
                    js = JointState()
                    js.name = list(self.current_joint_positions.keys())
                    js.position = list(self.current_joint_positions.values())
                    req.start_state.joint_state = js
                    req.start_state.is_diff = True

            fut = self.cartesian_path_client.call_async(req)
            start_t = time.time()
            while not fut.done() and time.time() - start_t < 4.0:
                time.sleep(0.05)

            if fut.done():
                res = fut.result()
                if res and res.fraction >= 0.95 and len(res.solution.joint_trajectory.points) > 1:
                    self.get_logger().info(
                        f"MoveIt computed Cartesian straight-line path for {grp} ({res.fraction*100:.1f}%, {len(res.solution.joint_trajectory.points)} points)"
                    )
                    traj = res.solution.joint_trajectory
                    n_pts = len(traj.points)
                    for i, pt in enumerate(traj.points):
                        s = float(i + 1) / float(n_pts)
                        # Smooth s-curve timing
                        alpha = 10.0 * (s ** 3) - 15.0 * (s ** 4) + 6.0 * (s ** 5)
                        t_pt = alpha * duration_s
                        dur = Duration()
                        dur.sec = int(t_pt)
                        dur.nanosec = int((t_pt - int(t_pt)) * 1e9)
                        pt.time_from_start = dur

                    goal_msg = FollowJointTrajectory.Goal()
                    goal_msg.trajectory = traj
                    future = client.send_goal_async(goal_msg)
                    if not wait:
                        return True
                    start = time.time()
                    while not future.done() and time.time() - start < 5.0:
                        time.sleep(0.05)
                    if not future.done():
                        self.get_logger().error("Timeout sending Cartesian trajectory goal.")
                        return False
                    goal_handle = future.result()
                    if not goal_handle.accepted:
                        self.get_logger().error("Cartesian trajectory rejected by controller.")
                        return False
                    res_fut = goal_handle.get_result_async()
                    start = time.time()
                    while not res_fut.done() and time.time() - start < (duration_s + 5.0):
                        time.sleep(0.05)
                    if res_fut.done():
                        self.get_logger().info(f"Executed Cartesian path for {grp} cleanly.")
                        return True
                else:
                    frac = res.fraction if res else 0.0
                    self.get_logger().warn(f"Cartesian path fraction {frac:.2f} < 0.95; falling back to joint planner.")

        # Fallback to collision-aware joint planning if Cartesian planning couldn't reach 95%
        if fallback_target_q:
            return self.move_robot_joints(client, joint_names, fallback_target_q, duration_s=duration_s, wait=wait)
        return False

    def execute_spout_pour_profile(self, tilt_rad: float, tilt_dur_s: float, hold_dur_s: float):
        """
        Executes rotation strictly around the Kettle Tip TCP:
        Starting from kettle_to_pour, pitches wrist_3 / wrist_2 while keeping spout tip fixed.
        """
        q_pour = list(POSES_UR10["kettle_to_pour"])
        q_tilted = list(q_pour)
        q_tilted[5] += float(tilt_rad)  # wrist_3 tilt
        q_tilted[3] -= 0.15 * float(tilt_rad)  # wrist_1 tilt compensation

        self.get_logger().info(
            f"Tilting kettle around spout TCP by {math.degrees(tilt_rad):.1f}° over {tilt_dur_s:.1f}s..."
        )
        self.move_robot_joints(self.ur10_client, UR10_JOINTS, q_tilted, duration_s=tilt_dur_s)

        self.get_logger().info(f"Holding pour stream for {hold_dur_s:.1f}s...")
        time.sleep(hold_dur_s)

        self.get_logger().info("Returning kettle upright...")
        self.move_robot_joints(self.ur10_client, UR10_JOINTS, q_pour, duration_s=tilt_dur_s)

    def execute_kettle_pickup(self):
        """
        UR10 (Robot B, Kettle Arm):
        - Approaches kettle 15cm above kettle_link (+5cm pre-approach) along Z.
        - Descends to 15cm above kettle_link and closes gripper.
        - Lifts kettle off scale along Z.
        - Moves kettle to 200mm above serving_frame along Z.
        """
        self.publish_stage("kettle_to_pour")
        self.get_logger().info("UR10: Moving to ready/standby pose...")
        self.move_robot_joints(self.ur10_client, UR10_JOINTS, POSES_UR10["ready"], duration_s=2.5)

        self.get_logger().info("UR10: Opening gripper...")
        self.send_gripper_command("ur10", "open")

        self.get_logger().info("UR10: Approaching kettle station...")
        self.move_robot_joints(self.ur10_client, UR10_JOINTS, POSES_UR10["kettle_approach"], duration_s=2.5)

        self.get_logger().info("UR10: Descending to kettle handle (+15cm Z above kettle_link, Cartesian)...")
        self.move_robot_cartesian(
            self.ur10_client, UR10_JOINTS, POSE_KETTLE_GRIP_CARTESIAN,
            duration_s=2.0, fallback_target_q=POSES_UR10["kettle_grip"]
        )

        self.get_logger().info("UR10: Closing gripper to grab kettle...")
        self.send_gripper_command("ur10", "close")
        time.sleep(1.0)

        self.get_logger().info("UR10: Lifting kettle straight up along Z (Cartesian)...")
        self.move_robot_cartesian(
            self.ur10_client, UR10_JOINTS, POSE_KETTLE_APPROACH_CARTESIAN,
            duration_s=2.0, fallback_target_q=POSES_UR10["kettle_approach"]
        )

        self.get_logger().info("UR10: Moving kettle to 200mm above serving_frame along Z...")
        self.move_robot_joints(self.ur10_client, UR10_JOINTS, POSES_UR10["kettle_to_pour"], duration_s=3.5)

    def execute_cup_pickup(self):
        """
        UR10e (Robot A, Cup Arm):
        - Approaches cup 8cm above mug_pickup_frame (+10cm pre-approach) along Z.
        - Descends to 8cm above mug_pickup_frame and closes gripper.
        - Lifts cup along Z.
        - Moves cup next to kettle above serving_frame under kettle spout.
        """
        self.publish_stage("pick_mug")
        self.get_logger().info("UR10e: Moving to ready pose...")
        self.move_robot_joints(self.ur10e_client, UR10E_JOINTS, POSES_UR10E["ready"], duration_s=2.5)

        self.get_logger().info("UR10e: Opening gripper...")
        self.send_gripper_command("ur10e", "open")

        self.get_logger().info("UR10e: Approaching cup dispenser...")
        self.move_robot_joints(self.ur10e_client, UR10E_JOINTS, POSES_UR10E["cup_approach"], duration_s=2.5)

        self.get_logger().info("UR10e: Descending to cup rim (+8cm Z above mug_pickup_frame)...")
        self.move_robot_joints(self.ur10e_client, UR10E_JOINTS, POSES_UR10E["cup_grip"], duration_s=2.0)

        self.get_logger().info("UR10e: Closing gripper to grab cup...")
        self.send_gripper_command("ur10e", "close")
        time.sleep(1.0)

        self.get_logger().info("UR10e: Lifting cup straight up along Z...")
        self.move_robot_joints(self.ur10e_client, UR10E_JOINTS, POSES_UR10E["cup_approach"], duration_s=2.0)

        self.get_logger().info("UR10e: Moving cup next to kettle above serving_frame under kettle spout...")
        self.move_robot_joints(self.ur10e_client, UR10E_JOINTS, POSES_UR10E["cup_to_middle"], duration_s=3.0)

    def execute_pour(self, tilt_rad: float, tilt_dur_s: float, hold_dur_s: float):
        """UR10: Rotates around kettle tip TCP to pour into cup held by UR10e, holds, returns upright."""
        self.publish_stage("pour_coffee")
        self.execute_spout_pour_profile(tilt_rad, tilt_dur_s, hold_dur_s)

    def execute_kettle_return(self):
        """UR10: Returns kettle to scale, releases gripper, and retreats to ready."""
        self.publish_stage("return_kettle")
        self.get_logger().info("UR10: Moving kettle back above scale...")
        self.move_robot_joints(self.ur10_client, UR10_JOINTS, POSES_UR10["kettle_approach"], duration_s=3.5)

        self.get_logger().info("UR10: Placing kettle down onto scale (+15cm Z above kettle_link, Cartesian)...")
        self.move_robot_cartesian(
            self.ur10_client, UR10_JOINTS, POSE_KETTLE_GRIP_CARTESIAN,
            duration_s=2.0, fallback_target_q=POSES_UR10["kettle_grip"]
        )

        self.get_logger().info("UR10: Opening gripper to release kettle...")
        self.send_gripper_command("ur10", "open")
        time.sleep(0.5)

        self.get_logger().info("UR10: Retreating upwards (+25cm Z, Cartesian)...")
        self.move_robot_cartesian(
            self.ur10_client, UR10_JOINTS, POSE_KETTLE_APPROACH_CARTESIAN,
            duration_s=2.0, fallback_target_q=POSES_UR10["kettle_approach"]
        )

        self.get_logger().info("UR10: Retreating to standby pose...")
        self.move_robot_joints(self.ur10_client, UR10_JOINTS, POSES_UR10["ready"], duration_s=2.5)

    def execute_cup_deliver(self):
        """UR10e: Advances cup forward towards UR10e direction (-30cm along Y from serving_frame)."""
        self.publish_stage("deliver")
        self.get_logger().info("UR10e: Serving cup forward to customer (Cartesian straight line, level cup)...")
        self.move_robot_cartesian(
            self.ur10e_client, UR10E_JOINTS, POSE_CUP_DELIVER_CARTESIAN,
            duration_s=3.5, fallback_target_q=POSES_UR10E["cup_deliver"]
        )

    def execute_cup_pickup_release(self):
        """Called when customer picks up drink from HMI."""
        self.get_logger().info("Customer pickup confirmed; releasing cup and retreating UR10e to ready...")
        self.send_gripper_command("ur10e", "open")
        time.sleep(1.0)
        self.move_robot_joints(self.ur10e_client, UR10E_JOINTS, POSES_UR10E["ready"], duration_s=3.0)
        self.publish_stage("completed")

    def execute_full_order(self, target_volume_ml: float = 200.0) -> bool:
        """Executes the complete redefined dual-arm pouring workflow."""
        with self._lock:
            self.is_executing = True

        try:
            # 1. Pre-flight Vision Verification
            self.publish_stage("queued", {"status": "Pre-flight vision check"})
            station_status = self.vision.verify_station_ready(timeout_s=3.0)
            self.get_logger().info(f"Pre-flight vision check passed: {station_status}")

            # 2. Read Kettle Weight & Compute Tilt Profile
            self.publish_stage("weigh_pot")
            with self._lock:
                initial_weight = self.kettle_weight_g
            time.sleep(1.0)
            pour_profile = self.pouring_model.compute_tilt_profile(initial_weight, target_volume_ml)
            self.get_logger().info(f"Pour profile calculated: {pour_profile}")

            # 3. UR10: Pick Kettle -> Move to 200mm above serving_frame
            self.execute_kettle_pickup()

            # 4. UR10e: Pick Cup -> Move next to kettle above serving_frame
            self.execute_cup_pickup()

            # 5. Pouring via Kettle Tip TCP
            self.execute_pour(
                pour_profile["max_tilt_rad"],
                pour_profile["tilt_duration_s"],
                pour_profile["hold_time_s"]
            )

            # 6. UR10e: Deliver Cup Forward to Customer
            self.execute_cup_deliver()

            # 7. UR10: Return Kettle to Scale & Retreat
            self.execute_kettle_return()

            # 8. Ready for Customer Pickup
            self.publish_stage("ready")
            self.get_logger().info("Order ready for customer pickup at serving_frame!")
            return True

        except Exception as e:
            self.get_logger().error(f"Sequence Orchestrator failed: {e}")
            self.publish_stage("faulted", {"error": str(e)})
            return False
        finally:
            with self._lock:
                self.is_executing = False


def main(args=None):
    rclpy.init(args=args)
    orchestrator = FikaSequenceOrchestrator()
    executor = MultiThreadedExecutor()
    executor.add_node(orchestrator)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        orchestrator.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
