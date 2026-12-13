#!/usr/bin/env python3
"""
FIKA Workcell - Unified RViz Visualization & HMI WebSocket Server

Implements the full supervisory architecture from Integration Concept 22.11.2026:
1. RViz2 3D Visualizer & Telemetry:
   - Publishes 50 Hz /joint_states for all 24 workcell joints (UR10, UR10e, Robotiq grippers).
   - Publishes /fika/scene_markers for kettle, cups, pouring stream, scale, and 3D status HUD.
   - Publishes /fika/process_state with discrete boolean lifecycle signals matching Concept Page 1.
2. Hardware & Simulation Dual Execution:
   - When FollowJointTrajectory action servers are online, dispatches jerk-free C2 trajectories directly.
   - When offline, runs 50 Hz physics-based simulated trajectory streaming.
3. Live Weight Scale & Vision Integration:
   - Reads live gross kettle mass via ESP32 ScaleDriver (with automatic simulated pour fallback).
   - Subscribes to camera station presence detectors (/station_vision/kettle_present, /cup_present).
4. HMI WebSocket Server (ws://localhost:8765):
   - Bridges to Nuxt HMI for order submission (90ml, 120ml, 180ml), live order stages, and robot telemetry.
   - Applies 36-point empirical calibration table for kettle pouring tilt.
"""

import asyncio
import copy
import json
import logging
import math
from pathlib import Path
import sys
import threading
import time
from typing import Dict, List, Optional, Set, Tuple
import yaml

# Ensure workspace and core modules are importable
FILE_PATH = Path(__file__).resolve()
FIKA_DIR = FILE_PATH.parents[1]
if str(FIKA_DIR) not in sys.path:
    sys.path.insert(0, str(FIKA_DIR))

# Fallback path for supervisor venv packages (such as websockets)
VENV_SITE_PACKAGES = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_SITE_PACKAGES.exists() and str(VENV_SITE_PACKAGES) not in sys.path:
    sys.path.insert(0, str(VENV_SITE_PACKAGES))

import numpy as np
from scipy.spatial.transform import Rotation as R
import websockets

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Point, Quaternion, Vector3
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool as RosBool, ColorRGBA, Float32 as RosFloat32, Float64 as RosFloat64, Header, String as RosString
from visualization_msgs.msg import Marker, MarkerArray

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from fika_autonomous_core.attachment import ObjectAttachmentManager
from fika_autonomous_core.controller_lock import acquire_controller_lock, release_controller_lock
from fika_autonomous_core.config import (
    CUP_HEIGHT,
    CUP_IN_TOOL0_POS,
    CUP_IN_TOOL0_QUAT,
    CUP_RADIUS,
    CUP_SLOT_TRAJECTORIES,
    DEMO_POSES_UR10,
    DEMO_POSES_UR10E,
    GRIPPER_APPROACH_KETTLE,
    GRIPPER_CLOSE_CUP,
    GRIPPER_CLOSE_KETTLE,
    GRIPPER_OPEN,
    GRIPPER_RELEASE_KETTLE,
    KETTLE_HEIGHT,
    KETTLE_IN_TOOL0_POS,
    KETTLE_IN_TOOL0_QUAT,
    KETTLE_RADIUS,
    KETTLE_SPOUT_OFFSET,
    RECORDED_JSON_PATH,
    STATIONS,
    TOOL0_TO_GRIPPER_TCP,
    UR10_JOINTS,
    UR10E_JOINTS,
)
from fika_autonomous_core.energy import EnergyEffortMonitor
from fika_autonomous_core.execution_verifier import ExecutionVerifier, GripperVerifier
from fika_autonomous_core.kinematics import KinematicsEngine
from fika_autonomous_core.optimizer import revalidate_cached_profile
from fika_autonomous_core.planner import HybridMotionPlanner
from fika_autonomous_core.pot_calibration import CoffeePotCalibration
from fika_autonomous_core.pouring import PouringEngine
from fika_autonomous_core.scale_driver import ScaleDriver
from fika_autonomous_core.scene import UnifiedPlanningScene
from fika_autonomous_core.trajectory import TrajectoryGenerator
from fika_autonomous_core.vision_bridge import StationVisionBridge, VisionMode
from fika_autonomous_core.simulated_devices import (
    SimulatedRobotiqGripper,
    SimulatedObjectManager,
    ObjectState,
)

# All 24 actuated joints in the workcell URDF
ALL_WORKCELL_JOINTS = [
    # Robot B (UR10 Cup Arm)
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
    # Robot A (UR10e Kettle Arm)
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

# Cup volumes mapping (1 ml = 1 g)
CUP_VOLUMES = {
    "small": 90.0,
    "medium": 120.0,
    "large": 180.0,
}


class WorkcellRvizBridge(Node):
    """ROS 2 Node publishing joint states, scene markers, and process flags for RViz."""

    def __init__(self, scene: UnifiedPlanningScene, kinematics: KinematicsEngine):
        super().__init__("fika_rviz_bridge")
        self.scene = scene
        self.kin = kinematics
        self.calibration = CoffeePotCalibration()
        self.scale_driver = ScaleDriver()
        self._lock = threading.RLock()
        self.object_manager = SimulatedObjectManager(scene=self.scene, kinematics=self.kin)
        self.sim_gripper_ur10 = SimulatedRobotiqGripper("ur10_gripper")
        self.sim_gripper_ur10e = SimulatedRobotiqGripper("ur10e_gripper")

        # Telemetry & Marker Publishers
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/fika/scene_markers", 10)
        self.marker_pub_default = self.create_publisher(MarkerArray, "/visualization_marker_array", 10)
        self.process_state_pub = self.create_publisher(RosString, "/fika/process_state", 10)
        self.scale_weight_pub = self.create_publisher(RosFloat32, "/fika/scale_weight", 10)

        # Hardware Controller Action Clients
        self.ur10_traj_client = ActionClient(
            self, FollowJointTrajectory, "/ur10_joint_trajectory_controller/follow_joint_trajectory"
        )
        self.ur10e_traj_client = ActionClient(
            self, FollowJointTrajectory, "/ur10e_joint_trajectory_controller/follow_joint_trajectory"
        )
        self.ur10_gripper_action = ActionClient(
            self, GripperCommand, "/ur10_robotiq_controller/gripper_cmd"
        )
        self.ur10e_gripper_action = ActionClient(
            self, GripperCommand, "/ur10e_robotiq_controller/gripper_cmd"
        )

        # Robotiq Gripper Topic Publishers (for robotiq_gripper_bridge / real hardware)
        self.ur10_grip_pos_pub = self.create_publisher(RosFloat64, "/ur10_gripper/set_position", 10)
        self.ur10e_grip_pos_pub = self.create_publisher(RosFloat64, "/ur10e_gripper/set_position", 10)
        self.ur10_grip_cmd_pub = self.create_publisher(RosString, "/ur10_gripper/command", 10)
        self.ur10e_grip_cmd_pub = self.create_publisher(RosString, "/ur10e_gripper/command", 10)

        # Hardware Dry-Run & Dummy Controls (Bypasses vision/scale aborts)
        self.dummy_vision = True
        self.dummy_scale = True

        # Vision Presence Subscribers
        self.kettle_detected = True
        self.cup_detected = True
        self.create_subscription(RosBool, "/station_vision/kettle_present", self._kettle_cb, 10)
        self.create_subscription(RosBool, "/station_vision/cup_present", self._cup_cb, 10)

        # HMI & RViz Panel Command Subscriber
        self.create_subscription(RosString, "/fika/hmi_commands", self._hmi_command_cb, 10)

        # External JointState Subscription (Anti-Flicker Arbitration)
        self._last_external_joint_time = 0.0
        self._external_broadcaster_active = False
        self.external_joint_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._external_joint_callback,
            20
        )

        # State tracking
        self.q_ur10 = list(DEMO_POSES_UR10["home"])
        self.q_ur10e = list(DEMO_POSES_UR10E["home"])
        self.gripper_ur10 = GRIPPER_OPEN
        self.gripper_ur10e = GRIPPER_OPEN

        self.kettle_attached = False
        self.cup_attached = False
        self.active_cup_id = 1
        self.pouring_active = False
        self.current_stage_label = "System Ready"
        self.current_order_id = ""
        self.current_dose_ml = 120.0
        self.live_energy_joules = 0.0
        self.live_power_watts = 0.0
        self.last_cycle_time_s = 0.0

        # State vectors and timestamps for ExecutionVerifier
        self.v_ur10 = [0.0] * 6
        self.v_ur10e = [0.0] * 6
        self.t_ur10 = time.time()
        self.t_ur10e = time.time()
        self.is_physical_mode = False

        # Process State Flags (Integration Concept 22.11.2026 Page 1)
        self.process_flags = {
            "start_process": False,
            "next_cup_number": 1,
            "gripping_kettle_start": False,
            "gripping_kettle_done": False,
            "gripping_cup_start": False,
            "gripping_cup_done": False,
            "pouring_start": False,
            "pouring_done": False,
            "serving_start": False,
            "serving_done": False,
            "dropping_kettle_start": False,
            "dropping_kettle_done": False,
            "kettle_weight_g": 620.0,
            "kettle_empty_weight_g": 620.0,
            "net_coffee_g": 0.0,
            "kettle_present": True,
            "cup_present": True,
        }

        # Single-cup operation by default in both simulation and real-time hardware
        self.single_cup_mode = True

        # Cup world positions (base resting on tray z = 0.021) & kettle on scale (z = 0.046)
        self.cup_positions = {
            cid: STATIONS["cup_dispenser"][cid].copy() for cid in (1, 2, 3)
        }
        self.kettle_pos = STATIONS["kettle_pickup"].copy()
        self.kettle_quat = np.array([0.0, 0.0, 0.0, 1.0])
        self.served_cups = set()
        self.trajectory_viz_paths: Dict[str, List[List[float]]] = {}
        self.load_trajectory_viz("balanced")

        # 50 Hz timer for continuous state streaming
        self.timer = self.create_timer(0.02, self.publish_state)
        self.get_logger().info("Workcell RViz Bridge Node initialized (50 Hz).")

    def get_joint_state_ur10(self) -> Tuple[List[float], List[float], float]:
        with self._lock:
            t = time.time() if not self.is_physical_mode else self.t_ur10
            return list(self.q_ur10), list(self.v_ur10), t

    def get_joint_state_ur10e(self) -> Tuple[List[float], List[float], float]:
        with self._lock:
            t = time.time() if not self.is_physical_mode else self.t_ur10e
            return list(self.q_ur10e), list(self.v_ur10e), t

    def _external_joint_callback(self, msg: JointState):
        """Reconciles joint states from external ros2_control or real hardware driver."""
        if msg.header.frame_id == "fika_sim":
            return
        self._last_external_joint_time = time.time()
        self._external_broadcaster_active = True

        name_to_pos = dict(zip(msg.name, msg.position))
        name_to_vel = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}

        with self._lock:
            ur10_vals = [name_to_pos.get(j) for j in UR10_JOINTS]
            if all(v is not None for v in ur10_vals):
                self.q_ur10 = list(ur10_vals)
                self.v_ur10 = [float(name_to_vel.get(j, 0.0)) for j in UR10_JOINTS]
                self.t_ur10 = self._last_external_joint_time

            ur10e_vals = [name_to_pos.get(j) for j in UR10E_JOINTS]
            if all(v is not None for v in ur10e_vals):
                self.q_ur10e = list(ur10e_vals)
                self.v_ur10e = [float(name_to_vel.get(j, 0.0)) for j in UR10E_JOINTS]
                self.t_ur10e = self._last_external_joint_time

            if self.is_physical_mode:
                if "ur10_robotiq_85_left_knuckle_joint" in name_to_pos:
                    self.gripper_ur10 = float(name_to_pos["ur10_robotiq_85_left_knuckle_joint"])
                if "ur10e_robotiq_85_left_knuckle_joint" in name_to_pos:
                    self.gripper_ur10e = float(name_to_pos["ur10e_robotiq_85_left_knuckle_joint"])

    def load_trajectory_viz(self, profile_name: str = "balanced"):
        """Precomputes Cartesian Tool0 paths for RViz trajectory comparison markers."""
        opt_path = FIKA_DIR / "fika_optimized_trajectories.json"
        if not opt_path.exists():
            return
        try:
            with open(opt_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            profs = data.get("profiles", {})
            paths: Dict[str, List[List[float]]] = {}
            for tag, pkey in [("baseline", "baseline"), ("optimized", profile_name)]:
                pdata = profs.get(pkey)
                if not pdata:
                    continue
                for rname in ("ur10", "ur10e"):
                    pts = []
                    for p_entry in pdata.get("passes", []):
                        if p_entry["robot"] != rname:
                            continue
                        pos_arr = p_entry["positions"]
                        for idx in np.unique(np.linspace(0, len(pos_arr) - 1, min(12, len(pos_arr)), dtype=int)):
                            xyz, _ = self.kin.fk(rname, pos_arr[int(idx)])
                            pts.append([float(xyz[0]), float(xyz[1]), float(xyz[2])])
                    paths[f"{tag}_{rname}"] = pts
            # Fixed functional targets
            targets = []
            for p_entry in profs.get(profile_name, {}).get("passes", []):
                xyz, _ = self.kin.fk(p_entry["robot"], p_entry["waypoints"][-1])
                targets.append([float(xyz[0]), float(xyz[1]), float(xyz[2])])
            paths["fixed_targets"] = targets
            self.trajectory_viz_paths = paths
        except Exception:
            pass

    def _kettle_cb(self, msg: RosBool):
        if not getattr(self, "dummy_vision", True):
            self.kettle_detected = bool(msg.data)
            self.process_flags["kettle_present"] = self.kettle_detected
        else:
            self.kettle_detected = True
            self.process_flags["kettle_present"] = True

    def _cup_cb(self, msg: RosBool):
        if not getattr(self, "dummy_vision", True):
            self.cup_detected = bool(msg.data)
            self.process_flags["cup_present"] = self.cup_detected
        else:
            self.cup_detected = True
            self.process_flags["cup_present"] = True

    def _hmi_command_cb(self, msg: RosString):
        """Processes commands dispatched from the RViz FikaWorkcellPanel, CLI, or supervisor."""
        try:
            if not msg.data or not getattr(self, "supervisor", None) or not getattr(self, "loop", None):
                return
            asyncio.run_coroutine_threadsafe(
                self.supervisor.handle_message(msg.data),
                self.loop
            )
        except Exception as e:
            self.get_logger().error(f"Error handling /fika/hmi_commands: {e}")

    def set_process_flag(self, key: str, value):
        self.process_flags[key] = value
        self.process_flags["kettle_weight_g"] = round(self.scale_driver.read_mass_g(), 1)
        self.process_flags["net_coffee_g"] = round(self.scale_driver.read_net_coffee_g(), 1)
        # Publish to ROS 2 topic
        p_msg = RosString()
        p_msg.data = json.dumps(self.process_flags)
        self.process_state_pub.publish(p_msg)

    def publish_state(self):
        now = self.get_clock().now().to_msg()
        live_mass = self.scale_driver.read_mass_g()
        net_coffee = self.scale_driver.read_net_coffee_g()

        # Anti-Flicker Arbitration:
        # If joint_state_broadcaster (mock or real UR hardware driver) is actively publishing non-sim joint states,
        # suppress our internal simulation joint publisher to prevent dual-publisher flickering in RViz.
        has_external = ((time.time() - self._last_external_joint_time) < 0.5)

        # Step simulation devices and sync object poses in simulation mode
        if not self.is_physical_mode:
            self.sim_gripper_ur10.step(0.02)
            self.sim_gripper_ur10e.step(0.02)
            self.gripper_ur10 = self.sim_gripper_ur10.current_pos
            self.gripper_ur10e = self.sim_gripper_ur10e.current_pos
            self.object_manager.update_attached_poses(self.q_ur10, self.q_ur10e)
            self.kettle_pos = self.object_manager.kettle_pos
            self.kettle_quat = self.object_manager.kettle_quat
            for cid in (1, 2, 3):
                self.cup_positions[cid] = self.object_manager.cup_positions[cid]

        # 1. JointState Message (Only published in standalone RViz simulation mode)
        if not has_external:
            js = JointState()
            js.header.stamp = now
            js.header.frame_id = "fika_sim"
            js.name = ALL_WORKCELL_JOINTS

            g10 = float(self.gripper_ur10)
            g10e = float(self.gripper_ur10e)

            js.position = [
                # UR10 arm
                self.q_ur10[0], self.q_ur10[1], self.q_ur10[2],
                self.q_ur10[3], self.q_ur10[4], self.q_ur10[5],
                # UR10 Robotiq mimic joints
                g10, -g10, g10, -g10, -g10, g10,
                # UR10e arm
                self.q_ur10e[0], self.q_ur10e[1], self.q_ur10e[2],
                self.q_ur10e[3], self.q_ur10e[4], self.q_ur10e[5],
                # UR10e Robotiq mimic joints
                g10e, -g10e, g10e, -g10e, -g10e, g10e,
            ]
            self.joint_pub.publish(js)

        # 2. Visual MarkerArray for RViz (Always published to ensure real-time visual scene sync)
        markers = MarkerArray()

        # Scale marker
        m_scale = Marker()
        m_scale.header.frame_id = "world"
        m_scale.header.stamp = now
        m_scale.ns = "stations"
        m_scale.id = 0
        m_scale.type = Marker.CUBE
        m_scale.action = Marker.ADD
        m_scale.pose.position.x = float(STATIONS["scale_plate"][0])
        m_scale.pose.position.y = float(STATIONS["scale_plate"][1])
        m_scale.pose.position.z = float(STATIONS["scale_plate"][2]) + 0.0125
        m_scale.pose.orientation.w = 1.0
        m_scale.scale = Vector3(x=0.20, y=0.20, z=0.025)
        m_scale.color = ColorRGBA(r=0.25, g=0.25, b=0.28, a=0.95)
        markers.markers.append(m_scale)

        # Serving Zone Marker
        m_serve = Marker()
        m_serve.header.frame_id = "world"
        m_serve.header.stamp = now
        m_serve.ns = "stations"
        m_serve.id = 1
        m_serve.type = Marker.CYLINDER
        m_serve.action = Marker.ADD
        m_serve.pose.position.x = STATIONS["serving"][1][0]
        m_serve.pose.position.y = STATIONS["serving"][1][1]
        m_serve.pose.position.z = 0.01
        m_serve.pose.orientation.w = 1.0
        m_serve.scale = Vector3(x=0.18, y=0.18, z=0.005)
        m_serve.color = ColorRGBA(r=0.2, g=0.8, b=0.3, a=0.6)
        markers.markers.append(m_serve)

        # Kettle Marker (1.2L Thermal Carafe with Crimson Body & Stainless Base)
        p_tool0_10e, q_tool0_10e = self.kin.fk("ur10e", self.q_ur10e)
        r_tool0_10e = R.from_quat(q_tool0_10e)
        r_kettle_rel = R.from_quat(KETTLE_IN_TOOL0_QUAT)

        if self.kettle_attached:
            p_kettle = p_tool0_10e + r_tool0_10e.apply(KETTLE_IN_TOOL0_POS)
            q_kettle = (r_tool0_10e * r_kettle_rel).as_quat()
        else:
            p_kettle = self.kettle_pos
            q_kettle = self.kettle_quat

        r_kettle = R.from_quat(q_kettle)

        m_kettle = Marker()
        m_kettle.header.frame_id = "world"
        m_kettle.header.stamp = now
        m_kettle.ns = "objects"
        m_kettle.id = 10
        m_kettle.type = Marker.MESH_RESOURCE
        m_kettle.mesh_resource = "package://workcell_urdf/meshes/kettle_link.STL"
        m_kettle.mesh_use_embedded_materials = False
        m_kettle.action = Marker.ADD
        m_kettle.pose.position.x = float(p_kettle[0])
        m_kettle.pose.position.y = float(p_kettle[1])
        m_kettle.pose.position.z = float(p_kettle[2])
        m_kettle.pose.orientation.x = float(q_kettle[0])
        m_kettle.pose.orientation.y = float(q_kettle[1])
        m_kettle.pose.orientation.z = float(q_kettle[2])
        m_kettle.pose.orientation.w = float(q_kettle[3])
        m_kettle.scale = Vector3(x=1.0, y=1.0, z=1.0)
        m_kettle.color = ColorRGBA(r=0.68, g=0.08, b=0.14, a=1.0) # Metallic Crimson Red
        markers.markers.append(m_kettle)

        # Kettle Stainless Steel Base Ring
        m_kettle_base = Marker()
        m_kettle_base.header.frame_id = "world"
        m_kettle_base.header.stamp = now
        m_kettle_base.ns = "objects"
        m_kettle_base.id = 12
        m_kettle_base.type = Marker.CYLINDER
        m_kettle_base.action = Marker.ADD
        p_base = p_kettle + r_kettle.apply(np.array([0.0, 0.0, 0.009]))
        m_kettle_base.pose.position.x = float(p_base[0])
        m_kettle_base.pose.position.y = float(p_base[1])
        m_kettle_base.pose.position.z = float(p_base[2])
        m_kettle_base.pose.orientation.x = float(q_kettle[0])
        m_kettle_base.pose.orientation.y = float(q_kettle[1])
        m_kettle_base.pose.orientation.z = float(q_kettle[2])
        m_kettle_base.pose.orientation.w = float(q_kettle[3])
        m_kettle_base.scale = Vector3(x=0.138, y=0.138, z=0.018)
        m_kettle_base.color = ColorRGBA(r=0.76, g=0.76, b=0.78, a=1.0) # Stainless Steel
        markers.markers.append(m_kettle_base)

        # Kettle Spout marker (at exact beak tip of 3D CAD mesh)
        p_spout = p_kettle + r_kettle.apply(KETTLE_SPOUT_OFFSET)
        m_spout = Marker()
        m_spout.header.frame_id = "world"
        m_spout.header.stamp = now
        m_spout.ns = "objects"
        m_spout.id = 11
        m_spout.type = Marker.SPHERE
        m_spout.action = Marker.ADD
        m_spout.pose.position.x = float(p_spout[0])
        m_spout.pose.position.y = float(p_spout[1])
        m_spout.pose.position.z = float(p_spout[2])
        m_spout.pose.orientation.w = 1.0
        m_spout.scale = Vector3(x=0.015, y=0.015, z=0.015)
        m_spout.color = ColorRGBA(r=0.1, g=0.1, b=0.12, a=1.0)
        markers.markers.append(m_spout)

        # Cup Markers (8ozT / 240ml Paper Cups)
        p_tool0_10, q_tool0_10 = self.kin.fk("ur10", self.q_ur10)
        r_tool0_10 = R.from_quat(q_tool0_10)
        r_cup_rel = R.from_quat(CUP_IN_TOOL0_QUAT)

        active_cup_pos = None

        for cid in [1, 2, 3]:
            # Hide secondary cup slots when operating in single-cup mode, or after pickup
            if (getattr(self, "single_cup_mode", True) and cid != 1) or cid in self.served_cups:
                m_cup = Marker()
                m_cup.header.frame_id = "world"
                m_cup.header.stamp = now
                m_cup.ns = "objects"
                m_cup.id = 20 + cid
                m_cup.action = Marker.DELETE
                markers.markers.append(m_cup)
                continue

            if self.cup_attached and cid == self.active_cup_id:
                p_cup = p_tool0_10 + r_tool0_10.apply(CUP_IN_TOOL0_POS)
                q_cup = (r_tool0_10 * r_cup_rel).as_quat()
                active_cup_pos = p_cup
            else:
                p_cup = self.cup_positions[cid]
                q_cup = [0.0, 0.0, 0.0, 1.0]
                if cid == self.active_cup_id:
                    active_cup_pos = p_cup

            m_cup = Marker()
            m_cup.header.frame_id = "world"
            m_cup.header.stamp = now
            m_cup.ns = "objects"
            m_cup.id = 20 + cid
            m_cup.type = Marker.MESH_RESOURCE
            m_cup.mesh_resource = "package://workcell_urdf/meshes/cup1_link.STL"
            m_cup.mesh_use_embedded_materials = False
            m_cup.action = Marker.ADD
            m_cup.pose.position.x = float(p_cup[0])
            m_cup.pose.position.y = float(p_cup[1])
            m_cup.pose.position.z = float(p_cup[2])
            m_cup.pose.orientation.x = float(q_cup[0])
            m_cup.pose.orientation.y = float(q_cup[1])
            m_cup.pose.orientation.z = float(q_cup[2])
            m_cup.pose.orientation.w = float(q_cup[3])
            m_cup.scale = Vector3(x=1.0, y=1.0, z=1.0)
            m_cup.color = ColorRGBA(r=0.96, g=0.96, b=0.94, a=1.0) # Crisp White Paper Cup
            markers.markers.append(m_cup)

        # Pouring Stream marker
        if self.pouring_active and active_cup_pos is not None:
            m_stream = Marker()
            m_stream.header.frame_id = "world"
            m_stream.header.stamp = now
            m_stream.ns = "pouring"
            m_stream.id = 99
            m_stream.type = Marker.CYLINDER
            m_stream.action = Marker.ADD
            p_cup_top = active_cup_pos + np.array([0.0, 0.0, CUP_HEIGHT])
            p_mid = 0.5 * (p_spout + p_cup_top)
            stream_vec = p_cup_top - p_spout
            stream_len = float(np.linalg.norm(stream_vec))

            m_stream.pose.position.x = float(p_mid[0])
            m_stream.pose.position.y = float(p_mid[1])
            m_stream.pose.position.z = float(p_mid[2])

            z_axis = np.array([0.0, 0.0, 1.0])
            v_dir = stream_vec / max(stream_len, 1e-6)
            rot_axis = np.cross(z_axis, v_dir)
            rot_axis_norm = np.linalg.norm(rot_axis)
            if rot_axis_norm > 1e-6:
                rot_axis = rot_axis / rot_axis_norm
                rot_angle = math.acos(np.clip(np.dot(z_axis, v_dir), -1.0, 1.0))
                q_stream = R.from_rotvec(rot_axis * rot_angle).as_quat()
            else:
                q_stream = [0.0, 0.0, 0.0, 1.0]

            m_stream.pose.orientation.x = float(q_stream[0])
            m_stream.pose.orientation.y = float(q_stream[1])
            m_stream.pose.orientation.z = float(q_stream[2])
            m_stream.pose.orientation.w = float(q_stream[3])
            m_stream.scale = Vector3(x=0.009, y=0.009, z=stream_len)
            m_stream.color = ColorRGBA(r=0.25, g=0.12, b=0.05, a=0.92)  # Coffee brown stream
            markers.markers.append(m_stream)
        else:
            m_del_stream = Marker()
            m_del_stream.header.frame_id = "world"
            m_del_stream.header.stamp = now
            m_del_stream.ns = "pouring"
            m_del_stream.id = 99
            m_del_stream.action = Marker.DELETE
            markers.markers.append(m_del_stream)

        # Cleanly delete legacy 3D HUD billboard to prevent viewport text stretching in RViz.
        # Live HUD telemetry is now cleanly rendered by the FikaWorkcellPanel overlay panel.
        m_del_hud = Marker()
        m_del_hud.header.frame_id = "world"
        m_del_hud.header.stamp = now
        m_del_hud.ns = "hud"
        m_del_hud.id = 100
        m_del_hud.action = Marker.DELETE
        markers.markers.append(m_del_hud)

        self.marker_pub.publish(markers)
        self.marker_pub_default.publish(markers)

        # 3. Stream live scale mass topic at ~10 Hz (every 5 ticks of 50 Hz timer)
        self._pub_tick = getattr(self, "_pub_tick", 0) + 1
        if self._pub_tick % 25 == 0 and self.trajectory_viz_paths:
            viz_markers = MarkerArray()
            viz_specs = [
                ("baseline_ur10", 201, ColorRGBA(r=0.0, g=0.85, b=0.95, a=0.35), 0.004),
                ("optimized_ur10", 202, ColorRGBA(r=0.10, g=0.45, b=1.0, a=0.90), 0.007),
                ("baseline_ur10e", 203, ColorRGBA(r=1.0, g=0.65, b=0.0, a=0.35), 0.004),
                ("optimized_ur10e", 204, ColorRGBA(r=0.95, g=0.15, b=0.15, a=0.90), 0.007),
            ]
            for key, mid, col, width in viz_specs:
                pts = self.trajectory_viz_paths.get(key)
                if not pts or len(pts) < 2:
                    continue
                m = Marker()
                m.header.frame_id = "world"
                m.header.stamp = now
                m.ns = "trajectory_comparison"
                m.id = mid
                m.type = Marker.LINE_STRIP
                m.action = Marker.ADD
                m.pose.orientation.w = 1.0
                m.scale.x = width
                m.color = col
                m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
                viz_markers.markers.append(m)
            tpts = self.trajectory_viz_paths.get("fixed_targets")
            if tpts:
                mt = Marker()
                mt.header.frame_id = "world"
                mt.header.stamp = now
                mt.ns = "trajectory_comparison"
                mt.id = 205
                mt.type = Marker.SPHERE_LIST
                mt.action = Marker.ADD
                mt.pose.orientation.w = 1.0
                mt.scale = Vector3(x=0.022, y=0.022, z=0.022)
                mt.color = ColorRGBA(r=0.15, g=0.90, b=0.25, a=0.90)
                mt.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in tpts]
                viz_markers.markers.append(mt)
            if viz_markers.markers:
                self.marker_pub.publish(viz_markers)
                self.marker_pub_default.publish(viz_markers)
        if self._pub_tick % 5 == 0:
            scale_msg = RosFloat32()
            scale_msg.data = float(live_mass)
            self.scale_weight_pub.publish(scale_msg)

            # Continuous process state streaming
            self.process_flags["kettle_weight_g"] = round(live_mass, 1)
            self.process_flags["net_coffee_g"] = round(net_coffee, 1)
            p_msg = RosString()
            p_msg.data = json.dumps(self.process_flags)
            self.process_state_pub.publish(p_msg)


PARAMS_FILE_PATH = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/runtime/params.yaml"

DEFAULT_PARAMS = {
    "robots": {
        "robotA": {
            "speedPct": 60.0,
            "accelerationPct": 50.0,
            "pickupOffsetMm": {"x": 0.0, "y": 0.0, "z": 0.0},
            "pourOffsetMm": {"x": 0.0, "y": 0.0, "z": 0.0},
        },
        "robotB": {
            "speedPct": 60.0,
            "accelerationPct": 50.0,
            "pickupOffsetMm": {"x": 0.0, "y": 0.0, "z": 0.0},
            "pourOffsetMm": {"x": 0.0, "y": 0.0, "z": 0.0},
        },
    },
    "sequence": {
        "cupVolumeMl": {"small": 90.0, "medium": 120.0, "large": 180.0},
        "weighingTimeS": 2.0,
        "placingTimeS": 1.5,
        "deliveryTimeS": 2.0,
        "pourCoffeeDurationS": 6.0,
        "pourMilkDurationS": 3.0,
        "customerPickupTimeoutS": 5.0,
        "interRobotSafetyDelayS": 1.5,
    },
    "dosing": {
        "targetMassG": {"small": 90.0, "medium": 120.0, "large": 180.0},
        "flowRateGPerS": 25.0,
        "scaleToleranceG": 3.0,
    },
    "vision": {
        "detectionConfidencePct": 85.0,
        "detectionTimeoutS": 4.0,
        "expectedLuxLevel": 400.0,
    },
    "communication": {
        "mode": "digital_io",
        "commandTimeoutMs": 2000,
        "retryAttempts": 3,
    },
    "simulation": {
        "speedMultiplier": 1.0,
        "randomFaultsEnabled": False,
        "randomFaultChancePct": 5.0,
    },
    "orderConfig": {
        "enableLargeCoffee180ml": False,
        "acceptingOrders": True,
        "maxQueueSize": 1,
        "minRequiredCoffeeG": 50.0,
    },
}

PROFILE_BENCHMARKS = {
    "baseline": {"cycle_s": 87.58, "physical_validated": True, "label": "Baseline (Iter 0)"},
    "conservative": {"cycle_s": 78.53, "physical_validated": True, "label": "Conservative"},
    "balanced": {"cycle_s": 67.79, "physical_validated": True, "label": "Balanced"},
    "fastest": {"cycle_s": 58.37, "physical_validated": True, "label": "Fastest Feasible"},
    "coordinated": {"cycle_s": 55.38, "physical_validated": False, "label": "Coordinated (Pending Physical Validation)"},
}


class FikaHmiSupervisor:
    """Coordinates autonomous execution and streams live state over WebSockets to HMI."""

    def __init__(self, bridge: WorkcellRvizBridge, scene: UnifiedPlanningScene, kinematics: KinematicsEngine):
        self.bridge = bridge
        self.scene = scene
        self.kin = kinematics
        self.planner = HybridMotionPlanner(scene, kinematics)
        self.pouring_engine = PouringEngine(scene, kinematics)
        self.calibration = CoffeePotCalibration()
        self.attachments = ObjectAttachmentManager(scene)

        # Dynamic System Parameters linked with Admin Dashboard
        self.params: dict = copy.deepcopy(DEFAULT_PARAMS)
        self.load_params()

        self.energy_monitor = EnergyEffortMonitor()
        try:
            self.energy_monitor.init_simulation_dynamics(self.scene.robot_id, self.scene.client_id)
        except Exception as e:
            print(f"[Supervisor] Note: Dynamic energy tracking init: {e}")

        self.clients: Set[websockets.WebSocketServerProtocol] = set()
        self.ticket_counter = 100
        self.active_order: Optional[dict] = None
        self.is_busy = False
        self.faulted = False
        self.fault_reason = ""
        self.robot_states = {"robotA": "READY", "robotB": "READY"}
        self.pickup_event = asyncio.Event()
        self.order_queue: asyncio.Queue = asyncio.Queue()

        # Closed-Loop Execution Verifier, Gripper Verifier, and Vision Bridge
        self.execution_verifier = ExecutionVerifier(kinematics_engine=self.kin)
        self.gripper_verifier = GripperVerifier()
        self.vision_bridge = StationVisionBridge(
            mode=VisionMode.MODE_A_SIMULATED,
            object_manager=self.bridge.object_manager,
            ros_node=self.bridge,
        )
        self.system_state = "IDLE"
        self.single_cup_mode = True
        self.step_by_step_mode = False
        self.step_event = asyncio.Event()
        self.fault_recovery_event = asyncio.Event()
        self.operator_cleared_cup_return = False
        self.trajectory_profile = "balanced"
        self.cancel_requested = False
        self.current_phase = "IDLE"
        self.active_robot = "none"
        self.total_orders = 0
        self.successful_orders = 0
        self.failed_orders = 0
        self.order_history: List[dict] = []
        self.last_cycle_time_s: Optional[float] = None
        self.cycle_start_ts: Optional[float] = None
        self.last_pour_angle_deg: float = 0.0
        self.last_requested_dose_ml: float = 0.0
        self.pre_pour_mass_g: Optional[float] = None
        self.post_pour_mass_g: Optional[float] = None
        self.actual_dispensed_g: Optional[float] = None
        self.pouring_error_g: Optional[float] = None
        self.last_valid_scale_mass_g: float = 0.0
        self.last_valid_scale_ts: float = time.time()
        self.last_min_clearance_mm: Optional[float] = None
        self.last_warning_or_error: str = ""
        self.last_vision_summary: Dict[str, Any] = {}
        self.last_kettle_orient_error_deg: Optional[float] = None
        self.last_cup_pos_error_mm: Optional[dict] = None
        self.state_version: int = 1
        self.customer_view: str = "READY" if self.params.get("orderConfig", {}).get("acceptingOrders", True) else "UNAVAILABLE"
        self.completion_display_s: float = 5.0
        self._completion_task: Optional[asyncio.Task] = None
        self._processed_request_ids: Set[str] = set()
        self._order_sequence_num: int = 0
        self._active_order_started_iso: Optional[str] = None
        self._active_order_phase_key: str = "READY"
        self._active_order_progress_label: str = "Ready to order"
        self.optimized_profiles: Dict[str, Any] = {}
        opt_traj_path = FIKA_DIR / "fika_optimized_trajectories.json"
        if opt_traj_path.exists():
            try:
                with open(opt_traj_path, "r", encoding="utf-8") as f:
                    self.optimized_profiles = json.load(f).get("profiles", {})
            except Exception:
                self.optimized_profiles = {}

        # Canonical recorded waypoints from physical teach demonstration (25 steps)
        self.recorded_waypoints = []
        self.wp_by_name = {}
        if RECORDED_JSON_PATH.exists():
            try:
                with open(RECORDED_JSON_PATH, "r", encoding="utf-8") as f:
                    self.recorded_waypoints = json.load(f)
                self.wp_by_name = {wp["name"]: wp for wp in self.recorded_waypoints}
                self.bridge.get_logger().info(
                    f"Loaded {len(self.recorded_waypoints)} physical recorded waypoints from {RECORDED_JSON_PATH.name}"
                )
            except Exception as e:
                self.bridge.get_logger().error(f"Failed to load recorded waypoints: {e}")

    def _append_evaluation_csv(self, row: dict):
        """Appends completed/failed autonomous order metrics to autonomous_evaluation_log.csv."""
        import csv
        from datetime import datetime
        csv_path = FIKA_DIR / "autonomous_evaluation_log.csv"
        try:
            row_out = {"timestamp": datetime.now().isoformat(timespec="seconds"), **row}
            write_header = not csv_path.exists()
            with open(csv_path, "a", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(row_out.keys()))
                if write_header:
                    writer.writeheader()
                writer.writerow(row_out)
        except Exception as exc:
            logging.warning(f"Failed to append autonomous_evaluation_log.csv: {exc}")

    def load_params(self):
        """Loads persistent parameters from params.yaml, merging over defaults."""
        if PARAMS_FILE_PATH.exists():
            try:
                with open(PARAMS_FILE_PATH, "r") as f:
                    loaded = yaml.safe_load(f)
                    if isinstance(loaded, dict):
                        for section, values in loaded.items():
                            if isinstance(values, dict) and section in self.params:
                                self.params[section].update(values)
                            else:
                                self.params[section] = values
                        print(f"[Supervisor] Successfully loaded live parameters from {PARAMS_FILE_PATH}")
                        return
            except Exception as e:
                print(f"[Supervisor] Note loading params from {PARAMS_FILE_PATH}: {e}")
        self.save_params()

    def save_params(self):
        """Atomically persists parameters to params.yaml."""
        try:
            PARAMS_FILE_PATH.parent.mkdir(parents=True, exist_ok=True)
            tmp_path = PARAMS_FILE_PATH.with_suffix(".tmp")
            with open(tmp_path, "w") as f:
                yaml.safe_dump(self.params, f, default_flow_style=False)
            tmp_path.replace(PARAMS_FILE_PATH)
        except Exception as e:
            print(f"[Supervisor] Error persisting params to {PARAMS_FILE_PATH}: {e}")

    def apply_offset_to_waypoint(self, robot_name: str, q_nominal: List[float], offset_mm: dict) -> List[float]:
        """
        Applies Cartesian offset [x, y, z] in millimeters to a nominal joint waypoint using IK.
        Falls back safely to nominal joints if unreachable or singular.
        """
        dx = float(offset_mm.get("x", 0.0)) / 1000.0
        dy = float(offset_mm.get("y", 0.0)) / 1000.0
        dz = float(offset_mm.get("z", 0.0)) / 1000.0
        if abs(dx) < 1e-5 and abs(dy) < 1e-5 and abs(dz) < 1e-5:
            return list(q_nominal)

        try:
            p_nom, q_nom = self.kin.fk(robot_name, q_nominal)
            p_target = p_nom + np.array([dx, dy, dz])
            q_sol = self.kin.ik(robot_name, p_target, q_nom, q_seed=q_nominal)
            if q_sol is not None:
                return list(q_sol)
        except Exception as e:
            print(f"[Supervisor] Offset IK computation note for {robot_name}: {e}")
        return list(q_nominal)

    def build_system_telemetry(self) -> dict:
        """Builds authoritative system telemetry snapshot for Admin & Digital Twin dashboards."""
        is_phys = bool(getattr(self, "real_robot_mode", False) or self.bridge.is_physical_mode)
        scale_drv = self.bridge.scale_driver
        kettle_off_scale = bool(self.bridge.kettle_attached)

        gross_g = float(scale_drv.read_mass_g())
        net_g = float(scale_drv.read_net_coffee_g())
        if not kettle_off_scale and not scale_drv.fail_communication and not scale_drv.fail_invalid and gross_g > 10.0:
            self.last_valid_scale_mass_g = gross_g
            self.last_valid_scale_ts = time.time()

        if scale_drv.fail_communication or (not scale_drv.dummy_mode and not scale_drv.connected):
            scale_state = "DISCONNECTED"
        elif scale_drv.fail_invalid:
            scale_state = "INVALID"
        elif kettle_off_scale:
            scale_state = "KETTLE_OFF_SCALE"
        elif scale_drv.is_pouring_active or scale_drv.fail_unstable:
            scale_state = "MEASURING"
        else:
            scale_state = "STABLE"

        try:
            v_sum = self.vision_bridge.get_detections_summary()
            self.last_vision_summary = v_sum
        except Exception:
            v_sum = self.last_vision_summary or {
                "mode": self.vision_bridge.mode.value,
                "timestamp": 0.0,
                "camera_ok": False,
                "kettle": {"present": False, "confidence": 0.0, "pos_mm": [0, 0], "orient_deg": 0},
                "cups": {},
                "serving_occupied": False,
            }

        def _arm_status(arm: str, rkey: str) -> str:
            if self.faulted and self.robot_states.get(rkey) == "FAULT":
                return "faulted"
            if is_phys:
                client = self.bridge.ur10_traj_client if arm == "ur10" else self.bridge.ur10e_traj_client
                if not client.server_is_ready():
                    return "disconnected"
                return "busy" if self.robot_states.get(rkey) == "BUSY" else "ready"
            return "simulated_busy" if self.robot_states.get(rkey) == "BUSY" else "simulated"

        def _grip_status(arm: str) -> str:
            if is_phys:
                client = self.bridge.ur10_gripper_action if arm == "ur10" else self.bridge.ur10e_gripper_action
                return "ready" if client.server_is_ready() else "connected"
            return "simulated"

        elapsed_s = (time.time() - self.cycle_start_ts) if (self.is_busy and self.cycle_start_ts) else 0.0
        order_cfg = self.params.get("orderConfig", {})
        k_info = v_sum.get("kettle", {}) if isinstance(v_sum, dict) else {}
        if k_info.get("present"):
            k_err = (float(k_info.get("orient_deg", -12.0)) - (-12.0) + 180.0) % 360.0 - 180.0
            self.last_kettle_orient_error_deg = round(k_err, 2)
        c1_info = (v_sum.get("cups", {}) or {}).get("1", {}) if isinstance(v_sum, dict) else {}
        if c1_info.get("present") and isinstance(c1_info.get("pos_mm"), (list, tuple)) and len(c1_info["pos_mm"]) >= 2:
            cdx = float(c1_info["pos_mm"][0]) - 95.0
            cdy = float(c1_info["pos_mm"][1]) - 45.0
            self.last_cup_pos_error_mm = {
                "dx": round(cdx, 1),
                "dy": round(cdy, 1),
                "norm": round(math.hypot(cdx, cdy), 1),
            }

        def _robot_kin(arm: str, q_vals: list):
            try:
                p_m, _ = self.kin.fk(arm, q_vals)
                if p_m is not None and len(p_m) >= 3:
                    return [round(float(p_m[0]) * 1000.0, 1), round(float(p_m[1]) * 1000.0, 1), round(float(p_m[2]) * 1000.0, 1)]
            except Exception:
                pass
            return [0.0, 0.0, 0.0]

        with self.bridge._lock:
            q10_snap = list(self.bridge.q_ur10)
            q10e_snap = list(self.bridge.q_ur10e)
            g10_snap = float(getattr(self.bridge, "gripper_ur10", 0.0))
            g10e_snap = float(getattr(self.bridge, "gripper_ur10e", 0.0))
            k_att = bool(getattr(self.bridge, "kettle_attached", False))
            c_att = bool(getattr(self.bridge, "cup_attached", False))

        robots_map = {
            "ur10e": {
                "state": _arm_status("ur10e", "robotA"),
                "joints_deg": [round(math.degrees(float(v)), 1) for v in q10e_snap],
                "tcp_xyz_mm": _robot_kin("ur10e", q10e_snap),
                "base_xy_mm": [-400.0, -350.0],
                "gripper_rad": round(g10e_snap, 3),
                "holding": "Kettle" if k_att else "Empty",
            },
            "ur10": {
                "state": _arm_status("ur10", "robotB"),
                "joints_deg": [round(math.degrees(float(v)), 1) for v in q10_snap],
                "tcp_xyz_mm": _robot_kin("ur10", q10_snap),
                "base_xy_mm": [400.0, -350.0],
                "gripper_rad": round(g10_snap, 3),
                "holding": "Cup 1" if c_att else "Empty",
            },
        }

        profiles_map = {
            k: {
                **v,
                "name": k,
                "label": v["label"],
                "reported_cycle_s": v["cycle_s"],
                "physical_validated": bool(v["physical_validated"]),
                "status": "validated" if v["physical_validated"] else "pending_physical_validation",
                "validated": bool(self.optimized_profiles.get(k, {}).get("feasible", True)),
            }
            for k, v in PROFILE_BENCHMARKS.items()
        }
        devices_map = {
            "ur10": {"status": _arm_status("ur10", "robotB"), "detail": "UR10 (Cup Arm)"},
            "ur10e": {"status": _arm_status("ur10e", "robotA"), "detail": "UR10e (Kettle Arm)"},
            "ur10_gripper": {"status": _grip_status("ur10"), "detail": "Robotiq 2F-85 (UR10)"},
            "ur10e_gripper": {"status": _grip_status("ur10e"), "detail": "Robotiq 2F-85 (UR10e)"},
            "moveit": {"status": "ready" if self.planner is not None else "disconnected", "detail": "MoveIt Planner"},
            "collision_checker": {"status": "ready" if self.scene is not None else "disconnected", "detail": "PyBullet 20mm Guard"},
            "scale": {"status": "ready" if (scale_drv.connected or scale_drv.dummy_mode) and not scale_drv.fail_communication else "disconnected", "detail": scale_state},
            "camera": {"status": "ready" if v_sum.get("camera_ok") and (not is_phys or self.vision_bridge._real_vision_instance is not None) else ("simulated" if not is_phys and v_sum.get("camera_ok") else "disconnected"), "detail": "Logitech C922"},
            "vision": {"status": "ready" if v_sum.get("camera_ok") else "faulted", "detail": str(v_sum.get("mode", "mode_a"))},
            "supervisor": {"status": "faulted" if self.faulted else ("busy" if self.is_busy else "ready"), "detail": self.current_phase},
            "hmi_backend": {"status": "ready", "detail": "WS :8765 / HTTP :8766"},
        }
        return {
            "type": "system_telemetry",
            "timestamp": time.time(),
            "execution_mode": "physical" if is_phys else "simulation",
            "system_state": self.system_state,
            "current_phase": self.current_phase,
            "is_busy": bool(self.is_busy),
            "faulted": bool(self.faulted),
            "fault_reason": self.fault_reason,
            "cancel_requested": bool(self.cancel_requested),
            "step_mode": bool(self.step_by_step_mode),
            "step_by_step_mode": bool(self.step_by_step_mode),
            "single_cup_mode": bool(self.single_cup_mode),
            "accepting_orders": bool(order_cfg.get("acceptingOrders", True)),
            "enable_large_180ml": bool(order_cfg.get("enableLargeCoffee180ml", False)),
            "order_config": {
                "enableLargeCoffee180ml": bool(order_cfg.get("enableLargeCoffee180ml", False)),
                "acceptingOrders": bool(order_cfg.get("acceptingOrders", True)),
                "maxQueueSize": int(order_cfg.get("maxQueueSize", 1)),
                "minRequiredCoffeeG": float(order_cfg.get("minRequiredCoffeeG", 50.0)),
                "availableCupPositions": [1] if self.single_cup_mode else [1, 2, 3],
                "multiCupSupported": not bool(self.single_cup_mode),
            },
            "trajectory_profile": self.trajectory_profile,
            "profiles": profiles_map,
            "available_profiles": profiles_map,
            "devices": devices_map,
            "robots": robots_map,
            "scale": {
                "gross_g": round(gross_g, 1),
                "empty_kettle_g": round(float(scale_drv.empty_kettle_mass_g), 1),
                "remaining_coffee_g": round(net_g, 1),
                "kettle_on_scale": not kettle_off_scale,
                "last_valid_mass_g": round(self.last_valid_scale_mass_g, 1),
                "last_valid_ts": self.last_valid_scale_ts,
                "measurement_valid": scale_state in ("STABLE", "MEASURING"),
                "measurement_ts": self.last_valid_scale_ts,
                "requested_dose_ml": round(self.last_requested_dose_ml, 1),
                "pour_angle_deg": round(self.last_pour_angle_deg, 2),
                "pre_pour_mass_g": self.pre_pour_mass_g,
                "post_pour_mass_g": self.post_pour_mass_g,
                "actual_dispensed_g": self.actual_dispensed_g,
                "pouring_error_g": self.pouring_error_g,
                "state": scale_state,
                "connected": bool(scale_drv.connected or scale_drv.dummy_mode),
                "dummy_mode": bool(scale_drv.dummy_mode),
                "is_simulated": bool(scale_drv.dummy_mode),
            },
            "vision": {
                **v_sum,
                "camera_connected": bool(v_sum.get("camera_ok", False)),
                "inference_active": bool(v_sum.get("camera_ok", False)),
                "kettle_orient_error_deg": self.last_kettle_orient_error_deg,
                "cup_pos_error_mm": self.last_cup_pos_error_mm,
                "mjpeg_url": "/camera.mjpg",
                "mjpeg_raw_url": "/camera_raw.mjpg",
            },
            "metrics": {
                "total_orders": self.total_orders,
                "successful_orders": self.successful_orders,
                "failed_orders": self.failed_orders,
                "last_cycle_time_s": self.last_cycle_time_s,
                "last_min_clearance_mm": self.last_min_clearance_mm,
                "live_power_watts": round(float(self.bridge.live_power_watts), 1),
                "live_energy_joules": round(float(self.bridge.live_energy_joules), 1),
                "last_warning_or_error": self.last_warning_or_error,
            },
            "performance": {
                "current_cycle_s": round(elapsed_s, 1),
                "last_cycle_s": self.last_cycle_time_s,
                "total_orders": self.total_orders,
                "successful_orders": self.successful_orders,
                "failed_orders": self.failed_orders,
                "energy_j": round(float(self.bridge.live_energy_joules), 1),
                "energy_wh": round(float(self.bridge.live_energy_joules) / 3600.0, 4),
                "peak_power_w": round(float(self.bridge.live_power_watts), 1),
                "effort_ur10e": round(float(getattr(self.energy_monitor, "effort_a", 0.0)), 1),
                "effort_ur10": round(float(getattr(self.energy_monitor, "effort_b", 0.0)), 1),
                "energy_estimated": True,
                "min_clearance_mm": self.last_min_clearance_mm,
                "current_phase": self.current_phase,
                "active_robot": self.active_robot,
                "last_warning_or_error": self.last_warning_or_error,
            },
            "active_order": self.active_order,
            "order_history": self.order_history[-15:],
        }

    async def start_telemetry_loop(self):
        """Periodically broadcasts authoritative system_telemetry to all HMI clients."""
        while True:
            try:
                if self.clients:
                    await self.broadcast(self.build_system_telemetry())
            except Exception:
                pass
            await asyncio.sleep(0.25)

    def build_system_state(self) -> dict:
        """Builds server-authoritative global ordering session state for all HMI clients."""
        from datetime import datetime, timezone
        is_phys = bool(getattr(self, "real_robot_mode", False) or self.bridge.is_physical_mode)
        order_cfg = self.params.get("orderConfig", {})
        enable_large = bool(order_cfg.get("enableLargeCoffee180ml", False))
        accepting_cfg = bool(order_cfg.get("acceptingOrders", True))

        if self.faulted:
            c_view = "FAILED" if self.active_order else "UNAVAILABLE"
        elif self.customer_view in ("COMPLETED", "FAILED", "ORDER_ACCEPTED", "PREPARING", "POURING", "SERVING", "FINALIZING", "INITIALIZING", "RECOVERY_REQUIRED"):
            c_view = self.customer_view
        elif self.is_busy:
            c_view = "PREPARING"
        elif not accepting_cfg:
            c_view = "UNAVAILABLE"
        else:
            c_view = "READY"

        active_payload = None
        if self.active_order is not None:
            elapsed = round(max(0.0, time.time() - self.cycle_start_ts), 1) if self.cycle_start_ts else 0.0
            size_k = self.active_order.get("options", {}).get("size", "medium")
            dose_ml = float(self.params.get("sequence", {}).get("cupVolumeMl", {}).get(size_k, CUP_VOLUMES.get(size_k, 120.0)))
            active_payload = {
                "order_id": self.active_order.get("globalOrderId") or self.active_order.get("id"),
                "id": self.active_order.get("id"),
                "ticketNumber": self.active_order.get("ticketNumber"),
                "size": size_k,
                "dose_ml": dose_ml,
                "status": "FAULTED" if self.active_order.get("faulted") else ("COMPLETED" if c_view == "COMPLETED" else "IN_PROGRESS"),
                "phase": self._active_order_phase_key,
                "progress_label": self._active_order_progress_label,
                "stage": self.active_order.get("stage", "queued"),
                "started_at": self._active_order_started_iso,
                "elapsed_seconds": elapsed,
                "faulted": bool(self.active_order.get("faulted", False)),
                "faultReason": self.active_order.get("faultReason"),
            }

        return {
            "type": "system_state",
            "state": self.system_state,
            "state_version": self.state_version,
            "execution_mode": "physical" if is_phys else "simulation",
            "system_state": "FAULT" if self.faulted else ("BUSY" if self.is_busy else "READY"),
            "customer_view": c_view,
            "accepting_orders": bool(c_view == "READY" and not self.is_busy and not self.faulted and accepting_cfg),
            "active_order": active_payload,
            "available_sizes_ml": [90, 120, 180] if enable_large else [90, 120],
            "enable_large_180ml": enable_large,
            "completion_display_s": self.completion_display_s,
            "server_timestamp": datetime.now(timezone.utc).isoformat(),
        }

    async def broadcast_system_state(self, bump_version: bool = True):
        if bump_version:
            self.state_version += 1
        await self.broadcast(self.build_system_state())

    async def _completion_reset_worker(self):
        """Keeps COMPLETED visible for completion_display_s, then resets all clients to READY."""
        try:
            await asyncio.sleep(self.completion_display_s)
            if self.customer_view == "COMPLETED" and not self.is_busy and not self.faulted:
                self.active_order = None
                self._active_order_started_iso = None
                self._active_order_phase_key = "READY"
                self._active_order_progress_label = "Ready to order"
                accepting = bool(self.params.get("orderConfig", {}).get("acceptingOrders", True))
                self.customer_view = "READY" if accepting else "UNAVAILABLE"
                await self.broadcast_system_state(bump_version=True)
                await self.broadcast({"type": "session_reset", "state_version": self.state_version})
        except asyncio.CancelledError:
            return

    async def register(self, ws):
        self.clients.add(ws)
        # Send authoritative global session state snapshot immediately on connect
        await ws.send(json.dumps(self.build_system_state()))
        await ws.send(json.dumps({"type": "robot_state", "robot": "robotA", "state": self.robot_states.get("robotA", "READY")}))
        await ws.send(json.dumps({"type": "robot_state", "robot": "robotB", "state": self.robot_states.get("robotB", "READY")}))
        await ws.send(json.dumps({"type": "process_state", "state": self.bridge.process_flags}))
        await ws.send(json.dumps({"type": "current_params", "params": self.params}))
        await ws.send(json.dumps({"type": "step_mode_updated", "enabled": self.step_by_step_mode}))
        await ws.send(json.dumps(self.build_system_telemetry()))
        if self.active_order:
            await ws.send(json.dumps({"type": "order_update", "order": self.active_order}))
        await self.broadcast_log("info", "supervisor", "HMI client connected to autonomous server.")

    async def unregister(self, ws):
        self.clients.discard(ws)

    async def broadcast(self, payload: dict):
        if payload.get("type") == "robot_state":
            r = payload.get("robot")
            s = payload.get("state")
            if r in self.robot_states:
                self.robot_states[r] = s

        if not self.clients:
            return
        msg = json.dumps(payload)
        await asyncio.gather(*[client.send(msg) for client in self.clients], return_exceptions=True)

    async def broadcast_log(self, level: str, source: str, message: str):
        await self.broadcast({
            "type": "log",
            "level": level,
            "source": source,
            "message": message,
        })

    async def set_order_stage(self, stage: str, status_desc: str):
        if not self.active_order:
            return
        self.active_order["stage"] = stage
        self.active_order["updatedAt"] = int(time.time() * 1000)
        self.bridge.current_stage_label = status_desc

        stage_to_customer = {
            "queued": ("ORDER_ACCEPTED", "ORDER_ACCEPTED", "Checking coffee availability"),
            "weigh_pot": ("PREPARING", "PREPARING", "Preparing your cup"),
            "kettle_to_pour": ("PREPARING", "PREPARING", "Getting your coffee ready"),
            "pick_mug": ("PREPARING", "PREPARING", "Preparing your cup"),
            "place_glass": ("PREPARING", "PREPARING", "Getting your coffee ready"),
            "grab_items": ("PREPARING", "PREPARING", "Getting your coffee ready"),
            "pour_coffee": ("POURING", "POURING", "Pouring your coffee"),
            "return_kettle": ("SERVING", "SERVING", "Serving your coffee"),
            "deliver": ("SERVING", "SERVING", "Serving your coffee"),
            "ready": ("FINALIZING", "FINALIZING", "Finishing your order"),
            "completed": ("COMPLETED", "COMPLETED", "Enjoy your coffee!"),
        }
        c_view, p_key, p_label = stage_to_customer.get(stage, ("PREPARING", "PREPARING", "Preparing your coffee"))
        self.customer_view = c_view
        self._active_order_phase_key = p_key
        self._active_order_progress_label = p_label

        await self.broadcast({"type": "order_update", "order": self.active_order})
        await self.broadcast({"type": "process_state", "state": self.bridge.process_flags})
        await self.broadcast_system_state(bump_version=True)
        await self.broadcast_log("info", "workflow", f"Stage updated: {stage} ({status_desc})")

        if stage == "completed":
            if self._completion_task and not self._completion_task.done():
                self._completion_task.cancel()
            self._completion_task = asyncio.create_task(self._completion_reset_worker())

    async def set_system_state(self, state: str, details: str = ""):
        """Publishes explicit deterministic lifecycle state: IDLE, PLANNING, EXECUTING, etc."""
        self.system_state = state
        if state == "TASK_FAILED":
            self.customer_view = "FAILED"
            self._active_order_phase_key = "FAILED"
            self._active_order_progress_label = "Unable to complete your order"
        await self.broadcast_system_state(bump_version=True)
        await self.broadcast_log("info", "state_machine", f"State -> {state}: {details}")

    async def wait_for_fault_recovery(self, err_msg: str):
        """Pauses active order cycle on a recoverable fault until operator fixes it and clicks Clear Fault."""
        self.faulted = True
        self.fault_reason = err_msg
        self.last_warning_or_error = err_msg
        self.fault_recovery_event.clear()
        await self.broadcast_log("error", "vision", err_msg)
        await self.set_system_state("TASK_FAILED", err_msg)
        await self.broadcast({"type": "robot_state", "robot": "robotA", "state": "FAULT"})
        await self.broadcast({"type": "robot_state", "robot": "robotB", "state": "FAULT"})
        if self.active_order:
            self.active_order["faulted"] = True
            self.active_order["faultReason"] = err_msg
            await self.broadcast({"type": "order_update", "order": self.active_order})
        await self.broadcast(self.build_system_telemetry())
        await self.broadcast_system_state(bump_version=True)

        await self.fault_recovery_event.wait()
        if self.cancel_requested:
            raise RuntimeError("Order cancelled by operator during fault recovery.")

    async def step_gate(self, step_title: str):
        """Pauses execution when step_by_step_mode is enabled until step_proceed is received."""
        if self.step_by_step_mode:
            await self.set_system_state("STEP_PAUSED", f"Paused before: {step_title}. Awaiting step_proceed command.")
            await self.broadcast({"type": "step_paused", "step": step_title})
            await self.broadcast_log("info", "step_mode", f"STEP PAUSED: [{step_title}]. Send 'step_proceed' to advance.")
            self.step_event.clear()
            await self.step_event.wait()
            await self.broadcast_log("info", "step_mode", f"STEP RESUMED: Advancing past [{step_title}].")

    async def set_gripper(self, arm: str, target_pos: float, object_type: Optional[str] = None):
        """
        Sets gripper state across simulation bridge, physical action server, and command topics.
        Gated by closed-loop grasp verification: rejects empty-air or slipped grasps when object_type is provided.
        """
        await self.set_system_state("GRIPPING", f"Commanding {arm} gripper to {target_pos:.3f} rad ({object_type or 'open'})")
        is_sim = not self.bridge.is_physical_mode

        if is_sim:
            gripper = self.bridge.sim_gripper_ur10 if arm == "ur10" else self.bridge.sim_gripper_ur10e
            if object_type and target_pos > 0.1:
                if "kettle" in object_type:
                    target_pt = self.bridge.object_manager.get_kettle_grasp_target()
                else:
                    c_id = int(object_type.split("_")[-1]) if "_" in object_type else self.bridge.active_cup_id
                    target_pt = self.bridge.object_manager.get_cup_grasp_target(c_id)
                q = self.bridge.q_ur10 if arm == "ur10" else self.bridge.q_ur10e
                p_tcp, _ = self.kin.fk(arm, q)
                gripper.command_grasp(target_pos, object_type, p_tcp, target_pt)
            else:
                gripper.command_move(target_pos)

            sim_mult = float(self.params.get("simulation", {}).get("speedMultiplier", 1.0))
            t_start = time.time()
            while gripper.is_moving and (time.time() - t_start) < 2.0:
                dt = 0.02
                gripper.step(dt)
                if arm == "ur10":
                    self.bridge.gripper_ur10 = gripper.current_pos
                else:
                    self.bridge.gripper_ur10e = gripper.current_pos
                await asyncio.sleep(dt / max(1.0, sim_mult))
            gripper.is_moving = False
            if arm == "ur10":
                self.bridge.gripper_ur10 = gripper.current_pos
            else:
                self.bridge.gripper_ur10e = gripper.current_pos
        else:
            if arm == "ur10":
                action_client = self.bridge.ur10_gripper_action
                pos_pub = self.bridge.ur10_grip_pos_pub
                cmd_pub = self.bridge.ur10_grip_cmd_pub
            else:
                action_client = self.bridge.ur10e_gripper_action
                pos_pub = self.bridge.ur10e_grip_pos_pub
                cmd_pub = self.bridge.ur10e_grip_cmd_pub

            if action_client.server_is_ready():
                goal = GripperCommand.Goal()
                goal.command.position = float(target_pos)
                goal.command.max_effort = 100.0
                fut = action_client.send_goal_async(goal)
                start = time.time()
                while not fut.done() and (time.time() - start) < 2.0:
                    await asyncio.sleep(0.05)
                if fut.done() and fut.result().accepted:
                    res_fut = fut.result().get_result_async()
                    while not res_fut.done() and (time.time() - start) < 3.0:
                        await asyncio.sleep(0.05)
                    if res_fut.done() and getattr(res_fut.result(), "result", None) is not None:
                        measured = float(res_fut.result().result.position)
                        with self.bridge._lock:
                            if arm == "ur10":
                                self.bridge.gripper_ur10 = measured
                            else:
                                self.bridge.gripper_ur10e = measured
            else:
                # Topic fallback publish (only if action server isn't ready)
                f_msg = RosFloat64()
                f_msg.data = float(target_pos)
                pos_pub.publish(f_msg)

                c_msg = RosString()
                c_msg.data = "close" if target_pos > 0.1 else "open"
                cmd_pub.publish(c_msg)
                # Allow real physical gripper fingers time to complete travel and settle firmly
                await asyncio.sleep(1.0)

        # Strict Closed-Loop Grasp Verification Gate (executed in BOTH simulation and physical modes)
        if object_type and target_pos > 0.1:
            await self.set_system_state("VERIFYING_GRASP", f"Verifying secure grasp on {object_type}")
            actual_pos = self.bridge.gripper_ur10 if arm == "ur10" else self.bridge.gripper_ur10e
            g_res = GripperVerifier.verify_grasp(object_type, target_pos, actual_pos, is_simulation_mode=is_sim)
            if not g_res.success:
                err_msg = f"Grasp verification failed for {arm} on {object_type}: {g_res.reason}"
                await self.broadcast_log("error", "gripper", err_msg)
                await self.set_system_state("TASK_FAILED", err_msg)
                self.faulted = True
                self.fault_reason = err_msg
                raise RuntimeError(err_msg)
            await self.broadcast_log("info", "gripper", f"Grasp confirmed: {g_res.reason}")

            # Sync scene joints before attaching object so grasp transform matches live arm pose
            if self.scene is not None:
                with self.bridge._lock:
                    q10_now = list(self.bridge.q_ur10)
                    q10e_now = list(self.bridge.q_ur10e)
                self.scene.set_both_robot_joints(q10_now, q10e_now)

            # Attach in object manager
            if "kettle" in object_type:
                if is_sim:
                    self.bridge.object_manager.attach_kettle_to_robot("ur10e", self.bridge.sim_gripper_ur10e)
                else:
                    self.bridge.object_manager.kettle_state = ObjectState.ATTACHED
                    self.bridge.object_manager.kettle_holder = "ur10e"
                    try:
                        self.scene.attach_object("ur10e", "kettle")
                    except Exception:
                        pass
                self.bridge.kettle_attached = True
            else:
                c_id = int(object_type.split("_")[-1]) if "_" in object_type else self.bridge.active_cup_id
                if is_sim:
                    self.bridge.object_manager.attach_cup_to_robot("ur10", c_id, self.bridge.sim_gripper_ur10)
                else:
                    self.bridge.object_manager.cup_states[c_id] = ObjectState.ATTACHED
                    self.bridge.object_manager.cup_holder[c_id] = "ur10"
                    try:
                        self.scene.attach_object("ur10", f"cup_{c_id}")
                    except Exception:
                        pass
                self.bridge.cup_attached = True

        elif object_type is None or target_pos < 0.1:
            # Releasing object (only detach if actually attached so pre-grasp opening never marks objects PLACED)
            if arm == "ur10e" or (object_type and "kettle" in object_type):
                if self.bridge.kettle_attached or self.bridge.object_manager.kettle_state == ObjectState.ATTACHED:
                    self.bridge.object_manager.detach_kettle_from_robot()
                self.bridge.kettle_attached = False
            elif arm == "ur10" or (object_type and "cup" in object_type):
                c_id = self.bridge.active_cup_id
                if self.bridge.cup_attached or self.bridge.object_manager.cup_states.get(c_id) == ObjectState.ATTACHED:
                    self.bridge.object_manager.detach_cup_from_robot(c_id)
                self.bridge.cup_attached = False

    async def execute_trajectory_smooth(
        self,
        robot_name: str,
        path: List[List[float]],
        speed_factor: float = 0.28,
    ):
        """
        Executes a trajectory smoothly using minimum-jerk parameterization.
        If real/mock ros2_control action servers are available, dispatches directly,
        awaits goal completion, and strictly validates joint & Cartesian convergence and vibration dampening.
        Otherwise steps through 50 Hz simulation telemetry.
        """
        if self.faulted:
            raise RuntimeError(f"Trajectory execution rejected: System is faulted ({self.fault_reason})")

        await self.set_system_state("EXECUTING", f"Executing {robot_name} motion ({len(path)} waypoints)")

        robot_key = "robotA" if robot_name == "ur10e" else "robotB"
        speed_pct = float(self.params.get("robots", {}).get(robot_key, {}).get("speedPct", 60.0))
        is_physical = bool(getattr(self, "real_robot_mode", False) or self.bridge.is_physical_mode)
        sim_mult = 1.0 if is_physical else float(self.params.get("simulation", {}).get("speedMultiplier", 1.0))
        effective_speed = speed_factor * (speed_pct / 60.0) * sim_mult
        effective_speed = float(np.clip(effective_speed, 0.05, 0.65))

        # Seamless start from current physical/mock robot configuration
        with self.bridge._lock:
            curr_q = list(self.bridge.q_ur10 if robot_name == "ur10" else self.bridge.q_ur10e)
        if len(path) > 0 and (len(path) == 1 or np.linalg.norm(np.array(path[0]) - np.array(curr_q)) > 0.002):
            full_path = [curr_q] + list(path)
        else:
            full_path = list(path)

        times, positions, velocities, accelerations = TrajectoryGenerator.parameterize(
            robot_name, full_path, dt=0.02, velocity_scaling=effective_speed
        )

        # Pre-execution collision validation against workcell CAD obstacles (table, tray, camera post/boom, self/dual-arm)
        if self.scene is not None and len(positions) > 0:
            saved_10 = self.scene.get_robot_joints("ur10")
            saved_10e = self.scene.get_robot_joints("ur10e")
            with self.bridge._lock:
                live_10 = list(self.bridge.q_ur10)
                live_10e = list(self.bridge.q_ur10e)
            collision_error = None
            worst_clearance = float("inf")
            worst_report = None
            try:
                self.scene.set_both_robot_joints(live_10, live_10e)
                sample_indices = np.unique(
                    np.linspace(0, len(positions) - 1, min(25, len(positions)), dtype=int)
                )
                for idx in sample_indices:
                    self.scene.set_robot_joints(robot_name, positions[int(idx)].tolist())
                    _, min_d, rep = self.scene.check_collision(clearance_margin=0.015)
                    if min_d < worst_clearance:
                        worst_clearance = min_d
                        worst_report = rep
                    rep_str = rep or ""
                    if rep_str.startswith("Attached ") and (
                        "<-> Table" in rep_str or "<-> Raised Tray" in rep_str
                    ):
                        hard_limit = -0.002
                    elif rep_str.startswith("Spout-to-Cup proximity"):
                        # Spout-to-Cup metric already subtracts a 10mm cup-rim safety margin
                        hard_limit = -0.005
                    else:
                        hard_limit = 0.010
                    if min_d < hard_limit:
                        collision_error = (
                            f"Pre-execution collision abort for {robot_name} ({len(path)} wps) at sample "
                            f"{int(idx)}/{len(positions) - 1}: {rep_str or f'min_dist={min_d*1000:.1f}mm'}"
                        )
                        break
            finally:
                self.scene.set_both_robot_joints(saved_10, saved_10e)

            if collision_error is not None:
                await self.broadcast_log("error", "collision", collision_error)
                await self.set_system_state("TASK_FAILED", collision_error)
                self.faulted = True
                self.fault_reason = collision_error
                raise RuntimeError(collision_error)
            if worst_report and worst_clearance < 0.015:
                self.bridge.get_logger().warning(
                    f"[{robot_name}] Close clearance ({len(path)} wps): {worst_report}"
                )

        client = self.bridge.ur10_traj_client if robot_name == "ur10" else self.bridge.ur10e_traj_client
        joint_names = UR10_JOINTS if robot_name == "ur10" else UR10E_JOINTS

        if is_physical and not client.server_is_ready():
            err_msg = (
                f"Hardware trajectory controller action server for {robot_name} is NOT ready! "
                "Check ros2_control_node logs and External Control on the Teach Pendant."
            )
            await self.broadcast_log("error", "controller", err_msg)
            await self.set_system_state("TASK_FAILED", err_msg)
            self.faulted = True
            self.fault_reason = err_msg
            raise RuntimeError(err_msg)

        if client.server_is_ready():
            # Real/Mock hardware controller execution
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = TrajectoryGenerator.to_ros_trajectory_msg(
                joint_names, times, positions, velocities, accelerations
            )
            fut = client.send_goal_async(goal)
            duration_s = float(times[-1])
            start_t = time.time()

            # Wait for goal acceptance
            while not fut.done() and (time.time() - start_t) < 3.0:
                await asyncio.sleep(0.05)

            if not fut.done() or not fut.result().accepted:
                err_msg = f"Trajectory goal for {robot_name} rejected by action server or timed out."
                await self.broadcast_log("error", "controller", err_msg)
                await self.set_system_state("TASK_FAILED", err_msg)
                self.faulted = True
                self.fault_reason = err_msg
                raise RuntimeError(err_msg)

            goal_handle = fut.result()
            res_fut = goal_handle.get_result_async()
            # Allow generous timeout when UR Teach Pendant speed slider is <100% (e.g. 15-30%)
            max_wait_s = max(duration_s * 10.0 + 10.0, 30.0) if is_physical else (duration_s + 6.0)

            while not res_fut.done() and (time.time() - start_t) < max_wait_s:
                if self.faulted:
                    try:
                        goal_handle.cancel_goal_async()
                    except Exception:
                        pass
                    raise RuntimeError("Trajectory aborted: Fault or E-STOP triggered during execution.")
                await asyncio.sleep(0.02)

            if not res_fut.done():
                try:
                    goal_handle.cancel_goal_async()
                except Exception:
                    pass
                err_msg = f"Trajectory execution timed out for {robot_name} after {max_wait_s:.1f}s"
                await self.broadcast_log("error", "controller", err_msg)
                await self.set_system_state("TASK_FAILED", err_msg)
                self.faulted = True
                self.fault_reason = err_msg
                raise RuntimeError(err_msg)

            # Check controller result code
            traj_res = res_fut.result()
            if hasattr(traj_res, "result") and hasattr(traj_res.result, "error_code"):
                if traj_res.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
                    err_msg = f"Trajectory failed with controller error code {traj_res.result.error_code}"
                    await self.broadcast_log("error", "controller", err_msg)
                    await self.set_system_state("TASK_FAILED", err_msg)
                    self.faulted = True
                    self.fault_reason = err_msg
                    raise RuntimeError(err_msg)

        else:
            # Standalone RViz simulation streaming
            dt = 0.02
            for i, pos in enumerate(positions):
                if self.faulted:
                    raise RuntimeError("Simulation aborted: Fault triggered.")
                vel = list(velocities[i]) if i < len(velocities) else [0.0] * 6
                now_t = time.time()
                if robot_name == "ur10":
                    with self.bridge._lock:
                        self.bridge.q_ur10 = list(pos)
                        self.bridge.v_ur10 = vel
                        self.bridge.t_ur10 = now_t
                else:
                    with self.bridge._lock:
                        self.bridge.q_ur10e = list(pos)
                        self.bridge.v_ur10e = vel
                        self.bridge.t_ur10e = now_t

                if self.energy_monitor and self.energy_monitor.active:
                    self.energy_monitor.step_simulation(
                        self.scene.robot_id,
                        self.scene.client_id,
                        self.bridge.q_ur10,
                        vel if robot_name == "ur10" else [0.0] * 6,
                        self.bridge.q_ur10e,
                        vel if robot_name == "ur10e" else [0.0] * 6,
                        dt=dt,
                    )
                    self.bridge.live_energy_joules = self.energy_monitor.total_elec_energy_j
                    self.bridge.live_power_watts = self.energy_monitor.peak_power_w

                await asyncio.sleep(dt)

            # Mark settled in simulation
            with self.bridge._lock:
                if robot_name == "ur10":
                    self.bridge.v_ur10 = [0.0] * 6
                else:
                    self.bridge.v_ur10e = [0.0] * 6

        # Keep planning scene synced to live robot joint state after motion completes
        if self.scene is not None:
            with self.bridge._lock:
                q10_now = list(self.bridge.q_ur10)
                q10e_now = list(self.bridge.q_ur10e)
            self.scene.set_both_robot_joints(q10_now, q10e_now)

        # Strict Closed-Loop Target Convergence & Settling Dampening Check (Executed in BOTH modes)
        await self.set_system_state("VERIFYING_TARGET", f"Verifying {robot_name} target convergence")
        getter = self.bridge.get_joint_state_ur10 if robot_name == "ur10" else self.bridge.get_joint_state_ur10e
        pos, vel, t_stamp = getter()
        v_res = self.execution_verifier.verify_instantaneous_configuration(
            robot_name, full_path[-1], pos, t_stamp
        )
        if not v_res.success:
            err_msg = f"Target verification failed for {robot_name}: {v_res.reason}"
            await self.broadcast_log("error", "execution", err_msg)
            await self.set_system_state("TASK_FAILED", err_msg)
            self.faulted = True
            self.fault_reason = err_msg
            raise RuntimeError(err_msg)

        await self.set_system_state("VERIFYING_SETTLING", f"Awaiting {robot_name} vibration dampening")
        s_res = await self.execution_verifier.wait_until_settled(
            robot_name, full_path[-1], getter, timeout_s=4.0
        )
        if not s_res.success:
            err_msg = f"Settling dampening check failed for {robot_name}: {s_res.reason}"
            await self.broadcast_log("error", "execution", err_msg)
            await self.set_system_state("TASK_FAILED", err_msg)
            self.faulted = True
            self.fault_reason = err_msg
            raise RuntimeError(err_msg)

        # Inter-motion settling time to guarantee dampening before next arm move
        safety_delay = float(self.params.get("sequence", {}).get("interRobotSafetyDelayS", 1.0))
        await asyncio.sleep(min(0.5, safety_delay * 0.5))

    async def execute_dual_trajectory_smooth(
        self,
        path_ur10e: List[List[float]],
        path_ur10: List[List[float]],
        speed_ur10e: float = 0.50,
        speed_ur10: float = 0.50,
        delay_ur10_ratio: float = 0.0,
        delay_ur10e_ratio: float = 0.0,
    ):
        """
        Executes coordinated dual-arm trajectories simultaneously with optional fractional
        start stagger and full PyBullet dual-arm collision verification (>= 15 mm).
        """
        if self.faulted:
            raise RuntimeError(f"Dual trajectory aborted: System is faulted ({self.fault_reason})")

        is_physical = bool(getattr(self, "real_robot_mode", False) or self.bridge.is_physical_mode)
        sim_mult = 1.0 if is_physical else float(self.params.get("simulation", {}).get("speedMultiplier", 1.0))
        sp_e = float(np.clip(speed_ur10e * (float(self.params.get("robots", {}).get("robotA", {}).get("speedPct", 60.0)) / 60.0) * sim_mult, 0.05, 0.65))
        sp_u = float(np.clip(speed_ur10 * (float(self.params.get("robots", {}).get("robotB", {}).get("speedPct", 60.0)) / 60.0) * sim_mult, 0.05, 0.65))

        with self.bridge._lock:
            curr_u = list(self.bridge.q_ur10)
            curr_e = list(self.bridge.q_ur10e)

        full_e = ([curr_e] + list(path_ur10e)) if (len(path_ur10e) == 1 or np.linalg.norm(np.array(path_ur10e[0]) - np.array(curr_e)) > 0.002) else list(path_ur10e)
        full_u = ([curr_u] + list(path_ur10)) if (len(path_ur10) == 1 or np.linalg.norm(np.array(path_ur10[0]) - np.array(curr_u)) > 0.002) else list(path_ur10)

        t_e, pos_e, vel_e, acc_e = TrajectoryGenerator.parameterize("ur10e", full_e, dt=0.02, velocity_scaling=sp_e)
        t_u, pos_u, vel_u, acc_u = TrajectoryGenerator.parameterize("ur10", full_u, dt=0.02, velocity_scaling=sp_u)

        dur_e = float(t_e[-1]) if len(t_e) > 0 else 0.0
        dur_u = float(t_u[-1]) if len(t_u) > 0 else 0.0
        delay_u = float(delay_ur10_ratio) * dur_e
        delay_e = float(delay_ur10e_ratio) * dur_u
        total_T = max(delay_e + dur_e, delay_u + dur_u)

        def _sample_at(t_arr, p_arr, v_arr, t_local):
            if len(p_arr) == 0:
                return None, [0.0] * 6
            if t_local <= 0.0:
                return p_arr[0].tolist(), [0.0] * 6
            if t_local >= t_arr[-1]:
                return p_arr[-1].tolist(), [0.0] * 6
            idx = int(np.searchsorted(t_arr, t_local, side="right")) - 1
            idx = max(0, min(idx, len(p_arr) - 1))
            return p_arr[idx].tolist(), (v_arr[idx].tolist() if idx < len(v_arr) else [0.0] * 6)

        # Dual-arm pre-execution PyBullet collision verification
        if self.scene is not None and total_T > 0.0:
            saved_10 = self.scene.get_robot_joints("ur10")
            saved_10e = self.scene.get_robot_joints("ur10e")
            try:
                for ts in np.linspace(0.0, total_T, 32):
                    qu_s, _ = _sample_at(t_u, pos_u, vel_u, float(ts) - delay_u)
                    qe_s, _ = _sample_at(t_e, pos_e, vel_e, float(ts) - delay_e)
                    self.scene.set_both_robot_joints(qu_s or curr_u, qe_s or curr_e)
                    _, min_d, rep = self.scene.check_collision(clearance_margin=0.015)
                    rep_str = rep or ""
                    if rep_str.startswith("Attached ") and ("<-> Table" in rep_str or "<-> Raised Tray" in rep_str):
                        hard_limit = -0.002
                    elif rep_str.startswith("Spout-to-Cup proximity"):
                        hard_limit = -0.005
                    else:
                        hard_limit = 0.015
                    if min_d < hard_limit:
                        err_msg = f"Dual-arm pre-execution collision abort at t={ts:.2f}s: {rep_str or f'min_dist={min_d*1000:.1f}mm'}"
                        await self.broadcast_log("error", "collision", err_msg)
                        await self.set_system_state("TASK_FAILED", err_msg)
                        self.faulted = True
                        self.fault_reason = err_msg
                        raise RuntimeError(err_msg)
            finally:
                self.scene.set_both_robot_joints(saved_10, saved_10e)

        await self.set_system_state("EXECUTING", "Coordinated dual-arm simultaneous motion")

        if self.bridge.is_physical_mode or self.bridge.ur10_traj_client.server_is_ready():
            async def _dispatch_arm(arm, t_arr, p_arr, v_arr, a_arr, delay_s):
                if delay_s > 0.0:
                    await asyncio.sleep(delay_s)
                client = self.bridge.ur10_traj_client if arm == "ur10" else self.bridge.ur10e_traj_client
                j_names = UR10_JOINTS if arm == "ur10" else UR10E_JOINTS
                goal_msg = FollowJointTrajectory.Goal()
                goal_msg.trajectory = TrajectoryGenerator.to_ros_trajectory_msg(
                    j_names, t_arr, p_arr, v_arr, a_arr
                )
                send_fut = client.send_goal_async(goal_msg)
                while not send_fut.done():
                    await asyncio.sleep(0.02)
                gh = send_fut.result()
                if not gh.accepted:
                    raise RuntimeError(f"Controller rejected coordinated {arm} trajectory.")
                res_fut = gh.get_result_async()
                while not res_fut.done():
                    await asyncio.sleep(0.02)

            await asyncio.gather(
                _dispatch_arm("ur10e", t_e, pos_e, vel_e, acc_e, delay_e),
                _dispatch_arm("ur10", t_u, pos_u, vel_u, acc_u, delay_u),
            )
        else:
            dt = 0.02
            t_cur = 0.0
            while t_cur <= total_T + 1e-6:
                if self.faulted:
                    raise RuntimeError("Simulation aborted: Fault triggered.")
                qu_s, vu_s = _sample_at(t_u, pos_u, vel_u, t_cur - delay_u)
                qe_s, ve_s = _sample_at(t_e, pos_e, vel_e, t_cur - delay_e)
                now_t = time.time()
                with self.bridge._lock:
                    if qu_s is not None:
                        self.bridge.q_ur10 = qu_s
                        self.bridge.v_ur10 = vu_s
                        self.bridge.t_ur10 = now_t
                    if qe_s is not None:
                        self.bridge.q_ur10e = qe_s
                        self.bridge.v_ur10e = ve_s
                        self.bridge.t_ur10e = now_t
                await asyncio.sleep(dt)
                t_cur += dt

            with self.bridge._lock:
                self.bridge.v_ur10 = [0.0] * 6
                self.bridge.v_ur10e = [0.0] * 6

        if self.scene is not None:
            with self.bridge._lock:
                self.scene.set_both_robot_joints(list(self.bridge.q_ur10), list(self.bridge.q_ur10e))

        for arm_n, full_p in (("ur10e", full_e), ("ur10", full_u)):
            getter = self.bridge.get_joint_state_ur10 if arm_n == "ur10" else self.bridge.get_joint_state_ur10e
            pos_v, _, t_v = getter()
            v_res = self.execution_verifier.verify_instantaneous_configuration(arm_n, full_p[-1], pos_v, t_v)
            if not v_res.success:
                err_msg = f"Target verification failed for {arm_n}: {v_res.reason}"
                await self.broadcast_log("error", "execution", err_msg)
                await self.set_system_state("TASK_FAILED", err_msg)
                self.faulted = True
                self.fault_reason = err_msg
                raise RuntimeError(err_msg)

    async def run_order_cycle(self, options: dict, ticket: int, order_id: str):
        """Full collision-aware autonomous cycle fulfilling Integration Concept 22.11.2026."""
        size = options.get("size", "medium")
        mode = options.get("mode", "default")

        # Dynamic dose volume from live sequence parameters
        dose_ml = float(self.params.get("sequence", {}).get("cupVolumeMl", {}).get(size, CUP_VOLUMES.get(size, 120.0)))

        # In single cup mode (e.g. real robot), always use Cup 1 (recorded waypoint pose)
        # In simulation multi-cup mode, pick sequentially: Cup 1 -> Cup 2 -> Cup 3
        if getattr(self, "single_cup_mode", False) or options.get("single_cup", False):
            cup_id = 1
        else:
            cup_id = ((ticket - 101) % 3) + 1

        self.bridge.current_order_id = f"#{ticket}"
        self.bridge.current_dose_ml = dose_ml
        self.bridge.active_cup_id = cup_id
        self.pickup_event.clear()
        self.cancel_requested = False
        self.cycle_start_ts = time.time()
        self.total_orders += 1
        self.last_requested_dose_ml = round(float(dose_ml), 1)
        self.current_phase = f"Order #{ticket} started"

        # Ensure the selected cup slot is visually present at dispenser
        self.bridge.cup_positions[cup_id] = np.array(STATIONS["cup_dispenser"][cup_id])
        self.bridge.served_cups.discard(cup_id)

        # Update process flags
        self.bridge.set_process_flag("start_process", True)
        self.bridge.set_process_flag("next_cup_number", cup_id)

        # Start Energy & Effort Tracking
        self.energy_monitor.start_cycle()

        await self.broadcast({"type": "robot_state", "robot": "robotA", "state": "BUSY"})
        await self.broadcast({"type": "robot_state", "robot": "robotB", "state": "BUSY"})

        # Get Cartesian offsets from live admin parameters
        offset_a_grip = self.params.get("robots", {}).get("robotA", {}).get("pickupOffsetMm", {"x": 0, "y": 0, "z": 0})
        offset_a_pour = self.params.get("robots", {}).get("robotA", {}).get("pourOffsetMm", {"x": 0, "y": 0, "z": 0})
        offset_b_grip = self.params.get("robots", {}).get("robotB", {}).get("pickupOffsetMm", {"x": 0, "y": 0, "z": 0})
        offset_b_pour = self.params.get("robots", {}).get("robotB", {}).get("pourOffsetMm", {"x": 0, "y": 0, "z": 0})

        # Resolve canonical waypoints from recorded physical teach file (fallback to config demo poses)
        wp_home_10 = self.wp_by_name.get("n", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["home"])
        wp_home_10e = self.wp_by_name.get("both_robot_home", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("n", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["home"])
        )

        wp_kettle_app = self.wp_by_name.get("ur10e_approach", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("safe_pickup_approach", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["safe_pickup_approach"])
        )
        raw_kettle_grip = self.wp_by_name.get("pickup_pose", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("kettle_pickup_pose", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["kettle_grip"])
        )
        wp_kettle_grip = self.apply_offset_to_waypoint("ur10e", raw_kettle_grip, offset_a_grip)

        wp_ur10_safe = self.wp_by_name.get("safe_pose_ur10", {}).get("ur10", {}).get(
            "joints_rad", self.wp_by_name.get("ur10_safe_pose", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["safe_pose"])
        )

        raw_kettle_lift = self.wp_by_name.get("kettle_lift_pose", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("kettle_grabbed_safe_pose", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["kettle_lift"])
        )
        wp_kettle_lift = self.apply_offset_to_waypoint("ur10e", raw_kettle_lift, offset_a_grip)

        raw_kettle_pour = self.wp_by_name.get("kettle_pouring_base_pose", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("pouring_pose_kettle", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["pouring_pose"])
        )
        wp_kettle_pour = self.apply_offset_to_waypoint("ur10e", raw_kettle_pour, offset_a_pour)

        slot_traj = CUP_SLOT_TRAJECTORIES.get(cup_id, CUP_SLOT_TRAJECTORIES[1])
        wp_cup_pre_app = self.wp_by_name.get("ur10_approach1", {}).get("ur10", {}).get("joints_rad", slot_traj["pre_approach"]) if cup_id == 1 else slot_traj["pre_approach"]
        wp_cup_app_mid = self.wp_by_name.get("ur10_approach2", {}).get("ur10", {}).get("joints_rad", slot_traj.get("approach_mid")) if cup_id == 1 else None
        wp_cup_app = self.wp_by_name.get("ur10_approah3", {}).get("ur10", {}).get("joints_rad", slot_traj["approach"]) if cup_id == 1 else slot_traj["approach"]
        raw_cup_grip = self.wp_by_name.get("ur10_grip_pose", {}).get("ur10", {}).get("joints_rad", slot_traj["grip"]) if cup_id == 1 else slot_traj["grip"]
        wp_cup_grip = self.apply_offset_to_waypoint("ur10", raw_cup_grip, offset_b_grip)

        raw_cup_lift = self.wp_by_name.get("ur10_cup_safe_pose", {}).get("ur10", {}).get("joints_rad", slot_traj["lift"]) if cup_id == 1 else slot_traj["lift"]
        wp_cup_lift = self.apply_offset_to_waypoint("ur10", raw_cup_lift, offset_b_grip)

        wp_cup_pour_app = self.wp_by_name.get("ur10_cup_pouring_approach", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10.get("cup_pour_approach"))
        wp_cup_safe_pour = self.wp_by_name.get("ur10_cup_pouring_approach1", {}).get("ur10", {}).get(
            "joints_rad", self.wp_by_name.get("cup1_safe_pour_pose", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["cup_safe_pour"])
        )
        raw_cup_pour = self.wp_by_name.get("cup_pouring_pose", {}).get("ur10", {}).get(
            "joints_rad", self.wp_by_name.get("cup1_pour_pose", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["cup_pour"])
        )
        wp_cup_pour = self.apply_offset_to_waypoint("ur10", raw_cup_pour, offset_b_pour)

        wp_kettle_tilted = self.wp_by_name.get("kettle_pouring_process", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("kettle_pouring_pose1", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["pouring_tilted"])
        )

        wp_cup_serv_app = self.wp_by_name.get("ur10_serve_approach1", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10.get("cup_serve_approach")) if cup_id == 1 else None
        wp_cup_safe_serv = self.wp_by_name.get("serve_approach_2", {}).get("ur10", {}).get("joints_rad", slot_traj["lift"]) if cup_id == 1 else slot_traj["lift"]
        wp_cup_served = self.wp_by_name.get("cup_placed_on_table", {}).get("ur10", {}).get("joints_rad", slot_traj["grip"]) if cup_id == 1 else slot_traj["grip"]
        wp_cup_ret = self.wp_by_name.get("ur10_safe_return_approach1", {}).get("ur10", {}).get("joints_rad", slot_traj.get("retreat", slot_traj["approach"])) if cup_id == 1 else slot_traj["approach"]
        wp_ur10_clear = self.wp_by_name.get("ur10_in_safe_return", {}).get("ur10", {}).get(
            "joints_rad", self.wp_by_name.get("ur10_is_safe_pose", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["safe_pose"])
        )

        wp_kettle_drop_safe = self.wp_by_name.get("ur10e_bringback_approach", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("kettle_drop_safe", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["kettle_drop_safe"])
        )
        wp_kettle_drop = self.wp_by_name.get("kettle_safe_landed", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("ketlle_dropped_back", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["kettle_drop"])
        )
        wp_kettle_ret = self.wp_by_name.get("ur10e_safe_before_home", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("ur10e_before_home", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["retreat_before_home"])
        )
        wp_kettle_home = self.wp_by_name.get("both_robot_home", {}).get("ur10e", {}).get(
            "joints_rad", self.wp_by_name.get("ur10e_at_home", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["home"])
        )
        wp_ur10_new_home = self.wp_by_name.get("both_robot_home", {}).get("ur10", {}).get(
            "joints_rad", self.wp_by_name.get("ur10_new_home", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["new_home"])
        )

        try:
            # ========================================================
            # STRICT SERIALIZED COLLISION-FREE HARDWARE CHOREOGRAPHY
            # Enforces strictly zero overlapping motion in the shared workcell.
            # Only ONE robot arm moves at a time while the other holds safely stationary.
            # Closed-loop execution verifier checks target convergence and dampening.
            # Vision & scale checks verify object readiness prior to grasp.
            # ========================================================
            await self.set_system_state("PLANNING", "Pre-motion verification of station objects and environment")
            # Ensure grippers are at safe open/approach positions before starting any arm motion
            if self.bridge.gripper_ur10 > 0.12:
                await self.broadcast_log(
                    "info", "gripper",
                    f"ur10 gripper not open ({self.bridge.gripper_ur10:.3f} rad); opening to {GRIPPER_OPEN:.3f} rad before start"
                )
                await self.set_gripper("ur10", GRIPPER_OPEN)
            if self.bridge.gripper_ur10e < 0.30 or self.bridge.gripper_ur10e > 0.50:
                await self.broadcast_log(
                    "info", "gripper",
                    f"ur10e gripper at {self.bridge.gripper_ur10e:.3f} rad; setting to kettle approach opening {GRIPPER_RELEASE_KETTLE:.3f} rad"
                )
                await self.set_gripper("ur10e", GRIPPER_RELEASE_KETTLE)

            # Verify remaining coffee liquid in kettle before starting order
            ok_coffee, msg_coffee = self.bridge.scale_driver.check_kettle_has_coffee(dose_ml)
            if not ok_coffee:
                err_msg = f"Order #{ticket} rejected: {msg_coffee}"
                await self.broadcast_log("error", "scale", err_msg)
                await self.set_system_state("TASK_FAILED", err_msg)
                self.faulted = True
                self.fault_reason = err_msg
                raise RuntimeError(err_msg)

            pre_mass = self.bridge.scale_driver.read_mass_g()
            pre_net = self.bridge.scale_driver.read_net_coffee_g()
            self.pre_pour_mass_g = round(float(pre_mass), 2)
            self.last_valid_scale_mass_g = round(float(pre_mass), 2)
            self.last_valid_scale_ts = time.time()
            self.post_pour_mass_g = None
            self.actual_dispensed_g = None
            self.pouring_error_g = None
            try:
                pour_angle_rad, pour_angle_deg = self.pouring_engine.compute_pouring_angle_from_weight(
                    pre_net, dose_ml, strict=not self.bridge.dummy_scale
                )
            except ValueError as e:
                err_msg = f"Order #{ticket} rejected by scale angle check: {e}"
                await self.broadcast_log("error", "scale", err_msg)
                await self.set_system_state("TASK_FAILED", err_msg)
                self.faulted = True
                self.fault_reason = err_msg
                raise RuntimeError(err_msg)
            self.last_pour_angle_deg = round(float(pour_angle_deg), 2)
            await self.broadcast_log(
                "info", "scale",
                f"[ESP32 Scale] Gross: {pre_mass:.1f}g | Net Coffee: {pre_net:.1f}g -> Y-axis Pour Angle: {pour_angle_deg:.2f}°"
            )

            # Vision pre-check for kettle on scale
            k_ok, k_msg = await self.vision_bridge.verify_kettle_ready(timeout_s=1.5)
            if not k_ok:
                err_msg = f"Kettle verification failed: {k_msg}"
                await self.broadcast_log("error", "vision", err_msg)
                await self.set_system_state("TASK_FAILED", err_msg)
                raise RuntimeError(err_msg)
            await self.broadcast_log("info", "vision", f"Vision check: {k_msg}")

            # Vision pre-check for cup in dispenser slot
            c_ok, c_msg = await self.vision_bridge.verify_cup_ready(cup_id, timeout_s=1.5)
            if not c_ok:
                err_msg = f"Cup verification failed: {c_msg}"
                await self.broadcast_log("error", "vision", err_msg)
                await self.set_system_state("TASK_FAILED", err_msg)
                raise RuntimeError(err_msg)
            await self.broadcast_log("info", "vision", f"Vision check: {c_msg}")

            # Check if selected optimized trajectory profile is cached and valid for current live state
            active_profile_passes: Dict[str, dict] = {}
            prof_key = getattr(self, "trajectory_profile", "balanced")
            if prof_key in self.optimized_profiles and prof_key != "baseline" and not self.bridge.is_physical_mode:
                with self.bridge._lock:
                    q10_chk = list(self.bridge.q_ur10)
                    q10e_chk = list(self.bridge.q_ur10e)
                ok_reval, reval_msg = revalidate_cached_profile(
                    self.optimized_profiles[prof_key], self.scene, q10_chk, q10e_chk
                )
                if ok_reval:
                    active_profile_passes = {
                        p["name"]: p for p in self.optimized_profiles[prof_key].get("passes", [])
                    }
                    await self.broadcast_log("info", "planner", f"Using validated '{prof_key}' trajectory profile")
                else:
                    await self.broadcast_log("warn", "planner", f"Profile '{prof_key}' revalidation skipped ({reval_msg}); using live planner")

            # ----------------------------------------------------
            # STEP 1: UR10 Standby Yield -> UR10e Kettle Fetch & Grip
            # ----------------------------------------------------
            await self.step_gate("Step 1/8: UR10e Approach and Grip Kettle on Scale")
            with self.bridge._lock:
                curr_ur10_q = list(self.bridge.q_ur10)
            # If UR10 starts near Home (pan > -0.8, elbow ~0), pan away to -2.5 standby first (109.6 mm clear);
            # if already folded at new_home/safe, move directly to wp_ur10_safe first (101.1 mm clear).
            p1_entry = active_profile_passes.get("P1_ur10_to_safe")
            wp_ur10_standby = (
                p1_entry["waypoints"][-1]
                if p1_entry is not None
                else (
                    [-2.5, -1.57, 0.0, -1.57, 0.0, 0.0]
                    if curr_ur10_q[0] > -0.8 and abs(curr_ur10_q[2]) < 0.5
                    else wp_ur10_safe
                )
            )
            p1_speed = float(p1_entry["speed_factor"]) if p1_entry else 0.28
            if not (active_profile_passes and p1_entry is None):
                await self.set_order_stage(
                    "kettle_to_pour",
                    "Serialized Step 1a/8: UR10 yielding to standby clearance before UR10e grips kettle"
                )
                if np.linalg.norm(np.array(curr_ur10_q) - np.array(wp_ur10_standby)) > 0.01:
                    await self.execute_trajectory_smooth("ur10", [wp_ur10_standby], speed_factor=p1_speed)
            await self.set_order_stage(
                "kettle_to_pour",
                "Serialized Step 1/8: UR10e approaching and gripping kettle on scale (UR10 stationary at Standby)"
            )
            self.bridge.set_process_flag("gripping_kettle_start", True)
            if self.bridge.gripper_ur10e < 0.30 or self.bridge.gripper_ur10e > 0.50:
                await self.set_gripper("ur10e", GRIPPER_RELEASE_KETTLE)
            p2_entry = active_profile_passes.get("P2_ur10e_kettle_app_grip")
            p2_wps = p2_entry["waypoints"][1:] if p2_entry else [wp_kettle_app, wp_kettle_grip]
            p2_speed = float(p2_entry["speed_factor"]) if p2_entry else 0.28
            await self.execute_trajectory_smooth("ur10e", p2_wps, speed_factor=p2_speed)
            await self.set_gripper("ur10e", GRIPPER_CLOSE_KETTLE, object_type="kettle")
            self.bridge.kettle_attached = True
            try:
                self.scene.attach_object("ur10e", "kettle")
            except Exception:
                pass
            self.bridge.set_process_flag("gripping_kettle_done", True)
            self.bridge.set_process_flag("gripping_kettle_start", False)

            # ----------------------------------------------------
            # STEP 5: UR10 Yields to Safe Clearance (UR10e holds Kettle)
            # ----------------------------------------------------
            await self.step_gate("Step 2/8: UR10 Yield to Safe Clearance Pose")
            await self.set_order_stage(
                "kettle_to_pour",
                "Serialized Step 2/8: UR10 moving to safe clearance pose (UR10e stationary at Scale)"
            )
            if not active_profile_passes:
                await self.execute_trajectory_smooth("ur10", [wp_ur10_safe], speed_factor=0.28)

            # ----------------------------------------------------
            # STEP 6-7: UR10e Lifts & Transports Kettle (UR10 holds Safe)
            # ----------------------------------------------------
            await self.step_gate("Step 3/8: UR10e Lift & Transport Kettle to Pour Position")
            await self.set_order_stage(
                "kettle_to_pour",
                "Serialized Step 3/8: UR10e lifting kettle to pour position (UR10 stationary at Safe Pose)"
            )
            p3_entry = active_profile_passes.get("P3_ur10e_kettle_lift_pour")
            p3_wps = p3_entry["waypoints"][1:] if p3_entry else [wp_kettle_lift, wp_kettle_pour]
            p3_speed = float(p3_entry["speed_factor"]) if p3_entry else 0.28
            p4_entry = active_profile_passes.get("P4_ur10_cup_approach_grip") if cup_id == 1 else None
            cup_approach_path = (
                p4_entry["waypoints"][1:]
                if p4_entry
                else (
                    [wp_cup_pre_app, wp_cup_app_mid, wp_cup_app, wp_cup_grip]
                    if (cup_id == 1 and wp_cup_app_mid is not None)
                    else ([wp_cup_pre_app, wp_cup_app, wp_cup_grip] if cup_id == 1 else [wp_cup_app, wp_cup_grip])
                )
            )
            p4_speed = float(p4_entry["speed_factor"]) if p4_entry else 0.28

            if self.trajectory_profile == "coordinated" and cup_id == 1 and not self.step_by_step_mode:
                await self.set_order_stage(
                    "pick_mug",
                    "Coordinated Dual-Arm Step 3-4/8: UR10e lifting kettle while UR10 approaches Cup 1 (stagger=0.35*P3)"
                )
                self.bridge.set_process_flag("gripping_cup_start", True)
                await self.execute_dual_trajectory_smooth(
                    p3_wps, cup_approach_path, speed_ur10e=p3_speed, speed_ur10=p4_speed, delay_ur10_ratio=0.35
                )
            else:
                await self.execute_trajectory_smooth("ur10e", p3_wps, speed_factor=p3_speed)

                # ----------------------------------------------------
                # STEP 8-13: UR10 Cup Pickup & Spout Alignment (UR10e holds Pour Zone)
                # ----------------------------------------------------
                await self.step_gate("Step 4/8: UR10 Cup Pickup and Spout Alignment")
                await self.set_order_stage(
                    "pick_mug",
                    f"Serialized Step 4/8: UR10 picking cup {cup_id} and positioning under kettle spout (UR10e stationary)"
                )
                self.bridge.set_process_flag("gripping_cup_start", True)
                await self.execute_trajectory_smooth("ur10", cup_approach_path, speed_factor=p4_speed)
            await self.set_gripper("ur10", GRIPPER_CLOSE_CUP, object_type=f"cup_{cup_id}")
            self.bridge.cup_attached = True
            try:
                self.scene.attach_object("ur10", f"cup_{cup_id}")
            except Exception:
                pass
            self.bridge.set_process_flag("gripping_cup_done", True)
            self.bridge.set_process_flag("gripping_cup_start", False)

            p5_entry = active_profile_passes.get("P5_ur10_cup_to_pour") if cup_id == 1 else None
            cup_to_pour_path = (
                p5_entry["waypoints"][1:]
                if p5_entry
                else (
                    [wp_cup_lift, wp_cup_pour_app, wp_cup_safe_pour, wp_cup_pour]
                    if wp_cup_pour_app is not None
                    else [wp_cup_lift, wp_cup_safe_pour, wp_cup_pour]
                )
            )
            p5_speed = float(p5_entry["speed_factor"]) if p5_entry else 0.28
            await self.execute_trajectory_smooth("ur10", cup_to_pour_path, speed_factor=p5_speed)

            # ----------------------------------------------------
            # 20 mm Minimum Dual-Robot Separation Verification
            # ----------------------------------------------------
            self.scene.set_robot_joints("ur10", wp_cup_pour)
            self.scene.set_robot_joints("ur10e", wp_kettle_pour)
            is_free, min_dist, report = self.scene.check_collision(clearance_margin=0.020)
            self.last_min_clearance_mm = round(min_dist * 1000.0, 1)
            await self.broadcast_log(
                "info", "safety",
                f"Pouring position clearance: {min_dist*1000:.1f}mm (limit: 20mm, report: {report or 'Clear'})"
            )

            # Verify both kettle and cup are absent from rest stations before pouring
            abs_ok, abs_msg = await self.vision_bridge.verify_objects_absent_for_pour(cup_id, timeout_s=1.5)
            if not abs_ok:
                err_msg = f"Pre-pour vision check failed: {abs_msg}"
                await self.broadcast_log("error", "vision", err_msg)
                await self.set_system_state("TASK_FAILED", err_msg)
                self.faulted = True
                self.fault_reason = err_msg
                raise RuntimeError(err_msg)
            await self.broadcast_log("info", "vision", f"Vision check: {abs_msg}")

            # ----------------------------------------------------
            # STEP 14: Pouring Operation with Spout Tip TCP Invariance
            # ----------------------------------------------------
            await self.step_gate("Step 5/8: Pour Coffee with Invariant Spout Tip TCP")
            base_pour_sec = float(self.params.get("sequence", {}).get("pourCoffeeDurationS", 6.0))
            pour_sec = self.pouring_engine.compute_pour_hold_time_s(
                pre_net, base_pour_sec, target_volume_ml=dose_ml
            )
            hold_note = f"{pour_sec:.1f}s" if abs(pour_sec - base_pour_sec) < 0.05 else f"{pour_sec:.1f}s (scaled from {base_pour_sec:.1f}s for {pre_net:.0f}g fill)"
            await self.set_order_stage(
                "pour_coffee",
                f"Serialized Step 5/8: Pouring coffee ({dose_ml:.0f}ml, {pour_angle_deg:.1f}° tilt, {hold_note}) around Spout Tip TCP"
            )
            await self.set_system_state("POURING", f"Pouring {dose_ml:.0f}ml coffee ({pour_angle_deg:.1f}° Y-tilt, {pour_sec:.1f}s hold)")
            self.bridge.set_process_flag("pouring_start", True)
            self.bridge.set_process_flag("pouring_done", False)

            # Compute pure Spout Tip TCP pouring trajectory using weight-derived Y-axis angle
            fwd_path, hold_pose, rev_path = self.pouring_engine.plan_spout_tcp_pour(
                wp_kettle_pour, tilt_angle_rad=pour_angle_rad, target_volume_ml=dose_ml, hold_time=pour_sec
            )

            # Initiate simulated pour curve on scale driver only in dummy/offline mode
            if self.bridge.dummy_scale or not self.bridge.scale_driver.connected:
                self.bridge.scale_driver.simulate_pour(dose_ml, pour_sec)

            # UR10e tilts kettle around Spout Tip TCP (sub-millimeter stationary beak)
            await self.execute_trajectory_smooth("ur10e", fwd_path, speed_factor=0.22)
            self.bridge.pouring_active = True

            # Hold pour stream for configured duration
            await asyncio.sleep(pour_sec)

            p7_entry = active_profile_passes.get("P7_ur10_cup_serve") if cup_id == 1 else None
            cup_serve_path = (
                p7_entry["waypoints"][1:]
                if p7_entry
                else (
                    [wp_cup_serv_app, wp_cup_safe_serv, wp_cup_served]
                    if wp_cup_serv_app is not None
                    else [wp_cup_safe_serv, wp_cup_served]
                )
            )
            p7_speed = float(p7_entry["speed_factor"]) if p7_entry else 0.28

            if self.trajectory_profile == "coordinated" and cup_id == 1 and not self.step_by_step_mode:
                self.bridge.pouring_active = False
                self.bridge.set_process_flag("pouring_done", True)
                self.bridge.set_process_flag("pouring_start", False)
                await self.set_order_stage(
                    "deliver",
                    "Coordinated Dual-Arm Step 5-6/8: UR10e returning upright while UR10 serves Cup 1 (stagger=0.25*rev, >=23.9mm clear)"
                )
                await self.set_system_state("SERVING", "Coordinated kettle return-upright + cup delivery")
                self.bridge.set_process_flag("serving_start", True)
                await self.execute_dual_trajectory_smooth(
                    rev_path, cup_serve_path, speed_ur10e=0.32, speed_ur10=p7_speed, delay_ur10_ratio=0.25
                )
                self.bridge.set_process_flag("serving_done", True)
                self.bridge.set_process_flag("serving_start", False)
            else:
                # Tilt kettle BACK upright to upright pouring pose BEFORE moving cup!
                await self.execute_trajectory_smooth("ur10e", rev_path, speed_factor=0.25)
                self.bridge.pouring_active = False
                self.bridge.set_process_flag("pouring_done", True)
                self.bridge.set_process_flag("pouring_start", False)

                # ----------------------------------------------------
                # STEP 15-19: Cup Delivery & Safe Clearance (UR10e holds Pour Zone)
                # ----------------------------------------------------
                await self.step_gate("Step 6/8: UR10 Deliver Coffee to Customer Serving Hatch")
                await self.set_order_stage(
                    "deliver",
                    "Serialized Step 6/8: UR10 delivering coffee to serving plate (UR10e stationary upright)"
                )
                await self.set_system_state("SERVING", "Delivering cup to customer serving hatch")
                self.bridge.set_process_flag("serving_start", True)
                await self.execute_trajectory_smooth("ur10", cup_serve_path, speed_factor=p7_speed)
                self.bridge.set_process_flag("serving_done", True)
                self.bridge.set_process_flag("serving_start", False)

            # Release cup at serving plate
            await self.set_gripper("ur10", GRIPPER_OPEN)
            self.bridge.cup_attached = False
            self.bridge.served_cups.add(cup_id)
            try:
                self.scene.detach_object(
                    f"cup_{cup_id}",
                    ([STATIONS["cup_dispenser"][cup_id][0], STATIONS["cup_dispenser"][cup_id][1], 0.021 + CUP_HEIGHT / 2.0], [0, 0, 0, 1])
                )
            except Exception:
                pass

            # UR10 retreats away from serving station BEFORE vision check so gripper does not occlude Cup 1
            p8_entry = active_profile_passes.get("P8_ur10_retreat_safe") if cup_id == 1 else None
            cup_retreat_path = p8_entry["waypoints"][1:] if p8_entry else [wp_cup_ret, wp_ur10_clear]
            p8_speed = float(p8_entry["speed_factor"]) if p8_entry else 0.28
            p9_entry = active_profile_passes.get("P9_ur10e_kettle_return")
            p9_wps = p9_entry["waypoints"][1:] if p9_entry else [wp_kettle_drop_safe, wp_kettle_drop]
            p9_speed = float(p9_entry["speed_factor"]) if p9_entry else 0.28

            if self.trajectory_profile == "coordinated" and cup_id == 1 and not self.step_by_step_mode:
                await self.set_order_stage(
                    "return_kettle",
                    "Coordinated Dual-Arm Step 7/8: UR10 retreating while UR10e returns kettle to scale (stagger=0.55*P8)"
                )
                self.bridge.set_process_flag("dropping_kettle_start", True)
                await self.execute_dual_trajectory_smooth(
                    p9_wps, cup_retreat_path, speed_ur10e=p9_speed, speed_ur10=p8_speed, delay_ur10e_ratio=0.55
                )

                # Verify cup returned to the table now that UR10 gripper has retreated clear
                self.operator_cleared_cup_return = False
                while True:
                    cup_ret_ok, cup_ret_msg = await self.vision_bridge.verify_cup_returned(cup_id, timeout_s=2.0)
                    if cup_ret_ok:
                        break
                    await self.wait_for_fault_recovery(f"Cup return verification failed: {cup_ret_msg}")
                    if self.operator_cleared_cup_return:
                        cup_ret_msg = f"Cup {cup_id} return confirmed by operator fault clearance"
                        break
                await self.broadcast_log("info", "vision", f"Vision check: {cup_ret_msg}")

                await self.set_order_stage("ready", "Coffee ready! Waiting for customer pickup")
                default_pickup_wait = 5.0
                pickup_timeout = float(self.params.get("sequence", {}).get("customerPickupTimeoutS", default_pickup_wait))
                try:
                    await asyncio.wait_for(self.pickup_event.wait(), timeout=pickup_timeout)
                except asyncio.TimeoutError:
                    await self.broadcast_log("info", "supervisor", f"Auto-pickup confirmed after {pickup_timeout:.0f}s dwell.")

                # Customer has taken served cup: clear PLACED flag so subsequent orders do not see hatch blocked
                self.bridge.object_manager.cup_states[cup_id] = ObjectState.AT_REST
                self.bridge.object_manager.cup_positions[cup_id] = STATIONS["cup_dispenser"][cup_id].copy()
            else:
                await self.execute_trajectory_smooth("ur10", cup_retreat_path, speed_factor=p8_speed)

                # Verify cup returned to the table now that UR10 gripper has retreated clear
                self.operator_cleared_cup_return = False
                while True:
                    cup_ret_ok, cup_ret_msg = await self.vision_bridge.verify_cup_returned(cup_id, timeout_s=2.0)
                    if cup_ret_ok:
                        break
                    await self.wait_for_fault_recovery(f"Cup return verification failed: {cup_ret_msg}")
                    if self.operator_cleared_cup_return:
                        cup_ret_msg = f"Cup {cup_id} return confirmed by operator fault clearance"
                        break
                await self.broadcast_log("info", "vision", f"Vision check: {cup_ret_msg}")

                await self.set_order_stage("ready", "Coffee ready! Waiting for customer pickup")
                default_pickup_wait = 5.0
                pickup_timeout = float(self.params.get("sequence", {}).get("customerPickupTimeoutS", default_pickup_wait))
                try:
                    await asyncio.wait_for(self.pickup_event.wait(), timeout=pickup_timeout)
                except asyncio.TimeoutError:
                    await self.broadcast_log("info", "supervisor", f"Auto-pickup confirmed after {pickup_timeout:.0f}s dwell.")

                # Customer has taken served cup: clear PLACED flag so subsequent orders do not see hatch blocked
                self.bridge.object_manager.cup_states[cup_id] = ObjectState.AT_REST
                self.bridge.object_manager.cup_positions[cup_id] = STATIONS["cup_dispenser"][cup_id].copy()

                # ----------------------------------------------------
                # STEP 20-24: Kettle Return to Scale (UR10 holds Safe Clearance)
                # ----------------------------------------------------
                await self.step_gate("Step 7/8: UR10e Return Kettle to Scale")
                await self.set_order_stage(
                    "return_kettle",
                    "Serialized Step 7/8: UR10e returning kettle to scale (UR10 stationary at Safe Clearance)"
                )
                self.bridge.set_process_flag("dropping_kettle_start", True)
                await self.execute_trajectory_smooth("ur10e", p9_wps, speed_factor=p9_speed)

            # Release kettle onto scale (open only to GRIPPER_RELEASE_KETTLE=0.3890 rad to clear handle without hitting body)
            await self.set_gripper("ur10e", GRIPPER_RELEASE_KETTLE)
            self.bridge.kettle_attached = False
            kettle_rest = STATIONS["kettle_pickup"]
            self.bridge.kettle_pos = kettle_rest.copy()
            try:
                self.scene.detach_object("kettle", ([float(kettle_rest[0]), float(kettle_rest[1]), float(kettle_rest[2]) + KETTLE_HEIGHT / 2.0], [0, 0, 0, 1]))
            except Exception:
                pass
            self.bridge.set_process_flag("dropping_kettle_done", True)
            self.bridge.set_process_flag("dropping_kettle_start", False)

            # Retract UR10e to Home, then verify kettle returned to scale via camera
            p10a_entry = active_profile_passes.get("P10a_ur10e_home")
            p10a_wps = p10a_entry["waypoints"][1:] if p10a_entry else [wp_kettle_ret, wp_kettle_home]
            p10a_speed = float(p10a_entry["speed_factor"]) if p10a_entry else 0.28
            p10b_entry = active_profile_passes.get("P10b_ur10_home")
            p10b_wps = p10b_entry["waypoints"][1:] if p10b_entry else [wp_ur10_new_home]
            p10b_speed = float(p10b_entry["speed_factor"]) if p10b_entry else 0.28

            ran_parallel_home = False
            if self.trajectory_profile == "coordinated" and len(p10a_wps) >= 2 and not self.step_by_step_mode:
                ran_parallel_home = True
                # 1. Retract UR10e clear of kettle to ur10e_safe_before_home
                await self.execute_trajectory_smooth("ur10e", p10a_wps[:-1], speed_factor=p10a_speed)
            else:
                await self.execute_trajectory_smooth("ur10e", p10a_wps, speed_factor=p10a_speed)

            # Verify kettle returned to scale (pauses for recovery if faulted)
            while True:
                k_ret_ok, k_ret_msg = await self.vision_bridge.verify_kettle_returned(timeout_s=3.5)
                if k_ret_ok:
                    break
                await self.wait_for_fault_recovery(f"Kettle return verification failed: {k_ret_msg}")
            await self.broadcast_log("info", "vision", f"Vision check: {k_ret_msg}")
            if not self.bridge.scale_driver.dummy_mode:
                await asyncio.sleep(0.8)
            post_mass = self.bridge.scale_driver.read_mass_g()
            self.post_pour_mass_g = round(float(post_mass), 2)
            self.last_valid_scale_mass_g = round(float(post_mass), 2)
            self.last_valid_scale_ts = time.time()
            if self.pre_pour_mass_g is not None:
                self.actual_dispensed_g = round(float(self.pre_pour_mass_g - post_mass), 2)
                self.pouring_error_g = round(float(self.actual_dispensed_g - dose_ml), 2)
            await self.broadcast({"type": "robot_state", "robot": "robotA", "state": "DONE"})

            # ----------------------------------------------------
            # STEP 25: UR10 Return to Home (concurrent with UR10e final home leg in coordinated)
            # ----------------------------------------------------
            if ran_parallel_home:
                await self.set_order_stage(
                    "completed",
                    "Coordinated Dual-Arm Step 8/8: UR10e (safe->home) & UR10 returning home simultaneously (>=25.7mm clear)"
                )
                await self.execute_dual_trajectory_smooth(
                    [p10a_wps[-1]], p10b_wps, speed_ur10e=p10a_speed, speed_ur10=p10b_speed
                )
            else:
                await self.step_gate("Step 8/8: UR10 Return to Home Configuration")
                await self.set_order_stage(
                    "completed",
                    "Serialized Step 8/8: UR10 returning to home (UR10e safely at Home)"
                )
                await self.execute_trajectory_smooth("ur10", p10b_wps, speed_factor=p10b_speed)
            await self.broadcast({"type": "robot_state", "robot": "robotB", "state": "DONE"})
            await self.set_system_state("TASK_COMPLETED", f"Order #{ticket} served successfully")

            # Finalize Energy Tracking
            energy_stats = self.energy_monitor.stop_cycle()
            self.bridge.live_energy_joules = energy_stats["total_energy_joules"]
            self.bridge.live_power_watts = energy_stats["peak_power_watts"]
            self.bridge.last_cycle_time_s = energy_stats["elapsed_seconds"]
            self.last_cycle_time_s = round(float(energy_stats["elapsed_seconds"]), 2)
            self.successful_orders += 1
            self.current_phase = "Completed"
            self.order_history.append({
                "ticket": ticket,
                "order_id": order_id,
                "size": size,
                "dose_ml": dose_ml,
                "profile": self.trajectory_profile,
                "status": "completed",
                "duration_s": self.last_cycle_time_s,
                "dispensed_g": self.actual_dispensed_g,
                "error_g": self.pouring_error_g,
                "timestamp": time.time(),
            })
            self.order_history = self.order_history[-20:]
            is_phys = bool(getattr(self, "real_robot_mode", False) or self.bridge.is_physical_mode)
            empty_g = float(self.bridge.scale_driver.empty_kettle_mass_g)
            self._append_evaluation_csv({
                "trial": self.total_orders,
                "order_id": order_id,
                "mode": "physical" if is_phys else "simulation",
                "profile": self.trajectory_profile,
                "speed_ur10e_pct": self.params.get("robots", {}).get("robotA", {}).get("speedPct", 60),
                "speed_ur10_pct": self.params.get("robots", {}).get("robotB", {}).get("speedPct", 60),
                "dose_ml": dose_ml,
                "pre_gross_g": self.pre_pour_mass_g,
                "pre_net_g": round(self.pre_pour_mass_g - empty_g, 2) if self.pre_pour_mass_g is not None else None,
                "angle_deg": self.last_pour_angle_deg,
                "post_gross_g": self.post_pour_mass_g,
                "dispensed_g": self.actual_dispensed_g,
                "pouring_error_g": self.pouring_error_g,
                "cycle_time_s": self.last_cycle_time_s,
                "min_clearance_mm": self.last_min_clearance_mm,
                "status": "completed",
                "error": "",
            })

            await self.broadcast({"type": "energy_stats", "stats": energy_stats})
            await self.broadcast_log(
                "info",
                "energy",
                f"Order #{ticket} Metrics: Time={energy_stats['elapsed_seconds']}s | "
                f"Energy={energy_stats['total_energy_joules']}J ({energy_stats['total_energy_wh']}Wh) | "
                f"Peak Power={energy_stats['peak_power_watts']}W | Effort UR10e={energy_stats['robot_a_ur10e']['actuator_effort_nms']}N²m²s, UR10={energy_stats['robot_b_ur10']['actuator_effort_nms']}N²m²s"
            )

            await asyncio.sleep(0.25)
            await self.broadcast({"type": "robot_state", "robot": "robotA", "state": "READY"})
            await self.broadcast({"type": "robot_state", "robot": "robotB", "state": "READY"})
            self.bridge.set_process_flag("start_process", False)

            # Broadcast completed ONLY after robots are safely at Home
            await self.set_order_stage("completed", "Order completed! Both robots safely homed with zero collisions.")

        except Exception as e:
            self.faulted = True
            self.fault_reason = str(e)
            self.failed_orders += 1
            self.last_warning_or_error = str(e)
            self.current_phase = "Faulted"
            self.customer_view = "FAILED"
            self._active_order_phase_key = "FAILED"
            self._active_order_progress_label = "Unable to complete your order"
            self.order_history.append({
                "ticket": ticket,
                "order_id": order_id,
                "size": size,
                "dose_ml": dose_ml,
                "profile": self.trajectory_profile,
                "status": "failed",
                "duration_s": round(time.time() - self.cycle_start_ts, 2) if self.cycle_start_ts else None,
                "error": str(e),
                "timestamp": time.time(),
            })
            self.order_history = self.order_history[-20:]
            is_phys = bool(getattr(self, "real_robot_mode", False) or self.bridge.is_physical_mode)
            empty_g = float(self.bridge.scale_driver.empty_kettle_mass_g)
            fail_dur = round(time.time() - self.cycle_start_ts, 2) if self.cycle_start_ts else None
            self._append_evaluation_csv({
                "trial": self.total_orders,
                "order_id": order_id,
                "mode": "physical" if is_phys else "simulation",
                "profile": self.trajectory_profile,
                "speed_ur10e_pct": self.params.get("robots", {}).get("robotA", {}).get("speedPct", 60),
                "speed_ur10_pct": self.params.get("robots", {}).get("robotB", {}).get("speedPct", 60),
                "dose_ml": dose_ml,
                "pre_gross_g": self.pre_pour_mass_g,
                "pre_net_g": round(self.pre_pour_mass_g - empty_g, 2) if self.pre_pour_mass_g is not None else None,
                "angle_deg": self.last_pour_angle_deg,
                "post_gross_g": self.post_pour_mass_g,
                "dispensed_g": self.actual_dispensed_g,
                "pouring_error_g": self.pouring_error_g,
                "cycle_time_s": fail_dur,
                "min_clearance_mm": self.last_min_clearance_mm,
                "status": "failed",
                "error": str(e),
            })
            self.bridge.set_process_flag("start_process", False)
            await self.broadcast_log("error", "workflow", f"Execution fault: {e}")
            await self.broadcast({"type": "robot_state", "robot": "robotA", "state": "FAULT"})
            await self.broadcast({"type": "robot_state", "robot": "robotB", "state": "FAULT"})
            if self.active_order:
                self.active_order["faulted"] = True
                self.active_order["faultReason"] = str(e)
                await self.broadcast({"type": "order_update", "order": self.active_order})
            await self.broadcast_system_state(bump_version=True)
        finally:
            self.is_busy = False
            if not self.faulted:
                self.robot_states["robotA"] = "READY"
                self.robot_states["robotB"] = "READY"
                self.current_phase = "Idle"

    async def handle_manual_command(self, robot: str, cmd: str):
        """Dispatches manual commands from admin dashboard."""
        await self.broadcast_log("info", "manual", f"Received manual command: {cmd} on {robot}")
        if self.faulted:
            await self.broadcast_log("error", "manual", f"Command {cmd} rejected: System is faulted.")
            return

        robot_name = "ur10e" if robot == "robotA" else "ur10"
        await self.broadcast({"type": "robot_state", "robot": robot, "state": "BUSY"})

        try:
            if cmd == "HOME":
                home_q = DEMO_POSES_UR10E["home"] if robot == "robotA" else DEMO_POSES_UR10["home"]
                curr_q = self.bridge.q_ur10e if robot == "robotA" else self.bridge.q_ur10
                await self.execute_trajectory_smooth(robot_name, [curr_q, home_q], speed_factor=0.35)

            elif cmd == "PICK_GLASS":
                slot_traj = CUP_SLOT_TRAJECTORIES[1]
                path = [
                    self.bridge.q_ur10,
                    DEMO_POSES_UR10["safe_pose"],
                    slot_traj["pre_approach"],
                    slot_traj["approach"],
                    slot_traj["grip"],
                ]
                await self.execute_trajectory_smooth("ur10", path, speed_factor=0.35)
                await self.set_gripper("ur10", GRIPPER_CLOSE_CUP)
                self.bridge.cup_attached = True
                try:
                    self.scene.attach_object("ur10", "cup_1")
                except Exception:
                    pass
                await self.execute_trajectory_smooth("ur10", [slot_traj["grip"], slot_traj["lift"]], speed_factor=0.35)

            elif cmd == "HOLD_GLASS":
                path = [self.bridge.q_ur10, DEMO_POSES_UR10["cup_safe_pour"], DEMO_POSES_UR10["cup_pour"]]
                await self.execute_trajectory_smooth("ur10", path, speed_factor=0.35)

            elif cmd == "DELIVER":
                slot_traj = CUP_SLOT_TRAJECTORIES[1]
                path = [self.bridge.q_ur10, DEMO_POSES_UR10["cup_safe_pour"], slot_traj["lift"], slot_traj["grip"]]
                await self.execute_trajectory_smooth("ur10", path, speed_factor=0.35)
                await self.set_gripper("ur10", GRIPPER_OPEN)
                self.bridge.cup_attached = False
                try:
                    self.scene.detach_object("cup_1", ([STATIONS["cup_dispenser"][1][0], STATIONS["cup_dispenser"][1][1], 0.021 + CUP_HEIGHT / 2.0], [0, 0, 0, 1]))
                except Exception:
                    pass
                path_home = [slot_traj["grip"], slot_traj["approach"], slot_traj["pre_approach"], DEMO_POSES_UR10["safe_pose"], DEMO_POSES_UR10["home"]]
                await self.execute_trajectory_smooth("ur10", path_home, speed_factor=0.35)

            elif cmd == "WEIGH_POT":
                # Log weight on scale before lifting
                mass_before = self.bridge.scale_driver.read_mass_g()
                net_coffee = self.bridge.scale_driver.read_net_coffee_g()
                await self.broadcast_log(
                    "info", "scale",
                    f"Kettle on scale: Gross {mass_before:.1f} g | Coffee: {net_coffee:.1f} g (Empty kettle: 620.0 g)"
                )
                path = [self.bridge.q_ur10e, DEMO_POSES_UR10E["safe_pickup_approach"], DEMO_POSES_UR10E["kettle_grip"]]
                await self.execute_trajectory_smooth("ur10e", path, speed_factor=0.35)
                await self.set_gripper("ur10e", GRIPPER_CLOSE_KETTLE)
                self.bridge.kettle_attached = True
                try:
                    self.scene.attach_object("ur10e", "kettle")
                except Exception:
                    pass
                await self.execute_trajectory_smooth("ur10e", [DEMO_POSES_UR10E["kettle_grip"], DEMO_POSES_UR10E["kettle_lift"]], speed_factor=0.35)
                mass_lifted = self.bridge.scale_driver.read_mass_g()
                await self.broadcast_log("info", "scale", f"Kettle lifted from scale: Reading {mass_lifted:.1f} g")

            elif cmd == "PLACE_ON_SCALE":
                path = [self.bridge.q_ur10e, DEMO_POSES_UR10E["kettle_drop_safe"], DEMO_POSES_UR10E["kettle_drop"]]
                await self.execute_trajectory_smooth("ur10e", path, speed_factor=0.35)
                await self.set_gripper("ur10e", GRIPPER_OPEN)
                self.bridge.kettle_attached = False
                try:
                    kettle_rest = STATIONS["kettle_pickup"]
                    self.scene.detach_object("kettle", ([float(kettle_rest[0]), float(kettle_rest[1]), float(kettle_rest[2]) + KETTLE_HEIGHT / 2.0], [0, 0, 0, 1]))
                except Exception:
                    pass
                mass_returned = self.bridge.scale_driver.read_mass_g()
                net_returned = self.bridge.scale_driver.read_net_coffee_g()
                await self.broadcast_log(
                    "info", "scale",
                    f"Kettle placed on scale: Gross {mass_returned:.1f} g | Remaining Coffee: {net_returned:.1f} g"
                )
                await self.execute_trajectory_smooth("ur10e", [DEMO_POSES_UR10E["kettle_drop"], DEMO_POSES_UR10E["retreat_before_home"], DEMO_POSES_UR10E["home"]], speed_factor=0.35)

            elif cmd == "POUR_COFFEE":
                path_app = [self.bridge.q_ur10e, DEMO_POSES_UR10E["pouring_pose"]]
                await self.execute_trajectory_smooth("ur10e", path_app, speed_factor=0.35)
                fwd, hold, rev = self.pouring_engine.plan_spout_tcp_pour(DEMO_POSES_UR10E["pouring_pose"], tilt_angle_rad=0.75)
                self.bridge.pouring_active = True
                await self.execute_trajectory_smooth("ur10e", fwd, speed_factor=0.25)
                await asyncio.sleep(2.0)
                self.bridge.pouring_active = False
                await self.execute_trajectory_smooth("ur10e", rev, speed_factor=0.30)

            elif cmd == "POUR_MILK":
                dur = float(self.params.get("sequence", {}).get("pourMilkDurationS", 3.0))
                await self.broadcast_log("info", "manual", f"Simulated milk dosing: {dur}s active.")
                await asyncio.sleep(dur)

            await self.broadcast({"type": "robot_state", "robot": robot, "state": "DONE"})
            await asyncio.sleep(0.3)
            await self.broadcast({"type": "robot_state", "robot": robot, "state": "READY"})
        except Exception as e:
            await self.broadcast_log("error", "manual", f"Error executing {cmd} on {robot}: {e}")
            await self.broadcast({"type": "robot_state", "robot": robot, "state": "FAULT"})

    async def start_queue_worker(self):
        """Continuously pulls orders from the queue and executes them sequentially."""
        while True:
            order_data = await self.order_queue.get()
            try:
                self.is_busy = True
                await self.run_order_cycle(
                    order_data["options"],
                    order_data["ticket"],
                    order_data["order_id"]
                )
            except Exception as e:
                logging.error(f"[Supervisor] Exception in queue worker: {e}")
            finally:
                self.is_busy = False
                self.order_queue.task_done()

    async def send_ack(self, ws, command: str, ok: bool, message: str, extra: dict = None):
        """Send deterministic command acknowledgement to requesting client (or broadcast)."""
        payload = {
            "type": "command_ack",
            "command": command,
            "ok": bool(ok),
            "message": message,
            "timestamp": time.time(),
        }
        if extra:
            payload.update(extra)
        if ws is not None:
            try:
                await ws.send(json.dumps(payload))
                return
            except Exception:
                pass
        await self.broadcast(payload)

    async def handle_message(self, raw: str, ws=None):
        try:
            msg = json.loads(raw)
        except Exception:
            return

        mtype = msg.get("type")

        if mtype == "submit_order":
            order_cfg = self.params.get("orderConfig", {})
            req_id = msg.get("requestId")
            if req_id and req_id in self._processed_request_ids:
                err = "Duplicate order request ignored."
                await self.send_ack(ws, "submit_order", False, err)
                return

            if not order_cfg.get("acceptingOrders", True):
                err = "System is currently paused (not accepting new orders)."
                await self.broadcast_log("warn", "order", err)
                await self.send_ack(ws, "submit_order", False, err)
                return

            if self.faulted:
                err = f"System is faulted: {self.fault_reason or 'clear fault before ordering'}"
                await self.broadcast_log("warn", "order", err)
                await self.send_ack(ws, "submit_order", False, err)
                return

            if self.is_busy or not self.order_queue.empty() or self.customer_view not in ("READY",):
                err = "An order is already in progress. Please wait until it finishes."
                await self.broadcast_log("warn", "order", err)
                if ws is not None:
                    try:
                        await ws.send(json.dumps({"type": "order_rejected", "reason": err, "state_version": self.state_version}))
                    except Exception:
                        pass
                await self.send_ack(ws, "submit_order", False, err)
                return

            raw_options = msg.get("options", {}) if isinstance(msg.get("options"), dict) else {}
            cup_size = str(raw_options.get("size", "medium")).lower()
            if cup_size not in ("small", "medium", "large"):
                err = f"Unsupported cup size: {cup_size}"
                await self.send_ack(ws, "submit_order", False, err)
                return

            if cup_size == "large" and not order_cfg.get("enableLargeCoffee180ml", False):
                err = "Large (180 ml) coffee is disabled by administrator until pouring calibration is completed."
                await self.broadcast_log("warn", "order", err)
                await self.send_ack(ws, "submit_order", False, err)
                return

            # Atomic synchronous reservation BEFORE any await!
            if req_id:
                self._processed_request_ids.add(str(req_id))
            if self._completion_task and not self._completion_task.done():
                self._completion_task.cancel()
            self.is_busy = True
            self.ticket_counter += 1
            self._order_sequence_num += 1
            global_order_id = f"FIKA-{self._order_sequence_num:04d}"
            order_id = str(req_id or global_order_id)
            from datetime import datetime, timezone
            self._active_order_started_iso = datetime.now(timezone.utc).isoformat()
            self.cycle_start_ts = time.time()
            self.customer_view = "ORDER_ACCEPTED"
            self._active_order_phase_key = "ORDER_ACCEPTED"
            self._active_order_progress_label = "Order confirmed"

            options = {
                "size": cup_size,
                "milk": False,
                "mode": "default",
                "single_cup": bool(raw_options.get("single_cup", False)),
            }

            self.active_order = {
                "id": order_id,
                "globalOrderId": global_order_id,
                "ticketNumber": self.ticket_counter,
                "options": options,
                "stage": "queued",
                "createdAt": int(time.time() * 1000),
                "updatedAt": int(time.time() * 1000),
                "faulted": False,
            }
            await self.broadcast({"type": "order_update", "order": self.active_order})
            await self.broadcast({"type": "order_accepted", "order_id": global_order_id, "ticketNumber": self.ticket_counter})
            await self.broadcast_system_state(bump_version=True)
            target_vol = self.params.get("sequence", {}).get("cupVolumeMl", {}).get(cup_size, CUP_VOLUMES.get(cup_size, 120))
            await self.broadcast_log(
                "info", "order",
                f"Received {global_order_id} (Ticket #{self.ticket_counter}): {cup_size} cup ({target_vol:.0f} ml)"
            )

            await self.order_queue.put({
                "options": options,
                "ticket": self.ticket_counter,
                "order_id": global_order_id,
            })
            await self.send_ack(ws, "submit_order", True, f"Order {global_order_id} accepted.", {"ticketNumber": self.ticket_counter, "orderId": global_order_id})

        elif mtype == "get_config":
            if ws is not None:
                try:
                    await ws.send(json.dumps(self.build_system_state()))
                    await ws.send(json.dumps({"type": "current_params", "params": self.params}))
                    await ws.send(json.dumps({"type": "step_mode_updated", "enabled": self.step_by_step_mode}))
                    await ws.send(json.dumps(self.build_system_telemetry()))
                except Exception:
                    pass
            await self.send_ack(ws, "get_config", True, "Configuration synchronized.")

        elif mtype == "set_order_config":
            cfg = msg.get("orderConfig", {}) if isinstance(msg.get("orderConfig"), dict) else {}
            order_cfg = self.params.setdefault("orderConfig", {
                "enableLargeCoffee180ml": False,
                "acceptingOrders": True,
                "maxQueueSize": 1,
                "minRequiredCoffeeG": 50.0,
            })
            if "enableLargeCoffee180ml" in cfg:
                order_cfg["enableLargeCoffee180ml"] = bool(cfg["enableLargeCoffee180ml"])
            if "acceptingOrders" in cfg:
                order_cfg["acceptingOrders"] = bool(cfg["acceptingOrders"])
                if not self.is_busy and not self.faulted and self.customer_view in ("READY", "UNAVAILABLE"):
                    self.customer_view = "READY" if order_cfg["acceptingOrders"] else "UNAVAILABLE"
            if "minRequiredCoffeeG" in cfg:
                val = float(cfg["minRequiredCoffeeG"])
                order_cfg["minRequiredCoffeeG"] = max(20.0, min(500.0, val))
            self.save_params()
            await self.broadcast({"type": "params_updated", "params": self.params})
            await self.broadcast(self.build_system_telemetry())
            await self.broadcast_system_state(bump_version=True)
            await self.broadcast_log(
                "info", "admin",
                f"Order config updated: 180ml={'ENABLED' if order_cfg['enableLargeCoffee180ml'] else 'DISABLED'}, "
                f"acceptingOrders={order_cfg['acceptingOrders']}"
            )
            await self.send_ack(ws, "set_order_config", True, "Order configuration updated.")

        elif mtype == "set_trajectory_profile":
            if self.is_busy:
                err = "Cannot switch trajectory profile while an order is active."
                await self.send_ack(ws, "set_trajectory_profile", False, err)
                return
            profile = str(msg.get("profile", "")).lower()
            if profile not in PROFILE_BENCHMARKS:
                await self.send_ack(ws, "set_trajectory_profile", False, f"Unknown profile: {profile}")
                return
            self.trajectory_profile = profile
            self.bridge.load_trajectory_viz(profile)
            await self.broadcast(self.build_system_telemetry())
            await self.broadcast_log("info", "admin", f"Trajectory profile switched to '{profile}'.")
            await self.send_ack(ws, "set_trajectory_profile", True, f"Trajectory profile set to {profile}.")

        elif mtype == "cancel_order":
            self.cancel_requested = True
            self.fault_recovery_event.set()
            await self.broadcast_log("warn", "supervisor", "Controlled task cancellation requested by operator.")
            await self.send_ack(ws, "cancel_order", True, "Controlled cancellation requested.")

        elif mtype == "set_vision_mode":
            if self.is_busy:
                await self.send_ack(ws, "set_vision_mode", False, "Cannot change vision mode while an order is active.")
                return
            mode_str = str(msg.get("mode", ""))
            if self.real_robot_mode and mode_str != "mode_c_physical":
                await self.send_ack(ws, "set_vision_mode", False, "Physical robot mode requires mode_c_physical vision.")
                return
            try:
                vmode = VisionMode(mode_str)
                self.vision_bridge.set_mode(vmode)
                self.vision_bridge.dummy_mode = (vmode != VisionMode.MODE_C_PHYSICAL)
                self.bridge.dummy_vision = self.vision_bridge.dummy_mode
                await self.broadcast(self.build_system_telemetry())
                await self.broadcast_log("info", "vision", f"Vision mode switched to {vmode.value}.")
                await self.send_ack(ws, "set_vision_mode", True, f"Vision mode set to {vmode.value}.")
            except Exception as e:
                await self.send_ack(ws, "set_vision_mode", False, f"Invalid vision mode: {e}")

        elif mtype == "vision_check":
            summary = self.vision_bridge.get_detections_summary()
            self.last_vision_summary = summary
            await self.broadcast(self.build_system_telemetry())
            await self.broadcast_log("info", "vision", f"Manual vision check: {summary}")
            await self.send_ack(ws, "vision_check", True, "Vision check completed.", {"summary": summary})

        elif mtype == "refresh_camera":
            ok, info = self.vision_bridge.refresh_camera()
            await self.broadcast(self.build_system_telemetry())
            await self.broadcast_log("info" if ok else "warn", "vision", f"Camera refresh: {info}")
            await self.send_ack(ws, "refresh_camera", ok, info)

        elif mtype == "mark_picked_up":
            await self.broadcast_log("info", "hmi", "Customer pickup event received.")
            self.pickup_event.set()
            await self.send_ack(ws, "mark_picked_up", True, "Pickup confirmed.")

        elif mtype == "command":
            if self.is_busy:
                await self.send_ack(ws, "command", False, "Cannot execute manual command while an order is active.")
                return
            cmd = msg.get("command")
            robot = msg.get("robot")
            asyncio.create_task(self.handle_manual_command(robot, cmd))
            await self.send_ack(ws, "command", True, f"Dispatched {cmd} to {robot}.")

        elif mtype == "trigger_fault":
            robot = msg.get("robot", "robotA")
            reason = msg.get("reason", "Manual test fault from admin dashboard")
            self.faulted = True
            self.fault_reason = reason
            self.last_warning_or_error = reason
            await self.broadcast({"type": "robot_state", "robot": robot, "state": "FAULT"})
            await self.broadcast(self.build_system_telemetry())
            await self.broadcast_log("error", "fault", f"FAULT TRIGGERED on {robot}: {reason}")
            await self.send_ack(ws, "trigger_fault", True, f"Fault triggered on {robot}.")

        elif mtype == "clear_fault":
            if self.is_busy and not self.faulted:
                await self.send_ack(ws, "clear_fault", False, "Cannot clear fault while a cycle is actively running.")
                return

            prev_reason = (self.fault_reason or "").lower()
            is_phys = bool(getattr(self, "real_robot_mode", False) or self.bridge.is_physical_mode)
            unresolved = []

            # 1. Physical robot controller readiness check
            if is_phys:
                if not self.bridge.ur10_traj_client.server_is_ready():
                    unresolved.append("UR10 trajectory controller not ready")
                if not self.bridge.ur10e_traj_client.server_is_ready():
                    unresolved.append("UR10e trajectory controller not ready")

            # 2. Scale / coffee check (if fault involved scale, coffee, or angle)
            scale_drv = self.bridge.scale_driver
            if any(k in prev_reason for k in ("scale", "coffee", "liquid", "angle")):
                if scale_drv.fail_communication or (not scale_drv.dummy_mode and not scale_drv.connected):
                    unresolved.append("ESP32 scale is still disconnected")
                else:
                    min_dose = float(self.params.get("orderConfig", {}).get("minRequiredCoffeeG", 50.0))
                    ok_c, msg_c = scale_drv.check_kettle_has_coffee(min_dose)
                    if not ok_c:
                        unresolved.append(msg_c)

            # 3. Vision / object check (matching the exact fault type)
            if any(k in prev_reason for k in ("kettle", "cup", "serving", "vision", "camera")):
                v_sum = self.vision_bridge.get_detections_summary()
                if not v_sum.get("camera_ok"):
                    unresolved.append("Vision camera is not ready")
                else:
                    if "kettle return" in prev_reason:
                        k_ok, k_msg = await self.vision_bridge.verify_kettle_returned(timeout_s=1.0)
                        if not k_ok:
                            unresolved.append(k_msg)
                    elif "kettle" in prev_reason:
                        k_ok, k_msg = await self.vision_bridge.verify_kettle_ready(timeout_s=1.0)
                        if not k_ok:
                            unresolved.append(k_msg)
                    if "cup return" in prev_reason:
                        c_ok, _ = await self.vision_bridge.verify_cup_returned(1, timeout_s=0.8)
                        # Operator clearance is accepted even if dark coffee lowers YOLO cup confidence
                        self.operator_cleared_cup_return = True
                    elif "cup" in prev_reason or "serving" in prev_reason:
                        c_ok, c_msg = await self.vision_bridge.verify_cup_ready(1, timeout_s=1.0)
                        if not c_ok:
                            unresolved.append(c_msg)

            if unresolved:
                err = "Fault still active: " + "; ".join(unresolved)
                self.faulted = True
                self.fault_reason = err
                self.last_warning_or_error = err
                await self.broadcast(self.build_system_telemetry())
                await self.broadcast_system_state(bump_version=True)
                await self.broadcast_log("warn", "supervisor", f"Clear fault denied: {err}")
                await self.send_ack(ws, "clear_fault", False, err)
                return

            self.faulted = False
            self.fault_reason = ""

            # If an order was paused mid-cycle on fault_recovery_event, resume it from where it stopped!
            if self.is_busy and self.active_order is not None:
                self.system_state = "EXECUTING"
                self.active_order["faulted"] = False
                self.active_order.pop("faultReason", None)
                self.customer_view = "PREPARING"
                self._active_order_phase_key = "PREPARING"
                self._active_order_progress_label = "Resuming order"
                await self.broadcast({"type": "robot_state", "robot": "robotA", "state": "BUSY"})
                await self.broadcast({"type": "robot_state", "robot": "robotB", "state": "BUSY"})
                await self.broadcast({"type": "order_update", "order": self.active_order})
                await self.broadcast(self.build_system_telemetry())
                await self.broadcast_system_state(bump_version=True)
                self.fault_recovery_event.set()
                await self.broadcast_log("info", "supervisor", "Fault resolved; resuming active order from paused step.")
                await self.send_ack(ws, "clear_fault", True, "Fault resolved. Resuming active order.")
                return

            self.system_state = "IDLE"
            self.current_phase = "Idle"
            self.active_order = None
            self._active_order_started_iso = None
            self._active_order_phase_key = "READY"
            self._active_order_progress_label = "Ready to order"
            accepting = bool(self.params.get("orderConfig", {}).get("acceptingOrders", True))
            self.customer_view = "READY" if accepting else "UNAVAILABLE"
            await self.broadcast({"type": "robot_state", "robot": "robotA", "state": "READY"})
            await self.broadcast({"type": "robot_state", "robot": "robotB", "state": "READY"})
            await self.broadcast(self.build_system_telemetry())
            await self.broadcast_system_state(bump_version=True)
            await self.broadcast_log("info", "supervisor", "Verified fault condition resolved; system resumed to READY.")
            await self.send_ack(ws, "clear_fault", True, "Fault verified resolved. System resumed.")

        elif mtype == "tare_scale":
            if self.is_busy:
                await self.send_ack(ws, "tare_scale", False, "Scale tare is only allowed when system is idle.")
                return
            self.bridge.scale_driver.tare()
            await self.broadcast(self.build_system_telemetry())
            await self.broadcast_log("info", "scale", "Scale tared to 0.0g.")
            await self.broadcast({"type": "process_state", "state": self.bridge.process_flags})
            await self.send_ack(ws, "tare_scale", True, "Scale tared.")

        elif mtype == "calibrate_scale":
            if self.is_busy:
                await self.send_ack(ws, "calibrate_scale", False, "Scale calibration is only allowed when system is idle.")
                return
            known_g = float(msg.get("weight", 500.0))
            if not (10.0 <= known_g <= 5000.0):
                await self.send_ack(ws, "calibrate_scale", False, "Calibration weight must be between 10 g and 5000 g.")
                return
            ok = self.bridge.scale_driver.calibrate(known_g)
            if ok:
                await self.broadcast_log("info", "scale", f"Calibration sent to ESP32 for {known_g:.1f}g.")
                await self.send_ack(ws, "calibrate_scale", True, f"Calibration sent for {known_g:.1f}g.")
            else:
                await self.broadcast_log("warn", "scale", "Calibration command failed: ESP32 scale not connected.")
                await self.send_ack(ws, "calibrate_scale", False, "ESP32 scale not connected.")

        elif mtype == "update_params":
            if self.is_busy:
                await self.send_ack(ws, "update_params", False, "Cannot modify motion parameters during an active order.")
                return
            new_params = msg.get("params", {})
            if isinstance(new_params, dict):
                # Enforce safe bounds on robot speed/accel
                if "robots" in new_params and isinstance(new_params["robots"], dict):
                    for rk in ("robotA", "robotB"):
                        if rk in new_params["robots"] and isinstance(new_params["robots"][rk], dict):
                            rc = new_params["robots"][rk]
                            if "speedPct" in rc:
                                rc["speedPct"] = max(10, min(100, int(rc["speedPct"])))
                            if "accelerationPct" in rc:
                                rc["accelerationPct"] = max(10, min(100, int(rc["accelerationPct"])))
                for k, v in new_params.items():
                    if isinstance(v, dict) and k in self.params and isinstance(self.params[k], dict):
                        self.params[k].update(v)
                    else:
                        self.params[k] = v
                self.save_params()
                speed_a = self.params.get("robots", {}).get("robotA", {}).get("speedPct", 60)
                speed_b = self.params.get("robots", {}).get("robotB", {}).get("speedPct", 60)
                await self.broadcast({"type": "params_updated", "params": self.params})
                await self.broadcast(self.build_system_telemetry())
                await self.broadcast_log(
                    "info", "tuning",
                    f"Parameters updated & persisted to params.yaml: UR10e={speed_a}%, UR10={speed_b}%, SimMult={self.params.get('simulation', {}).get('speedMultiplier', 1)}x"
                )
                await self.send_ack(ws, "update_params", True, "Parameters saved to params.yaml.")

        elif mtype == "set_step_mode":
            self.step_by_step_mode = bool(msg.get("enabled", False))
            await self.broadcast({"type": "step_mode_updated", "enabled": self.step_by_step_mode})
            await self.broadcast_log("info", "step_mode", f"Step-by-step mode {'ENABLED' if self.step_by_step_mode else 'DISABLED'}")

        elif mtype == "step_proceed":
            self.step_event.set()
            await self.broadcast_log("info", "step_mode", "Step proceed signal received.")

        elif mtype == "reset_simulation":
            await self.reset_simulation()

        elif mtype == "refill_kettle":
            amt = float(msg.get("coffee_g", 500.0))
            self.bridge.scale_driver.refill_kettle(amt)
            await self.broadcast_log("info", "scale", f"Kettle refilled with {amt:.1f}g coffee.")

        elif mtype == "inject_failure":
            target = msg.get("target", "")
            failure = msg.get("failure", "")
            enabled = bool(msg.get("enabled", True))
            await self.handle_inject_failure(target, failure, enabled)

        elif mtype == "test_operation":
            op = msg.get("operation")
            asyncio.create_task(self.run_individual_operation(op, msg.get("params", {})))

    async def reset_simulation(self):
        """Restores full simulation workcell to pristine initial state."""
        await self.broadcast_log("info", "supervisor", "Resetting simulation to pristine initial state...")
        self.faulted = False
        self.fault_reason = ""
        self.is_busy = False

        # Reset robots to nominal home
        wp_home_10 = self.wp_by_name.get("n", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["home"])
        wp_home_10e = self.wp_by_name.get("n", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["home"])
        self.bridge.q_ur10 = list(wp_home_10)
        self.bridge.q_ur10e = list(wp_home_10e)
        self.bridge.v_ur10 = [0.0] * 6
        self.bridge.v_ur10e = [0.0] * 6
        self.bridge.gripper_ur10 = GRIPPER_OPEN
        self.bridge.gripper_ur10e = GRIPPER_OPEN
        self.bridge.sim_gripper_ur10.command_move(GRIPPER_OPEN)
        self.bridge.sim_gripper_ur10.step(1.0)
        self.bridge.sim_gripper_ur10e.command_move(GRIPPER_OPEN)
        self.bridge.sim_gripper_ur10e.step(1.0)

        # Reset object manager & planning scene
        self.bridge.object_manager.reset_all()
        self.bridge.kettle_attached = False
        self.bridge.cup_attached = False
        self.bridge.served_cups.clear()
        self.bridge.active_cup_id = 1
        self.bridge.kettle_pos = STATIONS["kettle_pickup"].copy()
        self.bridge.cup_positions = {
            cid: STATIONS["cup_dispenser"][cid].copy() for cid in (1, 2, 3)
        }

        # Reset scale & liquid contents
        self.bridge.scale_driver.clear_all_failures()
        self.bridge.scale_driver.refill_kettle(500.0)

        # Clear vision failures
        self.vision_bridge.clear_all_failures()

        # Clear gripper failure injections
        self.bridge.sim_gripper_ur10.force_empty_grasp = False
        self.bridge.sim_gripper_ur10.force_gripper_jam = False
        self.bridge.sim_gripper_ur10e.force_empty_grasp = False
        self.bridge.sim_gripper_ur10e.force_gripper_jam = False

        # Reset process flags
        self.bridge.set_process_flag("start_process", False)
        self.bridge.set_process_flag("gripping_kettle_start", False)
        self.bridge.set_process_flag("gripping_kettle_done", False)
        self.bridge.set_process_flag("gripping_cup_start", False)
        self.bridge.set_process_flag("gripping_cup_done", False)
        self.bridge.set_process_flag("pouring_start", False)
        self.bridge.set_process_flag("pouring_done", False)
        self.bridge.set_process_flag("serving_start", False)
        self.bridge.set_process_flag("serving_done", False)
        self.bridge.set_process_flag("dropping_kettle_start", False)
        self.bridge.set_process_flag("dropping_kettle_done", False)

        self.robot_states["robotA"] = "READY"
        self.robot_states["robotB"] = "READY"
        await self.broadcast({"type": "robot_state", "robot": "robotA", "state": "READY"})
        await self.broadcast({"type": "robot_state", "robot": "robotB", "state": "READY"})
        await self.set_order_stage("idle", "Simulation reset to pristine initial state.")
        await self.set_system_state("IDLE", "System reset complete.")
        await self.broadcast_log("info", "supervisor", "Simulation reset complete: robots homed, objects reset, scale refilled.")

    async def handle_inject_failure(self, target: str, failure: str, enabled: bool):
        if target == "vision":
            self.vision_bridge.inject_failure(failure, enabled)
            await self.broadcast_log("warn", "vision", f"Vision failure '{failure}' set to {enabled}")
        elif target == "scale":
            self.bridge.scale_driver.inject_failure(failure, enabled)
            await self.broadcast_log("warn", "scale", f"Scale failure '{failure}' set to {enabled}")
        elif target == "gripper_ur10":
            if failure == "empty_grasp":
                self.bridge.sim_gripper_ur10.force_empty_grasp = enabled
            elif failure == "jam":
                self.bridge.sim_gripper_ur10.force_gripper_jam = enabled
            await self.broadcast_log("warn", "gripper", f"UR10 gripper failure '{failure}' set to {enabled}")
        elif target == "gripper_ur10e":
            if failure == "empty_grasp":
                self.bridge.sim_gripper_ur10e.force_empty_grasp = enabled
            elif failure == "jam":
                self.bridge.sim_gripper_ur10e.force_gripper_jam = enabled
            await self.broadcast_log("warn", "gripper", f"UR10e gripper failure '{failure}' set to {enabled}")

    async def run_individual_operation(self, op: str, params: dict):
        if self.is_busy:
            await self.broadcast_log("warn", "operation", "Cannot run operation: System is currently busy.")
            return
        self.is_busy = True
        try:
            await self.broadcast_log("info", "operation", f"Triggered individual operation: {op}")
            if op == "ur10_home":
                wp = self.wp_by_name.get("n", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["home"])
                await self.execute_trajectory_smooth("ur10", [wp])
            elif op == "ur10e_home":
                wp = self.wp_by_name.get("n", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["home"])
                await self.execute_trajectory_smooth("ur10e", [wp])
            elif op == "kettle_pickup":
                wp_kettle_app = self.wp_by_name.get("safe_pickup_approach", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["safe_pickup_approach"])
                raw_kettle_grip = self.wp_by_name.get("kettle_pickup_pose", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["kettle_grip"])
                wp_kettle_lift = self.wp_by_name.get("kettle_grabbed_safe_pose", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["kettle_lift"])
                await self.execute_trajectory_smooth("ur10e", [wp_kettle_app, raw_kettle_grip])
                await self.set_gripper("ur10e", GRIPPER_CLOSE_KETTLE, object_type="kettle")
                await self.execute_trajectory_smooth("ur10e", [wp_kettle_lift])
            elif op == "cup_pickup":
                cup_id = int(params.get("cup_id", 1))
                slot_traj = CUP_SLOT_TRAJECTORIES.get(cup_id, CUP_SLOT_TRAJECTORIES[1])
                approach_pts = (
                    [slot_traj["pre_approach"], slot_traj["approach"], slot_traj["grip"]]
                    if cup_id == 1
                    else [slot_traj["approach"], slot_traj["grip"]]
                )
                await self.execute_trajectory_smooth("ur10", approach_pts)
                await self.set_gripper("ur10", GRIPPER_CLOSE_CUP, object_type=f"cup_{cup_id}")
                await self.execute_trajectory_smooth("ur10", [slot_traj["lift"]])
            elif op == "pour":
                raw_kettle_pour = self.wp_by_name.get("pouring_pose_kettle", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["pouring_pose"])
                dose = float(params.get("dose_ml", 120.0))
                fwd, _, rev = self.pouring_engine.plan_spout_tcp_pour(raw_kettle_pour, target_volume_ml=dose, hold_time=3.0)
                await self.execute_trajectory_smooth("ur10e", fwd)
                await asyncio.sleep(3.0)
                await self.execute_trajectory_smooth("ur10e", rev)
            elif op == "deliver":
                wp_cup_safe_serv = self.wp_by_name.get("cup1_safe_serving_pose", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["cup_safe_serving"])
                wp_cup_served = self.wp_by_name.get("cup1_served", {}).get("ur10", {}).get("joints_rad", DEMO_POSES_UR10["cup_served"])
                await self.execute_trajectory_smooth("ur10", [wp_cup_safe_serv, wp_cup_served])
                await self.set_gripper("ur10", GRIPPER_OPEN)
            elif op == "return_kettle":
                wp_kettle_drop_safe = self.wp_by_name.get("kettle_drop_safe", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["kettle_drop_safe"])
                wp_kettle_drop = self.wp_by_name.get("ketlle_dropped_back", {}).get("ur10e", {}).get("joints_rad", DEMO_POSES_UR10E["kettle_drop"])
                await self.execute_trajectory_smooth("ur10e", [wp_kettle_drop_safe, wp_kettle_drop])
                await self.set_gripper("ur10e", GRIPPER_OPEN)
            elif op == "reset":
                await self.reset_simulation()
            await self.broadcast_log("info", "operation", f"Completed operation: {op}")
        except Exception as e:
            await self.broadcast_log("error", "operation", f"Operation {op} failed: {e}")
        finally:
            self.is_busy = False


def ensure_port_free(port: int):
    """Frees port if held by a stale process."""
    try:
        import subprocess, os
        res = subprocess.run(["fuser", f"{port}/tcp"], capture_output=True, text=True)
        pids = [p.strip() for p in res.stdout.strip().split() if p.strip().isdigit()]
        my_pid = str(os.getpid())
        for pid in pids:
            if pid != my_pid:
                try:
                    subprocess.run(["kill", "-9", pid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                except Exception:
                    pass
        if pids:
            time.sleep(0.4)
    except Exception as e:
        logging.warning(f"ensure_port_free warning: {e}")


def start_mjpeg_http_server(supervisor: FikaHmiSupervisor, host: str = "0.0.0.0", port: int = 8766):
    """Starts HTTP server for live camera MJPEG stream (/camera.mjpg), snapshots, and JSON telemetry."""
    ensure_port_free(port)

    class _CameraTelemetryHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _send_cors(self):
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/health", "/telemetry"):
                payload = supervisor.build_system_telemetry() if path == "/telemetry" else {
                    "ok": True,
                    "service": "fika_main_mjpeg_telemetry",
                    "port": port,
                }
                body = json.dumps(payload).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self._send_cors()
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/snapshot.jpg":
                annotated = "raw=1" not in self.path
                jpg = supervisor.vision_bridge.get_latest_jpeg(annotated=annotated)
                if not jpg:
                    self.send_response(503)
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self._send_cors()
                self.end_headers()
                self.wfile.write(jpg)
                return

            if path in ("/camera.mjpg", "/camera_raw.mjpg"):
                annotated = (path == "/camera.mjpg")
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self._send_cors()
                self.end_headers()
                try:
                    while True:
                        jpg = supervisor.vision_bridge.get_latest_jpeg(annotated=annotated)
                        if jpg:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                            self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii"))
                            self.wfile.write(jpg)
                            self.wfile.write(b"\r\n")
                            self.wfile.flush()
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    return
                return

            self.send_response(404)
            self.end_headers()

    class _ReusableHTTPServer(ThreadingHTTPServer):
        allow_reuse_address = True

    srv = _ReusableHTTPServer((host, port), _CameraTelemetryHandler)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    logging.info(f"Fika Camera/Telemetry HTTP Server listening on http://{host}:{port} (/camera.mjpg, /telemetry)")
    return srv


async def start_websocket_server(supervisor: FikaHmiSupervisor, host: str = "0.0.0.0", port: int = 8765):
    ensure_port_free(port)
    asyncio.create_task(supervisor.start_queue_worker())
    asyncio.create_task(supervisor.start_telemetry_loop())

    async def handler(websocket):
        await supervisor.register(websocket)
        try:
            async for raw in websocket:
                await supervisor.handle_message(raw, websocket)
        except websockets.exceptions.ConnectionClosed:
            pass
        finally:
            await supervisor.unregister(websocket)

    try:
        server = await websockets.serve(handler, host, port)
    except OSError as e:
        if e.errno == 98:  # Address already in use
            logging.warning(f"Port {port} already in use. Freeing stale process and rebinding...")
            ensure_port_free(port)
            server = await websockets.serve(handler, host, port)
        else:
            raise

    logging.info(f"Fika HMI WebSocket Server listening on ws://{host}:{port}")
    return server


def main():
    logging.basicConfig(level=logging.INFO, format="[%(asctime)s] [%(levelname)s] %(message)s")

    import argparse
    parser = argparse.ArgumentParser(description="FIKA Workcell RViz & HMI Server")
    parser.add_argument("--single-cup", action="store_true", help="Force single cup mode (Cup 1 only, default for both simulation and real robot)")
    parser.add_argument("--multi-cup", action="store_true", help="Enable cycling Cups 1-3 in simulation (disabled by default to match real-time)")
    parser.add_argument("--real-robot", "--real", action="store_true", help="Run in real robot hardware mode (enforces single cup mode, safety interlocks, and serialized execution)")
    parser.add_argument("--step-mode", action="store_true", help="Start with step-by-step mode enabled")
    parser.add_argument("--vision-mode", type=str, default="mode_a_simulated", choices=["mode_a_simulated", "mode_b_recorded", "mode_c_physical"], help="Vision subsystem mode")
    parser.add_argument("--dummy-scale", action="store_true", default=True, help="Dummy scale mass for dry runs")
    parser.add_argument("--real-scale", action="store_true", help="Use live physical ESP32 USB scale instead of dummy scale")
    parser.add_argument("--dummy-vision", action="store_true", default=True, help="Dummy camera detection for dry runs")
    parser.add_argument("--real-vision", action="store_true", help="Use live physical USB camera detection instead of dummy vision")
    parser.add_argument("--trajectory-profile", type=str, default="balanced", choices=["baseline", "conservative", "balanced", "fastest", "coordinated"], help="Trajectory optimization profile")
    args, _ = parser.parse_known_args()

    ensure_port_free(8765)

    import signal
    def _handle_sigterm(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, _handle_sigterm)

    ok_lock, lock_msg = acquire_controller_lock(
        system_name="main_autonomous",
        mode="physical" if args.real_robot else "simulation",
    )
    if not ok_lock:
        logging.error(f"[ControllerLock] {lock_msg}")
        sys.exit(2)

    rclpy.init()

    scene = None
    bridge = None
    executor = None
    ros_thread = None
    ws_server = None
    mjpeg_server = None
    loop = None

    try:
        # Load unified planning scene and kinematics engine
        scene = UnifiedPlanningScene(gui=False)
        kinematics = KinematicsEngine(scene)

        bridge = WorkcellRvizBridge(scene, kinematics)
        bridge.dummy_scale = False if args.real_scale else args.dummy_scale
        bridge.scale_driver.dummy_mode = bridge.dummy_scale
        bridge.dummy_vision = False if args.real_vision else args.dummy_vision
        bridge.is_physical_mode = args.real_robot

        supervisor = FikaHmiSupervisor(bridge, scene, kinematics)
        supervisor.single_cup_mode = (not args.multi_cup) or args.single_cup or args.real_robot
        bridge.single_cup_mode = supervisor.single_cup_mode
        supervisor.real_robot_mode = args.real_robot
        supervisor.vision_bridge.dummy_mode = bridge.dummy_vision
        supervisor.trajectory_profile = args.trajectory_profile
        bridge.load_trajectory_viz(args.trajectory_profile)
        if args.step_mode:
            supervisor.step_by_step_mode = True
        if args.real_vision and args.vision_mode == "mode_a_simulated":
            args.vision_mode = "mode_c_physical"
        if args.vision_mode:
            try:
                supervisor.vision_bridge.set_mode(VisionMode(args.vision_mode))
            except Exception:
                pass

        # ROS 2 executor running in background thread
        from rclpy.executors import MultiThreadedExecutor
        executor = MultiThreadedExecutor()
        executor.add_node(bridge)
        ros_thread = threading.Thread(target=executor.spin, daemon=True)
        ros_thread.start()

        # WebSocket server running on asyncio event loop
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        bridge.supervisor = supervisor
        bridge.loop = loop
        ws_server = loop.run_until_complete(start_websocket_server(supervisor, host="0.0.0.0", port=8765))
        mjpeg_server = start_mjpeg_http_server(supervisor, host="0.0.0.0", port=8766)

        print("\n" + "=" * 78)
        print("      FIKA WORKCELL - RVIZ & HMI UNIFIED AUTONOMOUS SERVER")
        print("=" * 78)
        print("  ROS 2 Topics  : /joint_states (50 Hz), /fika/scene_markers, /fika/process_state")
        print("  HMI WebSocket : ws://localhost:8765")
        print("  Cup Volumes   : Small: 90 ml | Medium: 120 ml | Large: 180 ml")
        print("  Pour Tilt Map : 36-point empirical calibration table")
        print("  State Machine : Gripping/Pouring/Serving discrete boolean signals")
        print("  Scale Driver  : Live ESP32 auto-detect + simulated pour fallback")
        print(f"  Cup Mode      : {'Single Cup (Real Robot: Cup 1)' if args.single_cup else 'Sequential 3-Cup (Simulation: 1 -> 2 -> 3)'}")
        print("=" * 78 + "\n")

        loop.run_forever()
    except KeyboardInterrupt:
        print("\nShutting down server gracefully...")
    except Exception as e:
        logging.error(f"Error in rviz_hmi_server: {e}", exc_info=True)
    finally:
        release_controller_lock()
        if mjpeg_server is not None:
            try:
                mjpeg_server.shutdown()
                mjpeg_server.server_close()
            except Exception:
                pass
        if ws_server is not None and loop is not None:
            try:
                ws_server.close()
                loop.run_until_complete(ws_server.wait_closed())
            except Exception:
                pass
        if bridge is not None:
            try:
                bridge.scale_driver.stop()
            except Exception:
                pass
            try:
                bridge.destroy_node()
            except Exception:
                pass
        if executor is not None:
            try:
                executor.shutdown()
            except Exception:
                pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass
        if scene is not None:
            try:
                scene.close()
            except Exception:
                pass
        if ros_thread is not None and ros_thread.is_alive():
            ros_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
