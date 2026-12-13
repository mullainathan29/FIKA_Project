"""
FIKA Dual-Robot Autonomous System - Simulated Devices & Physical Parity Layer

Implements high-fidelity simulated hardware models with strict physical parity:
1. SimulatedRobotiqGripper:
   - Continuous 50 Hz finger travel with configurable duration (0.8s).
   - Proximity-based contact detection (TCP within 25mm of object grasp point).
   - Natural empty-air closure (travels to 0.800 rad) when grasping in open space.
   - Failure injection for gripper jam and empty-air closure.
2. SimulatedObjectManager:
   - Physical lifecycle: AT_REST -> GRASPED -> ATTACHED -> TRANSPORTED -> PLACED.
   - In-flight pose sync: {W}T_object = {W}T_tool0 * {tool0}T_object (no mid-air teleportation).
   - PyBullet collision proxy synchronization for carried objects.
"""

from __future__ import annotations

import logging
import math
import time
from enum import Enum, auto
from typing import Any, Dict, Optional, Tuple

import numpy as np
from scipy.spatial.transform import Rotation as R

from fika_autonomous_core.config import (
    CUP_HEIGHT,
    CUP_IN_TOOL0_POS,
    CUP_IN_TOOL0_QUAT,
    GRIPPER_CLOSE_CUP,
    GRIPPER_CLOSE_KETTLE,
    GRIPPER_OPEN,
    KETTLE_HEIGHT,
    KETTLE_IN_TOOL0_POS,
    KETTLE_IN_TOOL0_QUAT,
    STATIONS,
)

logger = logging.getLogger("fika.sim_devices")


class ObjectState(Enum):
    AT_REST = auto()
    GRASP_VERIFIED = auto()
    ATTACHED = auto()
    PLACED = auto()


class SimulatedRobotiqGripper:
    """
    Simulates a physical Robotiq 2F-85 adaptive parallel gripper with contact physics.
    Does NOT report a successful grasp simply because a close command was received;
    requires verified spatial contact with the target object.
    """

    EMPTY_CLOSED_RAD = 0.800
    OPEN_RAD = GRIPPER_OPEN

    def __init__(
        self,
        name: str,
        actuation_duration_s: float = 0.80,
        contact_tolerance_m: float = 0.028,
    ):
        self.name = name
        self.actuation_duration_s = actuation_duration_s
        self.contact_tolerance_m = contact_tolerance_m

        self.current_pos = self.OPEN_RAD
        self.target_pos = self.OPEN_RAD
        self.current_vel = 0.0
        self.is_moving = False
        self.contact_detected = False
        self.grasped_object: Optional[str] = None

        # Failure injection flags
        self.force_empty_grasp = False
        self.force_gripper_jam = False

    def command_move(self, target_pos: float):
        """Commands a generic position move (e.g. open)."""
        if self.force_gripper_jam:
            logger.warning(f"[{self.name}] Gripper jam simulated. Movement ignored.")
            return

        self.target_pos = float(target_pos)
        self.is_moving = abs(self.target_pos - self.current_pos) > 0.005
        if self.target_pos < 0.05:
            # Releasing object
            self.contact_detected = False
            self.grasped_object = None

    def command_grasp(
        self,
        target_pos: float,
        object_name: str,
        robot_tcp_pos: np.ndarray,
        object_center_pos: np.ndarray,
    ):
        """
        Commands an adaptive grasp on a specific physical object.
        If the robot TCP is not within contact tolerance, fingers travel through
        to full empty-air closure (~0.80 rad) and fail grasp verification.
        """
        if self.force_gripper_jam:
            logger.warning(f"[{self.name}] Gripper jam simulated. Fingers failed to actuate.")
            self.target_pos = self.current_pos
            self.contact_detected = False
            self.grasped_object = None
            return

        dist_to_obj = float(np.linalg.norm(robot_tcp_pos - object_center_pos))

        if self.force_empty_grasp or dist_to_obj > self.contact_tolerance_m:
            logger.warning(
                f"[{self.name}] Grasp attempted in empty space (dist: {dist_to_obj*1000:.1f}mm > {self.contact_tolerance_m*1000:.1f}mm). "
                f"Fingers closing through to empty-air limit."
            )
            self.target_pos = self.EMPTY_CLOSED_RAD
            self.contact_detected = False
            self.grasped_object = None
        else:
            # Object contact confirmed
            self.target_pos = float(target_pos)
            self.contact_detected = True
            self.grasped_object = object_name
            logger.info(
                f"[{self.name}] Contact detected with '{object_name}' at dist {dist_to_obj*1000:.1f}mm. "
                f"Holding at {target_pos:.3f} rad."
            )

        self.is_moving = True

    def step(self, dt: float = 0.02):
        """Simulates physical finger movement over time."""
        if not self.is_moving:
            self.current_vel = 0.0
            return

        full_stroke = abs(self.EMPTY_CLOSED_RAD - self.OPEN_RAD)
        speed = full_stroke / max(0.1, self.actuation_duration_s)
        direction = 1.0 if self.target_pos > self.current_pos else -1.0
        step_dist = speed * dt

        if abs(self.target_pos - self.current_pos) <= step_dist:
            self.current_pos = self.target_pos
            self.current_vel = 0.0
            self.is_moving = False
        else:
            self.current_pos += direction * step_dist
            self.current_vel = direction * speed


class SimulatedObjectManager:
    """
    Manages realistic workcell objects (Kettle and Cups 1-3).
    Ensures objects do NOT teleport to grippers in mid-air and maintain continuous
    transformations during transportation.
    """

    def __init__(self, scene=None, kinematics=None):
        self.scene = scene
        self.kin = kinematics

        # Nominal resting positions (workcell_link frame)
        self.initial_kettle_pos = STATIONS["kettle_pickup"].copy()
        self.initial_kettle_quat = np.array([0.0, 0.0, 0.0, 1.0])

        self.initial_cup_positions = {
            cid: STATIONS["cup_dispenser"][cid].copy() for cid in (1, 2, 3)
        }
        self.serving_position = np.array([-0.700, -0.450, 0.021])

        # Live state
        self.kettle_pos = self.initial_kettle_pos.copy()
        self.kettle_quat = self.initial_kettle_quat.copy()
        self.kettle_state = ObjectState.AT_REST
        self.kettle_holder: Optional[str] = None

        self.cup_positions: Dict[int, np.ndarray] = {
            cid: pos.copy() for cid, pos in self.initial_cup_positions.items()
        }
        self.cup_quats: Dict[int, np.ndarray] = {
            cid: np.array([0.0, 0.0, 0.0, 1.0]) for cid in (1, 2, 3)
        }
        self.cup_states: Dict[int, ObjectState] = {
            cid: ObjectState.AT_REST for cid in (1, 2, 3)
        }
        self.cup_holder: Dict[int, Optional[str]] = {cid: None for cid in (1, 2, 3)}

    def reset_all(self):
        """Restores all objects to their initial pristine state."""
        self.kettle_pos = self.initial_kettle_pos.copy()
        self.kettle_quat = self.initial_kettle_quat.copy()
        self.kettle_state = ObjectState.AT_REST
        self.kettle_holder = None

        for cid in (1, 2, 3):
            self.cup_positions[cid] = self.initial_cup_positions[cid].copy()
            self.cup_quats[cid] = np.array([0.0, 0.0, 0.0, 1.0])
            self.cup_states[cid] = ObjectState.AT_REST
            self.cup_holder[cid] = None

        if self.scene:
            try:
                self.scene.detach_object("kettle", (list(self.kettle_pos + [0, 0, KETTLE_HEIGHT/2.0]), [0, 0, 0, 1]))
                for cid in (1, 2, 3):
                    self.scene.detach_object(f"cup_{cid}", (list(self.cup_positions[cid] + [0, 0, CUP_HEIGHT/2.0]), [0, 0, 0, 1]))
            except Exception:
                pass

        logger.info("[ObjectManager] All workcell objects reset to initial table stations.")

    def get_kettle_grasp_target(self) -> np.ndarray:
        """Returns the world tool0 grasp coordinates calibrated to the recorded pickup_pose."""
        return np.array([-0.5831, 0.0514, 0.1551])

    def get_cup_grasp_target(self, cup_id: int) -> np.ndarray:
        """Returns the world tool0 grasp coordinates calibrated to the recorded ur10_grip_pose."""
        base = self.cup_positions.get(cup_id, self.initial_cup_positions[1])
        return base + np.array([0.0453, -0.0829, 0.0856])

    def attach_kettle_to_robot(self, robot_name: str, gripper: SimulatedRobotiqGripper):
        """Attaches kettle to UR10e tool0 frame only after verified physical grasp."""
        if not gripper.contact_detected or gripper.grasped_object != "kettle":
            raise RuntimeError(
                f"Cannot attach kettle: Gripper contact not confirmed (grasped: {gripper.grasped_object}, contact: {gripper.contact_detected})"
            )

        self.kettle_state = ObjectState.ATTACHED
        self.kettle_holder = robot_name
        if self.scene:
            try:
                self.scene.attach_object(robot_name, "kettle")
            except Exception as e:
                logger.warning(f"Failed to attach kettle in planning scene: {e}")
        logger.info(f"[ObjectManager] Kettle successfully attached to {robot_name} tool0.")

    def detach_kettle_from_robot(self, drop_pos: Optional[np.ndarray] = None):
        """Detaches kettle from UR10e and deposits at table/scale location."""
        self.kettle_state = ObjectState.PLACED
        self.kettle_holder = None
        if drop_pos is not None:
            self.kettle_pos = np.array(drop_pos, dtype=float)
        else:
            self.kettle_pos = self.initial_kettle_pos.copy()
        self.kettle_quat = self.initial_kettle_quat.copy()

        if self.scene:
            try:
                self.scene.detach_object("kettle", (list(self.kettle_pos + [0, 0, KETTLE_HEIGHT/2.0]), [0, 0, 0, 1]))
            except Exception:
                pass
        logger.info(f"[ObjectManager] Kettle detached and placed at {self.kettle_pos.round(3)}.")

    def attach_cup_to_robot(self, robot_name: str, cup_id: int, gripper: SimulatedRobotiqGripper):
        """Attaches cup to UR10 tool0 frame only after verified physical grasp."""
        c_name = f"cup_{cup_id}"
        if not gripper.contact_detected or gripper.grasped_object != c_name:
            raise RuntimeError(
                f"Cannot attach {c_name}: Gripper contact not confirmed (grasped: {gripper.grasped_object}, contact: {gripper.contact_detected})"
            )

        self.cup_states[cup_id] = ObjectState.ATTACHED
        self.cup_holder[cup_id] = robot_name
        if self.scene:
            try:
                self.scene.attach_object(robot_name, c_name)
            except Exception as e:
                logger.warning(f"Failed to attach {c_name} in planning scene: {e}")
        logger.info(f"[ObjectManager] Cup {cup_id} successfully attached to {robot_name} tool0.")

    def detach_cup_from_robot(self, cup_id: int, drop_pos: Optional[np.ndarray] = None):
        """Detaches cup from UR10 and deposits at serving plate."""
        self.cup_states[cup_id] = ObjectState.PLACED
        self.cup_holder[cup_id] = None
        if drop_pos is not None:
            self.cup_positions[cup_id] = np.array(drop_pos, dtype=float)
        else:
            self.cup_positions[cup_id] = self.serving_position.copy()

        if self.scene:
            try:
                self.scene.detach_object(f"cup_{cup_id}", (list(self.cup_positions[cup_id] + [0, 0, CUP_HEIGHT/2.0]), [0, 0, 0, 1]))
            except Exception:
                pass
        logger.info(f"[ObjectManager] Cup {cup_id} detached and served at {self.cup_positions[cup_id].round(3)}.")

    def update_attached_poses(self, q_ur10: list[float], q_ur10e: list[float]):
        """
        Continuously updates the 3D poses of attached objects based on robot FK.
        Guarantees that objects move seamlessly with the gripper without teleportation.
        """
        if not self.kin:
            return

        # Update Kettle pose if attached to UR10e
        if self.kettle_state == ObjectState.ATTACHED and self.kettle_holder == "ur10e":
            p_tool0, qrot_tool0 = self.kin.fk("ur10e", q_ur10e)
            r_t0 = R.from_quat(qrot_tool0)
            r_rel = R.from_quat(KETTLE_IN_TOOL0_QUAT)

            self.kettle_pos = p_tool0 + r_t0.apply(KETTLE_IN_TOOL0_POS)
            self.kettle_quat = (r_t0 * r_rel).as_quat()

        # Update Cup poses if attached to UR10
        for cid, state in self.cup_states.items():
            if state == ObjectState.ATTACHED and self.cup_holder[cid] == "ur10":
                p_tool0, qrot_tool0 = self.kin.fk("ur10", q_ur10)
                r_t0 = R.from_quat(qrot_tool0)
                r_rel = R.from_quat(CUP_IN_TOOL0_QUAT)

                self.cup_positions[cid] = p_tool0 + r_t0.apply(CUP_IN_TOOL0_POS)
                self.cup_quats[cid] = (r_t0 * r_rel).as_quat()
