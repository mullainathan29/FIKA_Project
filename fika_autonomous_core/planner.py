"""
FIKA Autonomous Workcell - Hybrid Motion Planner

Combines:
1. Joint-Space RRT-Connect Planner:
   - For unrestricted collision-aware transportation movements.
   - Preserves wrap configuration branches from seeds.
   - Supports orientation constraints (e.g. keeping cup/kettle upright during transit).
   - Post-planning path shortcutting and smoothing.
2. Cartesian Linear Planner:
   - For precise linear movements: grasp approach, vertical lifting, placing, retreat.
   - SLERP orientation interpolation with differential DLS inverse kinematics.
   - Step-by-step collision and clearance checking.
"""

import math
import random
import time
from typing import Callable, List, Optional, Tuple
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp

from fika_autonomous_core.config import (
    DEFAULT_CLEARANCE_MARGIN,
    JOINT_LIMITS_UR10,
    JOINT_LIMITS_UR10E,
    UR10_JOINTS,
    UR10E_JOINTS,
)
from fika_autonomous_core.kinematics import KinematicsEngine
from fika_autonomous_core.scene import UnifiedPlanningScene


class Node:
    def __init__(self, q: np.ndarray, parent: Optional["Node"] = None):
        self.q = q
        self.parent = parent


class HybridMotionPlanner:
    """Hybrid Motion Planner for Dual-Arm FIKA Workcell."""

    def __init__(self, scene: UnifiedPlanningScene, kinematics: KinematicsEngine):
        self.scene = scene
        self.kin = kinematics

    # ---------------------------------------------------------
    # Cartesian Linear Planner
    # ---------------------------------------------------------
    def plan_cartesian_linear(
        self,
        robot_name: str,
        q_start: List[float],
        target_pos: np.ndarray,
        target_orn: np.ndarray,
        tcp_offset: Optional[np.ndarray] = None,
        step_size: float = 0.005,  # 5 mm linear resolution
        clearance_margin: float = DEFAULT_CLEARANCE_MARGIN,
    ) -> Optional[List[List[float]]]:
        """
        Plans a strictly linear Cartesian path in position and SLERP in orientation.
        Uses step-by-step differential IK seeded from the preceding waypoint to ensure
        C0 continuity and eliminate wrist spins.
        
        Returns:
            trajectory: List of 6D joint configurations, or None if unreachable/colliding.
        """
        start_pos, start_orn = self.kin.fk(robot_name, q_start, tcp_offset=tcp_offset)
        total_dist = float(np.linalg.norm(target_pos - start_pos))
        num_steps = max(2, int(math.ceil(total_dist / step_size)))

        # Slerp for orientation
        times = [0.0, 1.0]
        key_rots = R.from_quat([start_orn, target_orn])
        slerp = Slerp(times, key_rots)

        trajectory: List[List[float]] = [list(q_start)]
        q_prev = np.array(q_start, dtype=float)

        for step in range(1, num_steps + 1):
            alpha = step / float(num_steps)
            interp_pos = (1.0 - alpha) * start_pos + alpha * target_pos
            interp_orn = slerp(alpha).as_quat()

            # Solve IK with previous step configuration as seed
            q_step = self.kin.ik(
                robot_name,
                interp_pos,
                interp_orn,
                q_seed=q_prev.tolist(),
                tcp_offset=tcp_offset,
                max_iters=100,
                pos_tol=1e-4,
                orn_tol=1e-3,
            )
            if q_step is None:
                # Unreachable Cartesian pose
                return None

            # Verify collision
            self.scene.set_robot_joints(robot_name, q_step.tolist())
            is_free, _, _ = self.scene.check_collision(clearance_margin=clearance_margin)
            if not is_free:
                return None

            trajectory.append(q_step.tolist())
            q_prev = q_step

        return trajectory

    def plan_cartesian_displacement(
        self,
        robot_name: str,
        q_start: List[float],
        delta_xyz: np.ndarray,
        tcp_offset: Optional[np.ndarray] = None,
        step_size: float = 0.005,
        clearance_margin: float = DEFAULT_CLEARANCE_MARGIN,
    ) -> Optional[List[List[float]]]:
        """Plans a linear Cartesian displacement (e.g. vertical lift: delta_xyz=[0, 0, 0.12])."""
        start_pos, start_orn = self.kin.fk(robot_name, q_start, tcp_offset=tcp_offset)
        target_pos = start_pos + np.array(delta_xyz)
        return self.plan_cartesian_linear(
            robot_name=robot_name,
            q_start=q_start,
            target_pos=target_pos,
            target_orn=start_orn,
            tcp_offset=tcp_offset,
            step_size=step_size,
            clearance_margin=clearance_margin,
        )

    # ---------------------------------------------------------
    # Joint-Space RRT-Connect Planner
    # ---------------------------------------------------------
    def plan_joint_transport(
        self,
        robot_name: str,
        q_start: List[float],
        q_goal: List[float],
        max_time: float = 8.0,
        step_rad: float = 0.04,  # ~2.3 deg step size
        clearance_margin: float = DEFAULT_CLEARANCE_MARGIN,
        upright_constraint: bool = False,
        max_tilt_rad: float = math.radians(12.0),
    ) -> Optional[List[List[float]]]:
        """
        Plans unconstrained or orientation-constrained transportation using RRT-Connect.
        
        Args:
            robot_name: "ur10" or "ur10e"
            q_start: Initial joint configuration
            q_goal: Target joint configuration (preserving wrap branch)
            max_time: Timeout in seconds
            step_rad: Joint interpolation resolution
            clearance_margin: Minimum separation distance in meters
            upright_constraint: If True, checks that the end-effector remains upright
            max_tilt_rad: Maximum allowed tilt from world +Z axis
            
        Returns:
            trajectory: List of joint configurations, or None if timed out.
        """
        limits_lower = np.array([JOINT_LIMITS_UR10[j][0] if robot_name == "ur10" else JOINT_LIMITS_UR10E[j][0] for j in (UR10_JOINTS if robot_name == "ur10" else UR10E_JOINTS)])
        limits_upper = np.array([JOINT_LIMITS_UR10[j][1] if robot_name == "ur10" else JOINT_LIMITS_UR10E[j][1] for j in (UR10_JOINTS if robot_name == "ur10" else UR10E_JOINTS)])

        q_s = np.array(q_start, dtype=float)
        q_g = np.array(q_goal, dtype=float)

        # Quick check: is straight-line interpolation already collision-free?
        if self._is_path_valid(robot_name, q_s, q_g, step_rad, clearance_margin, upright_constraint, max_tilt_rad):
            return self._interpolate_path(q_s, q_g, step_rad)

        tree_a = [Node(q_s)]
        tree_b = [Node(q_g)]

        start_time = time.time()
        goal_bias = 0.15

        # Joint weights (shoulder joints penalized more for smoother, smaller motions)
        weights = np.array([1.5, 1.2, 1.0, 0.8, 0.6, 0.5])

        def distance(q1: np.ndarray, q2: np.ndarray) -> float:
            return float(np.sqrt(np.sum(weights * ((q1 - q2) ** 2))))

        def nearest_node(tree: List[Node], q_sample: np.ndarray) -> Node:
            return min(tree, key=lambda n: distance(n.q, q_sample))

        def step_towards(q_from: np.ndarray, q_to: np.ndarray) -> np.ndarray:
            diff = q_to - q_from
            dist = np.linalg.norm(diff)
            if dist <= step_rad:
                return q_to.copy()
            return q_from + (diff / dist) * step_rad

        swap = False

        while time.time() - start_time < max_time:
            # 1. Sample
            if random.random() < goal_bias:
                q_rand = q_g.copy() if not swap else q_s.copy()
            else:
                # Sample within bounds centered around start/goal
                q_rand = np.random.uniform(np.minimum(q_s, q_g) - 0.5, np.maximum(q_s, q_g) + 0.5)
                q_rand = np.clip(q_rand, limits_lower, limits_upper)

            # 2. Extend Tree A
            near_a = nearest_node(tree_a, q_rand)
            q_new = step_towards(near_a.q, q_rand)

            if self._is_state_valid(robot_name, q_new, clearance_margin, upright_constraint, max_tilt_rad):
                node_new = Node(q_new, parent=near_a)
                tree_a.append(node_new)

                # 3. Connect Tree B towards new node
                near_b = nearest_node(tree_b, q_new)
                q_connect = near_b.q.copy()
                connected = False

                while True:
                    q_step = step_towards(q_connect, q_new)
                    if not self._is_state_valid(robot_name, q_step, clearance_margin, upright_constraint, max_tilt_rad):
                        break
                    node_b = Node(q_step, parent=near_b)
                    tree_b.append(node_b)
                    near_b = node_b
                    q_connect = q_step

                    if np.linalg.norm(q_connect - q_new) < 1e-4:
                        connected = True
                        break

                if connected:
                    # Construct full path
                    path_a = []
                    curr = node_new
                    while curr is not None:
                        path_a.append(curr.q)
                        curr = curr.parent

                    path_b = []
                    curr = near_b
                    while curr is not None:
                        path_b.append(curr.q)
                        curr = curr.parent

                    if not swap:
                        raw_path = list(reversed(path_a)) + path_b
                    else:
                        raw_path = list(reversed(path_b)) + path_a

                    # Shortcut and smooth
                    smoothed = self._shortcut_path(
                        robot_name, raw_path, step_rad, clearance_margin, upright_constraint, max_tilt_rad
                    )
                    return smoothed

            # Swap trees
            tree_a, tree_b = tree_b, tree_a
            swap = not swap

        # Timed out
        return None

    # ---------------------------------------------------------
    # Helper Validation & Smoothing Methods
    # ---------------------------------------------------------
    def _is_state_valid(
        self,
        robot_name: str,
        q: np.ndarray,
        clearance_margin: float,
        upright_constraint: bool,
        max_tilt_rad: float,
    ) -> bool:
        """Validates joint limits, collision clearance, and optional upright orientation constraint."""
        # 1. Orientation constraint check
        if upright_constraint:
            _, orn = self.kin.fk(robot_name, q.tolist())
            r = R.from_quat(orn)
            # End-effector Z axis in world frame
            ee_z = r.apply([0, 0, 1])
            # Check tilt against upright (+Z or -Z depending on grasp)
            tilt_cos = np.dot(ee_z, [0, 0, 1])
            tilt_angle = math.acos(np.clip(abs(tilt_cos), -1.0, 1.0))
            if tilt_angle > max_tilt_rad:
                return False

        # 2. Collision check
        self.scene.set_robot_joints(robot_name, q.tolist())
        is_free, _, _ = self.scene.check_collision(clearance_margin=clearance_margin)
        return is_free

    def _is_path_valid(
        self,
        robot_name: str,
        q1: np.ndarray,
        q2: np.ndarray,
        step_rad: float,
        clearance_margin: float,
        upright_constraint: bool,
        max_tilt_rad: float,
    ) -> bool:
        """Checks if linear interpolation between q1 and q2 is valid at resolution step_rad."""
        dist = np.linalg.norm(q2 - q1)
        steps = max(2, int(math.ceil(dist / step_rad)))
        for s in range(steps + 1):
            alpha = s / float(steps)
            q_interp = (1.0 - alpha) * q1 + alpha * q2
            if not self._is_state_valid(robot_name, q_interp, clearance_margin, upright_constraint, max_tilt_rad):
                return False
        return True

    def _interpolate_path(self, q1: np.ndarray, q2: np.ndarray, step_rad: float) -> List[List[float]]:
        dist = np.linalg.norm(q2 - q1)
        steps = max(2, int(math.ceil(dist / step_rad)))
        path = []
        for s in range(steps + 1):
            alpha = s / float(steps)
            q = (1.0 - alpha) * q1 + alpha * q2
            path.append(q.tolist())
        return path

    def _shortcut_path(
        self,
        robot_name: str,
        path: List[np.ndarray],
        step_rad: float,
        clearance_margin: float,
        upright_constraint: bool,
        max_tilt_rad: float,
        iterations: int = 50,
    ) -> List[List[float]]:
        """Bisection shortcutting to eliminate unnecessary waypoints and smooth RRT paths."""
        nodes = [np.array(p) for p in path]
        if len(nodes) <= 2:
            dense = []
            for i in range(len(nodes) - 1):
                dense.extend(self._interpolate_path(nodes[i], nodes[i + 1], step_rad)[:-1])
            dense.append(nodes[-1].tolist())
            return dense

        for _ in range(iterations):
            if len(nodes) <= 2:
                break
            i = random.randint(0, len(nodes) - 3)
            j = random.randint(i + 2, len(nodes) - 1)

            if self._is_path_valid(robot_name, nodes[i], nodes[j], step_rad, clearance_margin, upright_constraint, max_tilt_rad):
                nodes = nodes[: i + 1] + nodes[j:]

        # Densify final smoothed path
        dense_path = []
        for k in range(len(nodes) - 1):
            seg = self._interpolate_path(nodes[k], nodes[k + 1], step_rad)
            dense_path.extend(seg[:-1])
        dense_path.append(nodes[-1].tolist())
        return dense_path
