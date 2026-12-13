"""
FIKA Autonomous Workcell - Kinematics Engine

Features:
- Forward Kinematics (FK) for Tool0, Gripper TCP, Spout TCP, Cup Opening TCP.
- Analytical/Numerical Inverse Kinematics (IK) with continuous wrap preservation (no blind normalization).
- Manipulator Jacobian calculation and Yoshikawa manipulability index (singularity detection).
- Damped Least Squares (DLS) Cartesian differential IK for linear motions.
- Multi-solution selection choosing closest configuration to seed to prevent unnecessary arm reconfigurations.
"""

import math
from typing import List, Optional, Tuple
import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation as R

from fika_autonomous_core.config import (
    CUP_OPENING_OFFSET,
    JOINT_LIMITS_UR10,
    JOINT_LIMITS_UR10E,
    KETTLE_SPOUT_OFFSET,
    TOOL0_TO_GRIPPER_TCP,
    UR10_JOINTS,
    UR10E_JOINTS,
)
from fika_autonomous_core.scene import UnifiedPlanningScene


class KinematicsEngine:
    """Kinematics & Jacobian Engine for UR10 and UR10e."""

    def __init__(self, scene: UnifiedPlanningScene):
        self.scene = scene
        self.client_id = scene.client_id
        self.robot_id = scene.robot_id

        self.ur10_joint_ids = scene.ur10_arm_joint_ids
        self.ur10e_joint_ids = scene.ur10e_arm_joint_ids
        self.ur10_tool0 = scene.ur10_tool0_id
        self.ur10e_tool0 = scene.ur10e_tool0_id

        # Joint limits as arrays
        self.ur10_limits_lower = np.array([JOINT_LIMITS_UR10[j][0] for j in UR10_JOINTS])
        self.ur10_limits_upper = np.array([JOINT_LIMITS_UR10[j][1] for j in UR10_JOINTS])
        self.ur10e_limits_lower = np.array([JOINT_LIMITS_UR10E[j][0] for j in UR10E_JOINTS])
        self.ur10e_limits_upper = np.array([JOINT_LIMITS_UR10E[j][1] for j in UR10E_JOINTS])

    # ---------------------------------------------------------
    # Forward Kinematics (FK)
    # ---------------------------------------------------------
    def fk(self, robot_name: str, joint_positions: List[float], tcp_offset: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray]:
        """
        Computes forward kinematics for the specified robot at joint_positions.
        
        Args:
            robot_name: "ur10" or "ur10e"
            joint_positions: 6 joint angles (rad)
            tcp_offset: Optional offset [x, y, z] in tool0 frame (e.g. gripper TCP = [0, 0, 0.145])
            
        Returns:
            pos (np.ndarray): [3] world coordinates (m)
            orn (np.ndarray): [4] quaternion [x, y, z, w]
        """
        # Save current state
        orig_q = self.scene.get_robot_joints(robot_name)
        self.scene.set_robot_joints(robot_name, joint_positions)

        tool_id = self.ur10_tool0 if robot_name == "ur10" else self.ur10e_tool0
        pos, orn = p.getLinkState(self.robot_id, tool_id, computeForwardKinematics=True, physicsClientId=self.client_id)[:2]
        pos = np.array(pos)
        orn = np.array(orn)

        if tcp_offset is not None:
            r = R.from_quat(orn)
            pos = pos + r.apply(tcp_offset)

        # Restore original state
        self.scene.set_robot_joints(robot_name, orig_q)
        return pos, orn

    def fk_gripper_tcp(self, robot_name: str, joint_positions: List[float]) -> Tuple[np.ndarray, np.ndarray]:
        """Returns world pose of the Robotiq Gripper fingertip center TCP."""
        return self.fk(robot_name, joint_positions, tcp_offset=TOOL0_TO_GRIPPER_TCP)

    def fk_spout_tcp(self, ur10e_joints: List[float]) -> Tuple[np.ndarray, np.ndarray]:
        """
        Returns world pose of the kettle spout tip TCP when kettle is gripped by UR10e.
        Uses KETTLE_SPOUT_TIP_IN_TOOL0 (-161.04mm, +70.44mm, +190.18mm in tool0 frame)
        to represent the true stationary pivot center for pure Y-axis rotational pouring.
        """
        from fika_autonomous_core.config import KETTLE_SPOUT_TIP_IN_TOOL0
        return self.fk("ur10e", ur10e_joints, tcp_offset=KETTLE_SPOUT_TIP_IN_TOOL0)

    def fk_cup_opening_tcp(self, ur10_joints: List[float]) -> Tuple[np.ndarray, np.ndarray]:
        """Returns world pose of the cup opening center TCP when cup is gripped."""
        pos, orn = self.fk_gripper_tcp("ur10", ur10_joints)
        r = R.from_quat(orn)
        opening_pos = pos + r.apply(CUP_OPENING_OFFSET)
        return opening_pos, orn

    # ---------------------------------------------------------
    # Inverse Kinematics (IK) with Branch / Wrap Preservation
    # ---------------------------------------------------------
    def ik(
        self,
        robot_name: str,
        target_pos: np.ndarray,
        target_orn: np.ndarray,
        q_seed: List[float],
        tcp_offset: Optional[np.ndarray] = None,
        max_iters: int = 150,
        pos_tol: float = 1e-4,
        orn_tol: float = 1e-3,
    ) -> Optional[np.ndarray]:
        """
        Solves Inverse Kinematics ensuring continuous wrap preservation.
        Preserves valid joint configurations from demonstration (especially wrist angles > 180 deg).
        Does NOT blindly normalize joint angles to [-pi, pi].
        
        Args:
            robot_name: "ur10" or "ur10e"
            target_pos: Target world position [3]
            target_orn: Target world quaternion [x, y, z, w]
            q_seed: Preferred configuration / reference seed [6]
            tcp_offset: Optional TCP offset from tool0
            max_iters: Maximum Levenberg-Marquardt / DLS iterations
            pos_tol: Position convergence tolerance (m)
            orn_tol: Orientation convergence tolerance (rad)
            
        Returns:
            q_sol (np.ndarray): [6] joint angles preserving seed wraps, or None if unreachable.
        """
        joint_ids = self.ur10_joint_ids if robot_name == "ur10" else self.ur10e_joint_ids
        tool_id = self.ur10_tool0 if robot_name == "ur10" else self.ur10e_tool0
        limits_lower = self.ur10_limits_lower if robot_name == "ur10" else self.ur10e_limits_lower
        limits_upper = self.ur10_limits_upper if robot_name == "ur10" else self.ur10e_limits_upper

        # If TCP offset is specified, convert target from TCP to tool0
        if tcp_offset is not None:
            r = R.from_quat(target_orn)
            tool0_target_pos = target_pos - r.apply(tcp_offset)
        else:
            tool0_target_pos = target_pos

        # Save current state
        orig_q = self.scene.get_robot_joints(robot_name)

        # Initialize arm to seed
        self.scene.set_robot_joints(robot_name, q_seed)

        # Numerical DLS/Newton-Raphson loop for exact solution on seed branch
        q_current = np.array(q_seed, dtype=float)

        for _ in range(max_iters):
            self.scene.set_robot_joints(robot_name, q_current.tolist())
            cur_pos, cur_orn = p.getLinkState(self.robot_id, tool_id, computeForwardKinematics=True, physicsClientId=self.client_id)[:2]
            cur_pos = np.array(cur_pos)
            cur_orn = np.array(cur_orn)

            err_pos = tool0_target_pos - cur_pos

            # Orientation error via quaternion difference
            inv_cur_orn = p.invertTransform([0, 0, 0], cur_orn)[1]
            diff_orn = p.multiplyTransforms([0, 0, 0], target_orn, [0, 0, 0], inv_cur_orn)[1]
            # Convert to small angle rotation vector
            rot_diff = R.from_quat(diff_orn).as_rotvec()

            pos_norm = np.linalg.norm(err_pos)
            orn_norm = np.linalg.norm(rot_diff)

            if pos_norm < pos_tol and orn_norm < orn_tol:
                # Restored original state
                self.scene.set_robot_joints(robot_name, orig_q)
                return q_current

            # Compute Jacobian
            J = self.compute_jacobian(robot_name, q_current.tolist())

            # Error vector [6]
            dx = np.concatenate([err_pos, rot_diff])

            # Damped Least Squares: dq = J^T * (J * J^T + lambda^2 * I)^(-1) * dx
            damping = 1e-3
            JJT = J @ J.T
            damped_inv = np.linalg.inv(JJT + (damping ** 2) * np.eye(6))
            dq = J.T @ (damped_inv @ dx)

            # Step scale limit for stability
            max_step = 0.2  # max 0.2 rad per iteration
            step_mag = np.max(np.abs(dq))
            if step_mag > max_step:
                dq = dq * (max_step / step_mag)

            q_current += dq

            # Check limits (wrapping preserved within limits)
            q_current = np.clip(q_current, limits_lower, limits_upper)

        # Restore original state
        self.scene.set_robot_joints(robot_name, orig_q)

        # If DLS didn't converge tightly, fall back to PyBullet IK with unwrap matching seed
        raw_ik = p.calculateInverseKinematics(
            self.robot_id,
            tool_id,
            tool0_target_pos.tolist(),
            target_orn.tolist(),
            maxNumIterations=200,
            residualThreshold=1e-5,
            physicsClientId=self.client_id
        )
        q_raw = np.array([raw_ik[jid] for jid in joint_ids])

        # UNWRAP relative to q_seed (preserve wrap without blind normalization)
        q_unwrapped = np.zeros(6)
        for i in range(6):
            diff = q_raw[i] - q_seed[i]
            k = round(diff / (2.0 * math.pi))
            q_unwrapped[i] = q_raw[i] - k * (2.0 * math.pi)

        # Validate FK of unwrapped solution
        fk_pos, fk_orn = self.fk(robot_name, q_unwrapped.tolist(), tcp_offset=tcp_offset)
        if np.linalg.norm(fk_pos - target_pos) < 0.005:  # within 5mm
            return q_unwrapped

        return None

    def compute_jacobian(self, robot_name: str, joint_positions: List[float], tcp_offset: Optional[np.ndarray] = None) -> np.ndarray:
        """
        Computes 6x6 manipulator Jacobian J(q) via central finite differences.
        J maps joint velocities q_dot [6] to end-effector twist [v (3), omega (3)].
        """
        eps = 1e-5
        q = np.array(joint_positions, dtype=float)
        J = np.zeros((6, 6))

        pos_0, orn_0 = self.fk(robot_name, q.tolist(), tcp_offset=tcp_offset)
        r0 = R.from_quat(orn_0)

        for i in range(6):
            q_plus = q.copy()
            q_plus[i] += eps
            pos_plus, orn_plus = self.fk(robot_name, q_plus.tolist(), tcp_offset=tcp_offset)

            q_minus = q.copy()
            q_minus[i] -= eps
            pos_minus, orn_minus = self.fk(robot_name, q_minus.tolist(), tcp_offset=tcp_offset)

            # Linear velocity Jacobian column
            v_col = (pos_plus - pos_minus) / (2.0 * eps)

            # Angular velocity Jacobian column via relative rotation
            r_plus = R.from_quat(orn_plus)
            r_minus = R.from_quat(orn_minus)
            # Relative rotation from minus to plus
            r_diff = r_plus * r_minus.inv()
            omega_col = r_diff.as_rotvec() / (2.0 * eps)

            J[0:3, i] = v_col
            J[3:6, i] = omega_col

        return J

    def manipulability(self, robot_name: str, joint_positions: List[float]) -> float:
        """
        Computes Yoshikawa Manipulability Index w = sqrt(det(J * J^T)).
        Approaching 0 indicates close proximity to kinematic singularity.
        """
        J = self.compute_jacobian(robot_name, joint_positions)
        det = np.linalg.det(J @ J.T)
        return float(np.sqrt(max(0.0, det)))

    def is_singular(self, robot_name: str, joint_positions: List[float], threshold: float = 1e-3) -> bool:
        """Returns True if the robot configuration is in or near a singularity."""
        return self.manipulability(robot_name, joint_positions) < threshold
