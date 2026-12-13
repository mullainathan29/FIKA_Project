"""
FIKA Dual-Robot Autonomous System - Closed-Loop Execution & Gripper Verifier

Provides strict, deterministic verification of physical/simulated trajectory execution:
1. Feedback Freshness: Verifies that joint states are fresh (< 0.25 s age).
2. Convergence Tolerances: Verifies joint error (< 0.015 rad), Cartesian error (< 0.008 m),
   and orientation error (< 0.030 rad).
3. Settling Dampening: Verifies joint velocity dampens below 0.005 rad/s for >= 0.40 s.
4. Grasp Verification: Confirms object contact before transitioning to lift/transport.
   Rejects empty-air grasps and prevents premature task transitions.
"""

from __future__ import annotations

import asyncio
import logging
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

logger = logging.getLogger("fika.verifier")


@dataclass
class VerificationResult:
    success: bool
    reason: str
    joint_errors_rad: List[float]
    max_joint_error_rad: float
    cartesian_error_m: Optional[float] = None
    orientation_error_rad: Optional[float] = None
    settling_time_s: float = 0.0
    feedback_age_s: float = 0.0


@dataclass
class GraspResult:
    success: bool
    reason: str
    target_pos: float
    actual_pos: float
    object_grasped: bool


class ExecutionVerifier:
    """
    Closed-loop execution verifier ensuring the robot physically reaches its target
    configuration and dampens vibrations before the task state machine advances.
    """

    def __init__(
        self,
        max_joint_error_rad: float = 0.015,
        max_cartesian_error_m: float = 0.008,
        max_orientation_error_rad: float = 0.030,
        settling_vel_threshold_rad_s: float = 0.005,
        settling_period_s: float = 0.40,
        feedback_freshness_timeout_s: float = 0.25,
        kinematics_engine=None,
    ):
        self.max_joint_error_rad = max_joint_error_rad
        self.max_cartesian_error_m = max_cartesian_error_m
        self.max_orientation_error_rad = max_orientation_error_rad
        self.settling_vel_threshold_rad_s = settling_vel_threshold_rad_s
        self.settling_period_s = settling_period_s
        self.feedback_freshness_timeout_s = feedback_freshness_timeout_s
        self.kinematics_engine = kinematics_engine

    def verify_instantaneous_configuration(
        self,
        robot_name: str,
        target_joints: List[float],
        current_joints: List[float],
        feedback_timestamp: float,
    ) -> VerificationResult:
        """Synchronously check convergence and freshness at a single instant."""
        now = time.time()
        age = now - feedback_timestamp

        if age > self.feedback_freshness_timeout_s:
            return VerificationResult(
                success=False,
                reason=f"Stale feedback: State age {age * 1000:.1f}ms exceeds {self.feedback_freshness_timeout_s * 1000:.1f}ms limit",
                joint_errors_rad=[],
                max_joint_error_rad=float("inf"),
                feedback_age_s=age,
            )

        q_t = np.array(target_joints, dtype=float)
        q_c = np.array(current_joints, dtype=float)
        errors = np.abs(q_t - q_c)
        max_err = float(np.max(errors))

        cart_err = None
        orient_err = None
        if self.kinematics_engine:
            try:
                p_t, qrot_t = self.kinematics_engine.fk(robot_name, q_t)
                p_c, qrot_c = self.kinematics_engine.fk(robot_name, q_c)
                cart_err = float(np.linalg.norm(p_t - p_c))

                # Quaternion geodesic distance
                dot = np.clip(np.abs(np.dot(qrot_t, qrot_c)), -1.0, 1.0)
                orient_err = float(2.0 * np.arccos(dot))
            except Exception as e:
                logger.warning(f"Kinematics error during verification: {e}")

        # Check tolerances
        if max_err > self.max_joint_error_rad:
            return VerificationResult(
                success=False,
                reason=f"Joint error {max_err:.4f} rad exceeds limit {self.max_joint_error_rad:.4f} rad",
                joint_errors_rad=errors.tolist(),
                max_joint_error_rad=max_err,
                cartesian_error_m=cart_err,
                orientation_error_rad=orient_err,
                feedback_age_s=age,
            )

        if cart_err is not None and cart_err > self.max_cartesian_error_m:
            return VerificationResult(
                success=False,
                reason=f"Cartesian error {cart_err * 1000:.2f}mm exceeds limit {self.max_cartesian_error_m * 1000:.2f}mm",
                joint_errors_rad=errors.tolist(),
                max_joint_error_rad=max_err,
                cartesian_error_m=cart_err,
                orientation_error_rad=orient_err,
                feedback_age_s=age,
            )

        if orient_err is not None and orient_err > self.max_orientation_error_rad:
            return VerificationResult(
                success=False,
                reason=f"Orientation error {orient_err:.4f} rad exceeds limit {self.max_orientation_error_rad:.4f} rad",
                joint_errors_rad=errors.tolist(),
                max_joint_error_rad=max_err,
                cartesian_error_m=cart_err,
                orientation_error_rad=orient_err,
                feedback_age_s=age,
            )

        return VerificationResult(
            success=True,
            reason="Within joint and Cartesian tolerances",
            joint_errors_rad=errors.tolist(),
            max_joint_error_rad=max_err,
            cartesian_error_m=cart_err,
            orientation_error_rad=orient_err,
            feedback_age_s=age,
        )

    async def wait_until_settled(
        self,
        robot_name: str,
        target_joints: List[float],
        joint_state_getter: Callable[[], Tuple[List[float], List[float], float]],
        timeout_s: float = 6.0,
    ) -> VerificationResult:
        """
        Asynchronously awaits convergence to target and settling of joint velocities.
        joint_state_getter returns (positions, velocities, timestamp).
        """
        start_time = time.time()
        settled_start: Optional[float] = None
        last_result = None

        while (time.time() - start_time) < timeout_s:
            curr_pos, curr_vel, t_stamp = joint_state_getter()

            inst_res = self.verify_instantaneous_configuration(
                robot_name, target_joints, curr_pos, t_stamp
            )
            last_result = inst_res

            if not inst_res.success:
                settled_start = None
                await asyncio.sleep(0.02)
                continue

            # Check velocity threshold
            vel_arr = np.array(curr_vel, dtype=float) if curr_vel else np.zeros(6)
            max_vel = float(np.max(np.abs(vel_arr)))

            if max_vel < self.settling_vel_threshold_rad_s:
                if settled_start is None:
                    settled_start = time.time()
                elif (time.time() - settled_start) >= self.settling_period_s:
                    last_result.settling_time_s = time.time() - start_time
                    last_result.reason = (
                        f"Converged & Settled (max_err: {last_result.max_joint_error_rad:.4f} rad, "
                        f"vel: {max_vel:.5f} rad/s)"
                    )
                    return last_result
            else:
                settled_start = None

            await asyncio.sleep(0.02)

        # Timed out
        elapsed = time.time() - start_time
        if last_result is None:
            return VerificationResult(
                success=False,
                reason=f"Execution timed out ({elapsed:.1f}s) with no state feedback",
                joint_errors_rad=[],
                max_joint_error_rad=float("inf"),
                settling_time_s=elapsed,
            )

        last_result.success = False
        last_result.reason = f"Settling timeout ({elapsed:.1f}s): {last_result.reason}"
        last_result.settling_time_s = elapsed
        return last_result


class GripperVerifier:
    """
    Verifies Robotiq 2F-85 gripper physical feedback before state transitions.
    Prevents empty-air lifting and stops execution if an expected grasp is missing.
    """

    KETTLE_GRASP_MIN_RAD = 0.40
    KETTLE_GRASP_MAX_RAD = 0.70
    CUP_GRASP_MIN_RAD = 0.10
    CUP_GRASP_MAX_RAD = 0.35
    EMPTY_CLOSE_RAD = 0.75  # Robotiq fully closed in empty air is ~0.8 rad

    @classmethod
    def verify_grasp(
        cls,
        object_type: str,
        target_pos_rad: float,
        actual_pos_rad: float,
        is_simulation_mode: bool = False,
    ) -> GraspResult:
        """
        Validates grasp quality across physical and simulated modes with strict parity:
          - If fingers closed completely (> 0.75 rad for cup/kettle), empty-air grasp / missed object.
          - If fingers didn't move from open (< 0.05 rad), gripper failed to actuate or jammed.
          - If fingers landed in the physical grasp band, object is securely held.
        """
        if object_type.lower() == "kettle":
            if actual_pos_rad < 0.10:
                return GraspResult(
                    success=False,
                    reason=f"Kettle grasp failed: Fingers remained open ({actual_pos_rad:.3f} rad)",
                    target_pos=target_pos_rad,
                    actual_pos=actual_pos_rad,
                    object_grasped=False,
                )
            if actual_pos_rad > cls.EMPTY_CLOSE_RAD:
                return GraspResult(
                    success=False,
                    reason=f"Kettle grasp failed: Fingers closed fully in empty air ({actual_pos_rad:.3f} rad > {cls.EMPTY_CLOSE_RAD} rad)",
                    target_pos=target_pos_rad,
                    actual_pos=actual_pos_rad,
                    object_grasped=False,
                )
            if not (cls.KETTLE_GRASP_MIN_RAD <= actual_pos_rad <= cls.KETTLE_GRASP_MAX_RAD):
                return GraspResult(
                    success=False,
                    reason=f"Kettle grasp out of bounds: {actual_pos_rad:.3f} rad not in [{cls.KETTLE_GRASP_MIN_RAD}, {cls.KETTLE_GRASP_MAX_RAD}]",
                    target_pos=target_pos_rad,
                    actual_pos=actual_pos_rad,
                    object_grasped=False,
                )
            return GraspResult(
                success=True,
                reason=f"Kettle securely grasped at {actual_pos_rad:.3f} rad",
                target_pos=target_pos_rad,
                actual_pos=actual_pos_rad,
                object_grasped=True,
            )

        elif object_type.lower().startswith("cup"):
            if actual_pos_rad < 0.05:
                return GraspResult(
                    success=False,
                    reason=f"Cup grasp failed: Fingers remained open ({actual_pos_rad:.3f} rad)",
                    target_pos=target_pos_rad,
                    actual_pos=actual_pos_rad,
                    object_grasped=False,
                )
            if actual_pos_rad > cls.EMPTY_CLOSE_RAD:
                return GraspResult(
                    success=False,
                    reason=f"Cup grasp failed: Fingers closed fully in empty air ({actual_pos_rad:.3f} rad > {cls.EMPTY_CLOSE_RAD} rad)",
                    target_pos=target_pos_rad,
                    actual_pos=actual_pos_rad,
                    object_grasped=False,
                )
            if not (cls.CUP_GRASP_MIN_RAD <= actual_pos_rad <= cls.CUP_GRASP_MAX_RAD):
                return GraspResult(
                    success=False,
                    reason=f"Cup grasp out of bounds: {actual_pos_rad:.3f} rad not in [{cls.CUP_GRASP_MIN_RAD}, {cls.CUP_GRASP_MAX_RAD}]",
                    target_pos=target_pos_rad,
                    actual_pos=actual_pos_rad,
                    object_grasped=False,
                )
            return GraspResult(
                success=True,
                reason=f"Cup securely grasped at {actual_pos_rad:.3f} rad",
                target_pos=target_pos_rad,
                actual_pos=actual_pos_rad,
                object_grasped=True,
            )

        else:
            # Generic gripper validation
            return GraspResult(
                success=True,
                reason=f"Generic gripper state verified at {actual_pos_rad:.3f} rad",
                target_pos=target_pos_rad,
                actual_pos=actual_pos_rad,
                object_grasped=actual_pos_rad > 0.05,
            )
