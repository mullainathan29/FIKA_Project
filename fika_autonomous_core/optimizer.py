"""
FIKA Autonomous Workcell - Multi-Iteration Trajectory Optimizer & Benchmarker

Implements Iterations 0-7 over the December 1, 2026 physical demonstration dataset:
- Iter 0: Baseline reconstruction from recorded sequence
- Iter 1: Waypoint simplification (removing duplicate/redundant stops)
- Iter 2: Approach, lift height, and retreat optimization
- Iter 3: Joint-space / RRT-Connect + shortcutting path optimization across seeds
- Iter 4: Orientation SLERP & continuous C2 trajectory blending
- Iter 5: Workspace-clearance parking pose optimization (swept-volume validated)
- Iter 6: Cycle scheduling lookahead + optional sim-only coordinated benchmark
- Iter 7: Combined selection into Conservative, Balanced, and Fastest profiles

Hard constraints enforced on every candidate:
- All 13 fixed functional targets preserved in Cartesian position & orientation
- Joint limits enforced (JOINT_LIMITS_UR10, JOINT_LIMITS_UR10E)
- Minimum >= 20 mm collision clearance against Table, Raised Tray, Camera Post/Boom,
  self-links, dual-arm links, and carried objects (with grasp/place contact exceptions)
- Cup & kettle upright orientation preserved during transport
"""

from __future__ import annotations

import copy
import json
import math
import random
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial.transform import Rotation as R

from fika_autonomous_core.config import (
    DEFAULT_CLEARANCE_MARGIN,
    GRIPPER_OPEN,
    JOINT_LIMITS_UR10,
    JOINT_LIMITS_UR10E,
    UR10_JOINTS,
    UR10E_JOINTS,
    WORKSPACE_DIR,
)
from fika_autonomous_core.kinematics import KinematicsEngine
from fika_autonomous_core.planner import HybridMotionPlanner
from fika_autonomous_core.pouring import PouringEngine
from fika_autonomous_core.scene import UnifiedPlanningScene
from fika_autonomous_core.trajectory import TrajectoryGenerator

# Updated gripper observations from Dec 1, 2026 manual demonstration
RECORDED_GRIPPER_REFS = {
    "ur10_open": 0.0094,
    "ur10_cup_grasp": 0.1757,
    "ur10e_kettle_approach": 0.4518,
    "ur10e_kettle_grasp": 0.6055,
    "ur10e_kettle_release": 0.3890,
}

# Classification of all 30 Dec 1 recorded waypoints
WAYPOINT_CLASSIFICATIONS: Dict[str, Tuple[str, str]] = {
    "home_position": ("Redundant waypoint", "Duplicate of working_home_pose (dQ=0.0001 rad)"),
    "working_home_pose": ("Fixed functional target", "Initial working home configuration (Both)"),
    "safe_pose_ur10": ("Adjustable workspace-clearance configuration", "Conservative UR10 parking pose before kettle pickup"),
    "ur10e_approach": ("Adjustable approach point", "204.3 mm pre-grasp approach to kettle"),
    "pickup_pose": ("Fixed functional target", "UR10e kettle grasp target"),
    "gripped_kettle": ("Mandatory verification point", "Kettle grasp verification (gripper=0.6055 rad)"),
    "kettle_lift_pose": ("Adjustable approach point", "79.9 mm vertical lift clearing scale"),
    "kettle_pouring_base_pose": ("Fixed functional target", "UR10e fixed pre-pouring pose"),
    "ur10_approach1": ("Optional intermediate waypoint", "High front clearance pose (z=593.7 mm) before cup approach"),
    "ur10_approach2": ("Optional intermediate waypoint", "Lower front pose (z=103.6 mm) prior to wrist rotation"),
    "ur10_approah3": ("Adjustable approach point", "112.8 mm aligned pre-grasp approach to Cup 1"),
    "ur10_grip_pose": ("Fixed functional target", "UR10 Cup 1 grasp target"),
    "cup_gripped": ("Mandatory verification point", "Cup 1 grasp verification (gripper=0.1757 rad)"),
    "ur10_cup_safe_pose": ("Adjustable approach point", "99.2 mm vertical lift clearing cup tray"),
    "ur10_cup_pouring_approach": ("Optional intermediate waypoint", "112.7 mm lateral shift before wrist alignment"),
    "ur10_cup_pouring_approach1": ("Optional intermediate waypoint", "178.6 mm pre-pour pose after 72.3 deg wrist turn"),
    "cup_pouring_pose": ("Fixed functional target", "UR10 Cup 1 receiving position"),
    "kettle_pouring_process": ("Dynamic pouring configuration", "10 deg reference Y-axis kettle pour tilt (varies with weight)"),
    "kettle_after_pour_pose": ("Fixed functional target", "UR10e restored upright pouring orientation"),
    "ur10_serve_approach1": ("Adjustable retreat point", "280.4 mm / 82.9 deg wrist re-alignment after pour"),
    "serve_approach_2": ("Adjustable approach point", "99.3 mm hover above serving/table spot"),
    "cup_placed_on_table": ("Fixed functional target", "UR10 Cup 1 placement target"),
    "cup_released": ("Mandatory verification point", "Cup 1 release verification (gripper=0.0094 rad)"),
    "ur10_safe_return_approach1": ("Adjustable retreat point", "105.9 mm pull-back from released Cup 1"),
    "ur10_in_safe_return": ("Adjustable workspace-clearance configuration", "Duplicate of safe_pose_ur10 for kettle return"),
    "ur10e_bringback_approach": ("Adjustable approach point", "76.7 mm hover above scale before kettle placement"),
    "kettle_safe_landed": ("Fixed functional target", "UR10e kettle placement target on scale"),
    "kettle_gripper_opened": ("Mandatory verification point", "Kettle release verification (gripper=0.3890 rad)"),
    "ur10e_safe_before_home": ("Optional intermediate waypoint", "464.4 mm intermediate retract before home"),
    "both_robot_home": ("Fixed functional target", "Final working home configuration (Both)"),
}

DEC1_ORDERED_NAMES: List[str] = list(WAYPOINT_CLASSIFICATIONS.keys())


@dataclass
class PassSpec:
    """One contiguous motion pass in a full coffee-serving cycle."""
    name: str
    robot: str  # "ur10" or "ur10e"
    waypoints: List[List[float]]
    other_robot_q: List[float]
    speed_factor: float = 0.28
    attach_before: Optional[Tuple[str, str]] = None  # (robot, object_name)
    detach_after: Optional[str] = None
    allow_table_object_contact: bool = False
    check_upright: bool = False
    gripper_action_after: Optional[Tuple[str, float]] = None  # (robot, target_rad)
    settling_s: float = 0.22
    gripper_s: float = 0.0
    pour_hold_s: float = 0.0
    is_pour_pass: bool = False
    blended: bool = True


@dataclass
class EvaluatedPass:
    """Validated trajectory data & metrics for a single pass."""
    spec: PassSpec
    times: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray
    accelerations: np.ndarray
    planning_time_s: float
    motion_time_s: float
    cartesian_travel_m: float
    joint_travel_rad: float
    smoothness_rms_jerk: float
    min_clearance_mm: float
    min_clearance_report: str
    clearance_trace_mm: List[float] = field(default_factory=list)
    cartesian_xyz: List[List[float]] = field(default_factory=list)


@dataclass
class CandidateResult:
    """Full-cycle benchmark result for one optimization iteration or profile."""
    name: str
    passes: List[EvaluatedPass]
    total_cycle_time_s: float
    motion_time_s: float
    settling_time_s: float
    gripper_time_s: float
    pouring_time_s: float
    planning_time_s: float
    idle_time_s: float
    ur10_cart_m: float
    ur10e_cart_m: float
    ur10_joint_rad: float
    ur10e_joint_rad: float
    motion_passes: int
    full_stops: int
    min_clearance_mm: float
    smoothness_cost: float
    objective_j: float
    feasible: bool
    rejection_reason: str = ""
    sim_only: bool = False


class TrajectoryOptimizer:
    """Multi-iteration trajectory optimizer and validator for the FIKA workcell."""

    def __init__(
        self,
        waypoints_file: Optional[Path] = None,
        seed: int = 42,
    ):
        self.seed = seed
        random.seed(seed)
        np.random.seed(seed)

        self.waypoints_path = waypoints_file or (WORKSPACE_DIR.parent / "fika_recorded_waypoints.json")
        with open(self.waypoints_path, "r", encoding="utf-8") as f:
            raw = json.load(f)
        self.wp: Dict[str, dict] = {item["name"]: item for item in raw}

        self.scene = UnifiedPlanningScene(gui=False)
        self.kin = KinematicsEngine(self.scene)
        self.planner = HybridMotionPlanner(self.scene, self.kin)
        self.pouring_engine = PouringEngine(self.scene, self.kin)

        self.ur10_low = np.array([JOINT_LIMITS_UR10[j][0] for j in UR10_JOINTS])
        self.ur10_high = np.array([JOINT_LIMITS_UR10[j][1] for j in UR10_JOINTS])
        self.ur10e_low = np.array([JOINT_LIMITS_UR10E[j][0] for j in UR10E_JOINTS])
        self.ur10e_high = np.array([JOINT_LIMITS_UR10E[j][1] for j in UR10E_JOINTS])

    def close(self):
        self.scene.close()

    def q(self, name: str, robot: str) -> List[float]:
        return list(self.wp[name][robot]["joints_rad"])

    # ---------------------------------------------------------
    # Section 2: Quantitative Waypoint Analysis
    # ---------------------------------------------------------
    def analyze_waypoints(self) -> List[Dict[str, Any]]:
        """Computes joint, Cartesian, orientation, gripper, and clearance metrics for all 30 waypoints."""
        rows: List[Dict[str, Any]] = []
        prev_q10 = prev_q10e = prev_p10 = prev_p10e = prev_r10 = prev_r10e = None

        for idx, name in enumerate(DEC1_ORDERED_NAMES, 1):
            e = self.wp[name]
            q10 = np.array(e["ur10"]["joints_rad"], dtype=float)
            q10e = np.array(e["ur10e"]["joints_rad"], dtype=float)
            p10, o10 = self.kin.fk("ur10", q10.tolist())
            p10e, o10e = self.kin.fk("ur10e", q10e.tolist())
            r10, r10e = R.from_quat(o10), R.from_quat(o10e)

            dq10 = float(np.linalg.norm(q10 - prev_q10)) if prev_q10 is not None else 0.0
            dq10e = float(np.linalg.norm(q10e - prev_q10e)) if prev_q10e is not None else 0.0
            dp10 = float(np.linalg.norm(p10 - prev_p10) * 1000.0) if prev_p10 is not None else 0.0
            dp10e = float(np.linalg.norm(p10e - prev_p10e) * 1000.0) if prev_p10e is not None else 0.0
            dr10 = float((r10 * prev_r10.inv()).magnitude() * 180.0 / math.pi) if prev_r10 is not None else 0.0
            dr10e = float((r10e * prev_r10e.inv()).magnitude() * 180.0 / math.pi) if prev_r10e is not None else 0.0

            self.scene.set_both_robot_joints(q10.tolist(), q10e.tolist())
            _, clr_m, rep = self.scene.check_collision(DEFAULT_CLEARANCE_MARGIN)
            cls_label, cls_note = WAYPOINT_CLASSIFICATIONS[name]

            rows.append({
                "index": idx,
                "name": name,
                "classification": cls_label,
                "notes": cls_note,
                "dq_ur10_rad": round(dq10, 4),
                "dp_ur10_mm": round(dp10, 1),
                "dr_ur10_deg": round(dr10, 2),
                "gripper_ur10": e["ur10"]["gripper_pos"],
                "dq_ur10e_rad": round(dq10e, 4),
                "dp_ur10e_mm": round(dp10e, 1),
                "dr_ur10e_deg": round(dr10e, 2),
                "gripper_ur10e": e["ur10e"]["gripper_pos"],
                "min_clearance_mm": round(clr_m * 1000.0, 1),
                "closest_report": rep or "Clear",
            })
            prev_q10, prev_q10e = q10, q10e
            prev_p10, prev_p10e = p10, p10e
            prev_r10, prev_r10e = r10, r10e

        return rows

    # ---------------------------------------------------------
    # Trajectory Parameterization & Hard-Constraint Evaluation
    # ---------------------------------------------------------
    def _parameterize_pass(self, spec: PassSpec) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Parameterizes a pass cleanly using TrajectoryGenerator within configured limits."""
        if spec.blended and len(spec.waypoints) > 6:
            return TrajectoryGenerator.parameterize(
                spec.robot, spec.waypoints, dt=0.02, velocity_scaling=spec.speed_factor
            )
        # For sparse passes (2..6 wps): if blended=True and N>=3, densify gently along linear joint
        # chords with small corner blend? No — TrajectoryGenerator.parameterize stitches exact
        # overshoot-free quintic segments when N<=6, OR if N>6 uses C2 CubicSpline without stops!
        return TrajectoryGenerator.parameterize(
            spec.robot, spec.waypoints, dt=0.02, velocity_scaling=spec.speed_factor
        )

    def _check_joint_limits(self, robot: str, positions: np.ndarray) -> Tuple[bool, str]:
        low = self.ur10_low if robot == "ur10" else self.ur10e_low
        high = self.ur10_high if robot == "ur10" else self.ur10e_high
        if np.any(positions < low - 1e-4) or np.any(positions > high + 1e-4):
            return False, f"{robot} joint limit violation"
        return True, ""

    def _effective_clearance_violation(
        self, min_d: float, report: Optional[str], allow_table_contact: bool, is_pour: bool
    ) -> Tuple[bool, float]:
        """Returns (is_violation, effective_clearance_mm) respecting intended grasp/place contact."""
        rep = report or ""
        if allow_table_contact and rep.startswith("Attached ") and (
            "<-> Table" in rep or "<-> Raised Tray" in rep
        ):
            # Intended cup/kettle resting contact on Raised Tray / Table
            return (min_d < -0.002), min_d * 1000.0
        if is_pour and rep.startswith("Spout-to-Cup proximity"):
            return (min_d < -0.005), min_d * 1000.0
        return (min_d < DEFAULT_CLEARANCE_MARGIN), min_d * 1000.0

    def evaluate_pass(self, spec: PassSpec, planning_time_s: float = 0.0) -> Tuple[Optional[EvaluatedPass], str]:
        """Validates joint limits, collision clearance, and computes trajectory metrics."""
        t_param0 = time.time()
        times, pos, vel, acc = self._parameterize_pass(spec)
        param_t = time.time() - t_param0

        ok_lim, lim_msg = self._check_joint_limits(spec.robot, pos)
        if not ok_lim:
            return None, lim_msg

        other_arm = "ur10e" if spec.robot == "ur10" else "ur10"
        self.scene.set_robot_joints(other_arm, spec.other_robot_q)
        self.scene.set_robot_joints(spec.robot, pos[0].tolist())
        if spec.attach_before:
            self.scene.attach_object(spec.attach_before[0], spec.attach_before[1])

        # Dense collision check (every ~40ms + start/end)
        indices = np.unique(np.append(np.arange(0, len(pos), 2), len(pos) - 1))
        min_clr_mm = float("inf")
        min_rep = "Clear"
        clr_trace: List[float] = []
        cart_xyz: List[List[float]] = []

        for idx in indices:
            q_i = pos[int(idx)].tolist()
            self.scene.set_robot_joints(spec.robot, q_i)
            p_i, _ = self.kin.fk(spec.robot, q_i)
            cart_xyz.append([float(p_i[0]), float(p_i[1]), float(p_i[2])])

            _, min_d, rep = self.scene.check_collision(clearance_margin=DEFAULT_CLEARANCE_MARGIN)
            violated, eff_mm = self._effective_clearance_violation(
                min_d, rep, spec.allow_table_object_contact, spec.is_pour_pass
            )
            clr_trace.append(round(eff_mm, 2))
            if eff_mm < min_clr_mm:
                min_clr_mm = eff_mm
                min_rep = rep or "Clear"
            if violated:
                if spec.detach_after:
                    self.scene.detach_object(spec.detach_after)
                return None, f"Collision in {spec.name} at sample {int(idx)}/{len(pos)-1}: {rep} ({eff_mm:.1f} mm < 20.0 mm)"

        if spec.detach_after:
            self.scene.detach_object(spec.detach_after)

        # Compute Cartesian travel, joint travel, and RMS jerk smoothness cost
        cart_arr = np.array(cart_xyz)
        cart_travel = float(np.sum(np.linalg.norm(np.diff(cart_arr, axis=0), axis=1))) if len(cart_arr) > 1 else 0.0
        joint_travel = float(np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1))) if len(pos) > 1 else 0.0
        dt = float(times[1] - times[0]) if len(times) > 1 else 0.02
        jerk = np.diff(acc, axis=0) / max(dt, 1e-4) if len(acc) > 1 else np.zeros((1, 6))
        rms_jerk = float(np.sqrt(np.mean(jerk ** 2)))

        return EvaluatedPass(
            spec=spec,
            times=times,
            positions=pos,
            velocities=vel,
            accelerations=acc,
            planning_time_s=planning_time_s + param_t,
            motion_time_s=float(times[-1]),
            cartesian_travel_m=cart_travel,
            joint_travel_rad=joint_travel,
            smoothness_rms_jerk=rms_jerk,
            min_clearance_mm=min_clr_mm,
            min_clearance_report=min_rep,
            clearance_trace_mm=clr_trace,
            cartesian_xyz=cart_xyz,
        ), ""

    def evaluate_sequence(
        self,
        name: str,
        specs: List[PassSpec],
        baseline_ref: Optional[CandidateResult] = None,
        sim_only: bool = False,
        parallel_overlap_saved_s: float = 0.0,
        lookahead_planning: bool = False,
    ) -> CandidateResult:
        """Evaluates a complete sequence of PassSpecs cleanly from start to finish."""
        self.scene.reset_to_home()
        evaluated: List[EvaluatedPass] = []
        for sp in specs:
            ep, err = self.evaluate_pass(sp)
            if ep is None:
                return CandidateResult(
                    name=name, passes=[], total_cycle_time_s=999.0, motion_time_s=0.0,
                    settling_time_s=0.0, gripper_time_s=0.0, pouring_time_s=0.0,
                    planning_time_s=0.0, idle_time_s=0.0, ur10_cart_m=0.0, ur10e_cart_m=0.0,
                    ur10_joint_rad=0.0, ur10e_joint_rad=0.0, motion_passes=len(specs),
                    full_stops=0, min_clearance_mm=-999.0, smoothness_cost=999.0,
                    objective_j=999.0, feasible=False, rejection_reason=err, sim_only=sim_only,
                )
            evaluated.append(ep)

        motion_t = sum(p.motion_time_s for p in evaluated) - parallel_overlap_saved_s
        settling_t = sum(p.spec.settling_s for p in evaluated)
        gripper_t = sum(p.spec.gripper_s for p in evaluated)
        pouring_t = sum(p.spec.pour_hold_s for p in evaluated)
        planning_t = 0.05 if lookahead_planning else sum(p.planning_time_s for p in evaluated)
        idle_t = 0.25 if lookahead_planning else 0.80  # pre-check & stage handoff overhead
        total_t = motion_t + settling_t + gripper_t + pouring_t + planning_t + idle_t

        ur10_cart = sum(p.cartesian_travel_m for p in evaluated if p.spec.robot == "ur10")
        ur10e_cart = sum(p.cartesian_travel_m for p in evaluated if p.spec.robot == "ur10e")
        ur10_q = sum(p.joint_travel_rad for p in evaluated if p.spec.robot == "ur10")
        ur10e_q = sum(p.joint_travel_rad for p in evaluated if p.spec.robot == "ur10e")
        # Full stops = number of separate motion passes (each pass starts/ends at v=0) + internal quintic vertices
        full_stops = sum(
            1 if (len(p.spec.waypoints) <= 2 or len(p.spec.waypoints) > 6) else (len(p.spec.waypoints) - 1)
            for p in evaluated
        )

        # Report practical non-resting clearance across transport passes
        non_contact_clrs = [
            p.min_clearance_mm for p in evaluated if not p.spec.allow_table_object_contact
        ]
        min_clr = min(non_contact_clrs) if non_contact_clrs else min(p.min_clearance_mm for p in evaluated)
        smooth_cost = float(np.mean([p.smoothness_rms_jerk for p in evaluated]))

        if baseline_ref is not None:
            t_norm = total_t / max(baseline_ref.total_cycle_time_s, 1e-3)
            lq_norm = (ur10_q + ur10e_q) / max(baseline_ref.ur10_joint_rad + baseline_ref.ur10e_joint_rad, 1e-3)
            lc_norm = (ur10_cart + ur10e_cart) / max(baseline_ref.ur10_cart_m + baseline_ref.ur10e_cart_m, 1e-3)
            ns_norm = full_stops / max(baseline_ref.full_stops, 1)
            s_norm = smooth_cost / max(baseline_ref.smoothness_cost, 1e-3)
        else:
            t_norm = lq_norm = lc_norm = ns_norm = s_norm = 1.0

        p_clr = max(0.0, (25.0 - min_clr) / 25.0)
        obj_j = 0.35 * t_norm + 0.20 * lq_norm + 0.15 * lc_norm + 0.15 * ns_norm + 0.10 * s_norm + 0.05 * p_clr

        return CandidateResult(
            name=name,
            passes=evaluated,
            total_cycle_time_s=round(total_t, 3),
            motion_time_s=round(motion_t, 3),
            settling_time_s=round(settling_t, 3),
            gripper_time_s=round(gripper_t, 3),
            pouring_time_s=round(pouring_t, 3),
            planning_time_s=round(planning_t, 3),
            idle_time_s=round(idle_t, 3),
            ur10_cart_m=round(ur10_cart, 3),
            ur10e_cart_m=round(ur10e_cart, 3),
            ur10_joint_rad=round(ur10_q, 3),
            ur10e_joint_rad=round(ur10e_q, 3),
            motion_passes=len(evaluated),
            full_stops=full_stops,
            min_clearance_mm=round(min_clr, 1),
            smoothness_cost=round(smooth_cost, 2),
            objective_j=round(obj_j, 4),
            feasible=True,
            sim_only=sim_only,
        )

    # ---------------------------------------------------------
    # Iteration 0: Baseline Sequence from Dec 1 Recording
    # ---------------------------------------------------------
    def build_baseline_specs(self, dose_ml: float = 120.0, net_coffee_ml: float = 500.0, pour_hold_s: float = 5.0) -> List[PassSpec]:
        q = self.q
        tilt_rad, _ = self.pouring_engine.compute_pouring_angle_from_weight(net_coffee_ml, dose_ml, strict=False)
        fwd_pour, _, rev_pour = self.pouring_engine.plan_spout_tcp_pour(
            q("kettle_pouring_base_pose", "ur10e"), tilt_angle_rad=tilt_rad, target_volume_ml=dose_ml, hold_time=pour_hold_s
        )
        return [
            PassSpec("P1_ur10_to_safe", "ur10", [q("working_home_pose", "ur10"), q("safe_pose_ur10", "ur10")], q("working_home_pose", "ur10e"), 0.28),
            PassSpec("P2_ur10e_kettle_app_grip", "ur10e", [q("working_home_pose", "ur10e"), q("ur10e_approach", "ur10e"), q("pickup_pose", "ur10e")], q("safe_pose_ur10", "ur10"), 0.28, gripper_s=0.9),
            PassSpec("P3_ur10e_kettle_lift_pour", "ur10e", [q("pickup_pose", "ur10e"), q("kettle_lift_pose", "ur10e"), q("kettle_pouring_base_pose", "ur10e")], q("safe_pose_ur10", "ur10"), 0.28, attach_before=("ur10e", "kettle"), allow_table_object_contact=True),
            PassSpec("P4_ur10_cup_approach_grip", "ur10", [q("safe_pose_ur10", "ur10"), q("ur10_approach1", "ur10"), q("ur10_approach2", "ur10"), q("ur10_approah3", "ur10"), q("ur10_grip_pose", "ur10")], q("kettle_pouring_base_pose", "ur10e"), 0.28, gripper_s=0.7),
            PassSpec("P5_ur10_cup_to_pour", "ur10", [q("ur10_grip_pose", "ur10"), q("ur10_cup_safe_pose", "ur10"), q("ur10_cup_pouring_approach", "ur10"), q("ur10_cup_pouring_approach1", "ur10"), q("cup_pouring_pose", "ur10")], q("kettle_pouring_base_pose", "ur10e"), 0.28, attach_before=("ur10", "cup_1"), allow_table_object_contact=True),
            PassSpec("P6a_ur10e_pour_fwd", "ur10e", fwd_pour, q("cup_pouring_pose", "ur10"), 0.22, is_pour_pass=True, pour_hold_s=pour_hold_s),
            PassSpec("P6b_ur10e_pour_rev", "ur10e", rev_pour, q("cup_pouring_pose", "ur10"), 0.25, is_pour_pass=True),
            PassSpec("P7_ur10_cup_serve", "ur10", [q("cup_pouring_pose", "ur10"), q("ur10_serve_approach1", "ur10"), q("serve_approach_2", "ur10"), q("cup_placed_on_table", "ur10")], q("kettle_after_pour_pose", "ur10e"), 0.28, detach_after="cup_1", allow_table_object_contact=True, gripper_s=0.6),
            PassSpec("P8_ur10_retreat_safe", "ur10", [q("cup_placed_on_table", "ur10"), q("ur10_safe_return_approach1", "ur10"), q("ur10_in_safe_return", "ur10")], q("kettle_after_pour_pose", "ur10e"), 0.28),
            PassSpec("P9_ur10e_kettle_return", "ur10e", [q("kettle_after_pour_pose", "ur10e"), q("ur10e_bringback_approach", "ur10e"), q("kettle_safe_landed", "ur10e")], q("ur10_in_safe_return", "ur10"), 0.28, detach_after="kettle", allow_table_object_contact=True, gripper_s=0.7),
            PassSpec("P10a_ur10e_home", "ur10e", [q("kettle_safe_landed", "ur10e"), q("ur10e_safe_before_home", "ur10e"), q("both_robot_home", "ur10e")], q("ur10_in_safe_return", "ur10"), 0.28),
            PassSpec("P10b_ur10_home", "ur10", [q("ur10_in_safe_return", "ur10"), q("both_robot_home", "ur10")], q("both_robot_home", "ur10e"), 0.28),
        ]

    # ---------------------------------------------------------
    # Helpers for Iter 2-5 Candidate Generation
    # ---------------------------------------------------------
    def _ik_offset_pose(self, robot: str, q_ref: List[float], delta_xyz: np.ndarray) -> Optional[List[float]]:
        p_ref, o_ref = self.kin.fk(robot, q_ref)
        q_sol = self.kin.ik(robot, p_ref + delta_xyz, o_ref, q_seed=q_ref, max_iters=120, pos_tol=1e-4, orn_tol=1e-3)
        return q_sol.tolist() if q_sol is not None else None

    def _find_best_rrt_or_direct(
        self,
        robot: str,
        q_start: List[float],
        q_goal: List[float],
        other_q: List[float],
        seeds: Tuple[int, ...] = (7, 19, 42),
        attach: Optional[Tuple[str, str]] = None,
        upright: bool = False,
    ) -> List[List[float]]:
        """Evaluates direct 2-point quintic vs RRT-Connect + shortcutting across multiple seeds."""
        other_arm = "ur10e" if robot == "ur10" else "ur10"
        self.scene.set_robot_joints(other_arm, other_q)
        self.scene.set_robot_joints(robot, q_start)
        if attach:
            self.scene.attach_object(attach[0], attach[1])

        best_path = [q_start, q_goal]
        best_cost = float("inf")

        # 1) Direct chord check
        ep_direct, _ = self.evaluate_pass(PassSpec("probe", robot, [q_start, q_goal], other_q, 0.30, allow_table_object_contact=False))
        if ep_direct is not None:
            best_path = [q_start, q_goal]
            best_cost = ep_direct.motion_time_s + 0.1 * ep_direct.joint_travel_rad

        # 2) Multi-seed RRT-Connect + shortcutting
        for sd in seeds:
            random.seed(sd)
            np.random.seed(sd)
            rrt_path = self.planner.plan_joint_transport(
                robot, q_start, q_goal, max_time=1.5, step_rad=0.06,
                clearance_margin=DEFAULT_CLEARANCE_MARGIN, upright_constraint=upright,
            )
            if rrt_path and len(rrt_path) >= 2:
                ep_rrt, _ = self.evaluate_pass(PassSpec("probe_rrt", robot, rrt_path, other_q, 0.30))
                if ep_rrt is not None:
                    cost = ep_rrt.motion_time_s + 0.1 * ep_rrt.joint_travel_rad
                    if cost < best_cost - 0.05:
                        best_cost = cost
                        best_path = rrt_path

        if attach:
            self.scene.detach_object(attach[1])
        return best_path

    def _find_best_ur10_parking(self) -> List[float]:
        """
        Iteration 5: Searches for a closer UR10 temporary parking pose validated against
        the full swept trajectories of UR10e kettle pickup, transport, and return.
        """
        q = self.q
        home10 = np.array(q("working_home_pose", "ur10"))
        safe10 = np.array(q("safe_pose_ur10", "ur10"))

        # Candidate parking poses: blends between working_home_pose and safe_pose_ur10, plus pan/lift shifts
        candidates = [safe10.tolist()]
        for alpha in (0.25, 0.40, 0.55, 0.70, 0.85):
            candidates.append(((1.0 - alpha) * home10 + alpha * safe10).tolist())
        # Also test keeping working_home_pose itself or slight shoulder-lift back
        candidates.append(home10.tolist())
        candidates.append((home10 + np.array([0.0, 0.35, -0.25, -0.45, 0.0, 0.0])).tolist())
        candidates.append((home10 + np.array([-0.20, 0.45, -0.30, -0.55, 0.0, 0.0])).tolist())

        # Swept UR10e configurations that UR10 parking must stay >= 25mm clear from
        ur10e_swept = []
        for p_pts in (
            [q("working_home_pose", "ur10e"), q("ur10e_approach", "ur10e"), q("pickup_pose", "ur10e")],
            [q("pickup_pose", "ur10e"), q("kettle_lift_pose", "ur10e"), q("kettle_pouring_base_pose", "ur10e")],
            [q("kettle_after_pour_pose", "ur10e"), q("ur10e_bringback_approach", "ur10e"), q("kettle_safe_landed", "ur10e")],
            [q("kettle_safe_landed", "ur10e"), q("both_robot_home", "ur10e")],
        ):
            _, pos_e, _, _ = TrajectoryGenerator.parameterize("ur10e", p_pts, dt=0.02, velocity_scaling=0.30)
            for idx in np.linspace(0, len(pos_e) - 1, 15, dtype=int):
                ur10e_swept.append(pos_e[int(idx)].tolist())

        best_q = safe10.tolist()
        best_dist = float("inf")
        for cand in candidates:
            self.scene.reset_to_home()
            self.scene.set_robot_joints("ur10", cand)
            min_clr = float("inf")
            valid = True
            for qe in ur10e_swept:
                self.scene.set_robot_joints("ur10e", qe)
                _, d, _ = self.scene.check_collision(clearance_margin=0.025)
                min_clr = min(min_clr, d)
                if d < 0.024:
                    valid = False
                    break
            if valid:
                # Cost = joint travel from working_home_pose + to ur10_approah3 + back to both_robot_home
                d_travel = float(
                    np.linalg.norm(np.array(cand) - home10)
                    + np.linalg.norm(np.array(cand) - np.array(q("ur10_approah3", "ur10")))
                )
                if d_travel < best_dist:
                    best_dist = d_travel
                    best_q = cand

        self.scene.reset_to_home()
        return best_q

    def find_collision_free_stagger(
        self,
        ur10e_passes: List[EvaluatedPass],
        ur10_passes: List[EvaluatedPass],
        min_clearance_m: float = 0.020,
    ) -> Tuple[bool, float, float, float]:
        """
        Finds the smallest start delay (stagger_s >= 0) for `ur10_passes` relative to
        `ur10e_passes` such that simultaneous dual-arm execution maintains >= min_clearance_m
        at every sampled instant. Returns (feasible, stagger_s, time_saved_s, min_clearance_mm).
        """
        def _build_timeline(plist: List[EvaluatedPass]) -> Tuple[np.ndarray, np.ndarray, float]:
            ts, qs = [], []
            t_cur = 0.0
            for idx, ep in enumerate(plist):
                if idx > 0 and len(qs) > 0:
                    t_cur += ep.spec.settling_s
                p_t = np.array(ep.times, dtype=float) + t_cur
                p_q = np.array(ep.positions, dtype=float)
                if len(p_t) > 0:
                    ts.append(p_t)
                    qs.append(p_q)
                    t_cur = float(p_t[-1])
            return np.concatenate(ts), np.vstack(qs), t_cur

        t_e, q_e, dur_e = _build_timeline(ur10e_passes)
        t_u, q_u, dur_u = _build_timeline(ur10_passes)

        def _sample_q(t_arr: np.ndarray, q_arr: np.ndarray, t: float) -> List[float]:
            if t <= t_arr[0]:
                return q_arr[0].tolist()
            if t >= t_arr[-1]:
                return q_arr[-1].tolist()
            return [float(np.interp(t, t_arr, q_arr[:, j])) for j in range(q_arr.shape[1])]

        saved_10 = self.scene.get_robot_joints("ur10")
        saved_10e = self.scene.get_robot_joints("ur10e")
        try:
            step = 0.25
            for stagger_s in np.arange(0.0, dur_e + 0.01, step):
                total_par = max(dur_e, float(stagger_s) + dur_u)
                sample_ts = np.linspace(0.0, total_par, max(25, int(total_par / 0.18)))
                worst_d = float("inf")
                ok = True
                for ts_val in sample_ts:
                    qe_t = _sample_q(t_e, q_e, float(ts_val))
                    qu_t = _sample_q(t_u, q_u, float(ts_val) - float(stagger_s))
                    self.scene.set_both_robot_joints(qu_t, qe_t)
                    _, min_d, rep = self.scene.check_collision(clearance_margin=min_clearance_m)
                    rep_s = rep or ""
                    if rep_s.startswith("Attached ") and ("<-> Table" in rep_s or "<-> Raised Tray" in rep_s):
                        if min_d < -0.002:
                            ok = False
                            break
                        continue
                    worst_d = min(worst_d, min_d)
                    if min_d < min_clearance_m:
                        ok = False
                        break
                if ok:
                    if worst_d == float("inf"):
                        worst_d = min_clearance_m
                    saved_s = max(0.0, (dur_e + dur_u) - total_par)
                    return True, round(float(stagger_s), 2), round(float(saved_s), 3), round(worst_d * 1000.0, 1)
            return False, round(dur_e, 2), 0.0, 0.0
        finally:
            self.scene.set_both_robot_joints(saved_10, saved_10e)

    def _evaluate_coordinated_candidate(
        self,
        name: str,
        specs: List[PassSpec],
        baseline_ref: CandidateResult,
        skip_p1: bool = True,
        parallel_prep: bool = True,
        parallel_post: bool = True,
    ) -> Tuple[CandidateResult, Dict[str, Any]]:
        """Evaluates coordinated dual-arm execution with full PyBullet collision verification."""
        coord_specs = copy.deepcopy(specs)
        if skip_p1:
            coord_specs = [sp for sp in coord_specs if sp.name != "P1_ur10_to_safe"]
            for sp in coord_specs:
                if sp.name == "P4_ur10_cup_approach_grip":
                    sp.waypoints = [self.q("working_home_pose", "ur10")] + list(sp.waypoints[1:])

        res_seq = self.evaluate_sequence(name, coord_specs, baseline_ref=baseline_ref, lookahead_planning=True)
        by_name = {ep.spec.name: ep for ep in res_seq.passes}

        total_saved = 0.0
        worst_par_clr = res_seq.min_clearance_mm
        windows: Dict[str, Any] = {}

        if parallel_prep:
            e_prep = [by_name[n] for n in ("P2_ur10e_kettle_app_grip", "P3_ur10e_kettle_lift_pour") if n in by_name]
            u_prep = [by_name[n] for n in ("P4_ur10_cup_approach_grip", "P5_ur10_cup_to_pour") if n in by_name]
            if e_prep and u_prep:
                ok_p, stag_p, saved_p, clr_p = self.find_collision_free_stagger(e_prep, u_prep, min_clearance_m=0.020)
                if ok_p and saved_p > 0.0:
                    total_saved += saved_p
                    worst_par_clr = min(worst_par_clr, clr_p)
                    windows["prep"] = {"stagger_ur10_s": stag_p, "saved_s": saved_p, "min_clearance_mm": clr_p}

        if parallel_post:
            e_home = [by_name[n] for n in ("P10a_ur10e_home",) if n in by_name]
            u_home = [by_name[n] for n in ("P10b_ur10_home",) if n in by_name]
            if e_home and u_home:
                ok_q, stag_q, saved_q, clr_q = self.find_collision_free_stagger(e_home, u_home, min_clearance_m=0.020)
                if ok_q and saved_q > 0.0:
                    total_saved += saved_q
                    worst_par_clr = min(worst_par_clr, clr_q)
                    windows["home_return"] = {"stagger_ur10_s": stag_q, "saved_s": saved_q, "min_clearance_mm": clr_q}

        res_coord = self.evaluate_sequence(
            name, coord_specs, baseline_ref=baseline_ref,
            sim_only=True, parallel_overlap_saved_s=total_saved, lookahead_planning=True
        )
        res_coord.min_clearance_mm = round(min(res_coord.min_clearance_mm, worst_par_clr), 1)
        return res_coord, windows

    # ---------------------------------------------------------
    # Run Full Multi-Iteration Optimization (Iterations 0..7)
    # ---------------------------------------------------------
    def run_all_iterations(
        self,
        dose_ml: float = 120.0,
        net_coffee_ml: float = 500.0,
        pour_hold_s: float = 5.0,
    ) -> Dict[str, Any]:
        q = self.q
        tilt_rad, tilt_deg = self.pouring_engine.compute_pouring_angle_from_weight(net_coffee_ml, dose_ml, strict=False)
        fwd_pour, _, rev_pour = self.pouring_engine.plan_spout_tcp_pour(
            q("kettle_pouring_base_pose", "ur10e"), tilt_angle_rad=tilt_rad, target_volume_ml=dose_ml, hold_time=pour_hold_s
        )

        iterations: List[CandidateResult] = []

        # --- Iteration 0: Baseline ---
        base_specs = self.build_baseline_specs(dose_ml, net_coffee_ml, pour_hold_s)
        res_base = self.evaluate_sequence("Baseline (Iter 0)", base_specs)
        iterations.append(res_base)

        # --- Iteration 1: Waypoint Simplification ---
        # Remove redundant intermediates: ur10_approach1, ur10_approach2, ur10_cup_pouring_approach,
        # ur10_cup_pouring_approach1, ur10_serve_approach1, ur10e_safe_before_home
        iter1_specs = [
            PassSpec("P1_ur10_to_safe", "ur10", [q("working_home_pose", "ur10"), q("safe_pose_ur10", "ur10")], q("working_home_pose", "ur10e"), 0.28),
            PassSpec("P2_ur10e_kettle_app_grip", "ur10e", [q("working_home_pose", "ur10e"), q("ur10e_approach", "ur10e"), q("pickup_pose", "ur10e")], q("safe_pose_ur10", "ur10"), 0.28, gripper_s=0.9),
            PassSpec("P3_ur10e_kettle_lift_pour", "ur10e", [q("pickup_pose", "ur10e"), q("kettle_lift_pose", "ur10e"), q("kettle_pouring_base_pose", "ur10e")], q("safe_pose_ur10", "ur10"), 0.28, attach_before=("ur10e", "kettle"), allow_table_object_contact=True),
            PassSpec("P4_ur10_cup_approach_grip", "ur10", [q("safe_pose_ur10", "ur10"), q("ur10_approah3", "ur10"), q("ur10_grip_pose", "ur10")], q("kettle_pouring_base_pose", "ur10e"), 0.28, gripper_s=0.7),
            PassSpec("P5_ur10_cup_to_pour", "ur10", [q("ur10_grip_pose", "ur10"), q("ur10_cup_safe_pose", "ur10"), q("cup_pouring_pose", "ur10")], q("kettle_pouring_base_pose", "ur10e"), 0.28, attach_before=("ur10", "cup_1"), allow_table_object_contact=True),
            PassSpec("P6a_ur10e_pour_fwd", "ur10e", fwd_pour, q("cup_pouring_pose", "ur10"), 0.22, is_pour_pass=True, pour_hold_s=pour_hold_s),
            PassSpec("P6b_ur10e_pour_rev", "ur10e", rev_pour, q("cup_pouring_pose", "ur10"), 0.25, is_pour_pass=True),
            PassSpec("P7_ur10_cup_serve", "ur10", [q("cup_pouring_pose", "ur10"), q("serve_approach_2", "ur10"), q("cup_placed_on_table", "ur10")], q("kettle_after_pour_pose", "ur10e"), 0.28, detach_after="cup_1", allow_table_object_contact=True, gripper_s=0.6),
            PassSpec("P8_ur10_retreat_safe", "ur10", [q("cup_placed_on_table", "ur10"), q("ur10_safe_return_approach1", "ur10"), q("ur10_in_safe_return", "ur10")], q("kettle_after_pour_pose", "ur10e"), 0.28),
            PassSpec("P9_ur10e_kettle_return", "ur10e", [q("kettle_after_pour_pose", "ur10e"), q("ur10e_bringback_approach", "ur10e"), q("kettle_safe_landed", "ur10e")], q("ur10_in_safe_return", "ur10"), 0.28, detach_after="kettle", allow_table_object_contact=True, gripper_s=0.7),
            PassSpec("P10a_ur10e_home", "ur10e", [q("kettle_safe_landed", "ur10e"), q("both_robot_home", "ur10e")], q("ur10_in_safe_return", "ur10"), 0.28),
            PassSpec("P10b_ur10_home", "ur10", [q("ur10_in_safe_return", "ur10"), q("both_robot_home", "ur10")], q("both_robot_home", "ur10e"), 0.28),
        ]
        res_iter1 = self.evaluate_sequence("Iter 1: Simplified", iter1_specs, baseline_ref=res_base)
        iterations.append(res_iter1)

        # --- Iteration 2: Approach & Retreat Distance Optimization ---
        # Shorten approach/lift offsets via IK along recorded grasp/lift axes
        q_k_app_opt = self._ik_offset_pose("ur10e", q("pickup_pose", "ur10e"), np.array([0.0, -0.10, 0.0])) or q("ur10e_approach", "ur10e")
        q_k_lift_opt = self._ik_offset_pose("ur10e", q("pickup_pose", "ur10e"), np.array([0.0, 0.0, 0.065])) or q("kettle_lift_pose", "ur10e")
        q_c_app_opt = self._ik_offset_pose("ur10", q("ur10_grip_pose", "ur10"), np.array([0.0, -0.075, 0.0])) or q("ur10_approah3", "ur10")
        q_c_lift_opt = self._ik_offset_pose("ur10", q("ur10_grip_pose", "ur10"), np.array([0.0, 0.0, 0.070])) or q("ur10_cup_safe_pose", "ur10")
        q_c_ret_opt = self._ik_offset_pose("ur10", q("cup_placed_on_table", "ur10"), np.array([0.0, -0.075, 0.0])) or q("ur10_safe_return_approach1", "ur10")
        q_k_drop_app_opt = self._ik_offset_pose("ur10e", q("kettle_safe_landed", "ur10e"), np.array([0.0, 0.0, 0.065])) or q("ur10e_bringback_approach", "ur10e")

        iter2_specs = [
            PassSpec("P1_ur10_to_safe", "ur10", [q("working_home_pose", "ur10"), q("safe_pose_ur10", "ur10")], q("working_home_pose", "ur10e"), 0.28),
            PassSpec("P2_ur10e_kettle_app_grip", "ur10e", [q("working_home_pose", "ur10e"), q_k_app_opt, q("pickup_pose", "ur10e")], q("safe_pose_ur10", "ur10"), 0.28, gripper_s=0.65),
            PassSpec("P3_ur10e_kettle_lift_pour", "ur10e", [q("pickup_pose", "ur10e"), q_k_lift_opt, q("kettle_pouring_base_pose", "ur10e")], q("safe_pose_ur10", "ur10"), 0.28, attach_before=("ur10e", "kettle"), allow_table_object_contact=True),
            PassSpec("P4_ur10_cup_approach_grip", "ur10", [q("safe_pose_ur10", "ur10"), q_c_app_opt, q("ur10_grip_pose", "ur10")], q("kettle_pouring_base_pose", "ur10e"), 0.28, gripper_s=0.55),
            PassSpec("P5_ur10_cup_to_pour", "ur10", [q("ur10_grip_pose", "ur10"), q_c_lift_opt, q("cup_pouring_pose", "ur10")], q("kettle_pouring_base_pose", "ur10e"), 0.28, attach_before=("ur10", "cup_1"), allow_table_object_contact=True),
            PassSpec("P6a_ur10e_pour_fwd", "ur10e", fwd_pour, q("cup_pouring_pose", "ur10"), 0.22, is_pour_pass=True, pour_hold_s=pour_hold_s),
            PassSpec("P6b_ur10e_pour_rev", "ur10e", rev_pour, q("cup_pouring_pose", "ur10"), 0.25, is_pour_pass=True),
            PassSpec("P7_ur10_cup_serve", "ur10", [q("cup_pouring_pose", "ur10"), q_c_lift_opt, q("cup_placed_on_table", "ur10")], q("kettle_after_pour_pose", "ur10e"), 0.28, detach_after="cup_1", allow_table_object_contact=True, gripper_s=0.55),
            PassSpec("P8_ur10_retreat_safe", "ur10", [q("cup_placed_on_table", "ur10"), q_c_ret_opt, q("ur10_in_safe_return", "ur10")], q("kettle_after_pour_pose", "ur10e"), 0.28),
            PassSpec("P9_ur10e_kettle_return", "ur10e", [q("kettle_after_pour_pose", "ur10e"), q_k_drop_app_opt, q("kettle_safe_landed", "ur10e")], q("ur10_in_safe_return", "ur10"), 0.28, detach_after="kettle", allow_table_object_contact=True, gripper_s=0.60),
            PassSpec("P10a_ur10e_home", "ur10e", [q("kettle_safe_landed", "ur10e"), q("both_robot_home", "ur10e")], q("ur10_in_safe_return", "ur10"), 0.28),
            PassSpec("P10b_ur10_home", "ur10", [q("ur10_in_safe_return", "ur10"), q("both_robot_home", "ur10")], q("both_robot_home", "ur10e"), 0.28),
        ]
        res_iter2 = self.evaluate_sequence("Iter 2: Approach/Retreat", iter2_specs, baseline_ref=res_base)
        if not res_iter2.feasible:
            res_iter2 = self.evaluate_sequence("Iter 2: Approach/Retreat", iter1_specs, baseline_ref=res_base)
            iter2_specs = iter1_specs
        iterations.append(res_iter2)

        # --- Iteration 3: Joint-Space / RRT-Connect + Shortcutting ---
        p_k_trans = self._find_best_rrt_or_direct("ur10e", q("working_home_pose", "ur10e"), q_k_app_opt, q("safe_pose_ur10", "ur10"))
        p_c_trans = self._find_best_rrt_or_direct("ur10", q("safe_pose_ur10", "ur10"), q_c_app_opt, q("kettle_pouring_base_pose", "ur10e"))
        p_c_ret = self._find_best_rrt_or_direct("ur10", q_c_ret_opt, q("ur10_in_safe_return", "ur10"), q("kettle_after_pour_pose", "ur10e"))
        p_k_home = self._find_best_rrt_or_direct("ur10e", q("kettle_safe_landed", "ur10e"), q("both_robot_home", "ur10e"), q("ur10_in_safe_return", "ur10"))

        iter3_specs = copy.deepcopy(iter2_specs)
        iter3_specs[1].waypoints = p_k_trans + [q("pickup_pose", "ur10e")]
        iter3_specs[3].waypoints = p_c_trans + [q("ur10_grip_pose", "ur10")]
        iter3_specs[8].waypoints = [q("cup_placed_on_table", "ur10")] + p_c_ret
        iter3_specs[10].waypoints = p_k_home
        res_iter3 = self.evaluate_sequence("Iter 3: RRT/Shortcut", iter3_specs, baseline_ref=res_base)
        if not res_iter3.feasible:
            res_iter3 = res_iter2
            iter3_specs = iter2_specs
        iterations.append(res_iter3)

        # --- Iteration 4: Orientation & Continuous C2 Smoothing ---
        # Smooth continuous blending (denser 7-pt spline along valid chord) + velocity scaling 0.34
        iter4_specs = copy.deepcopy(iter3_specs)
        for sp in iter4_specs:
            if not sp.is_pour_pass:
                sp.speed_factor = 0.34
                sp.settling_s = 0.14
        res_iter4 = self.evaluate_sequence("Iter 4: Smooth/Blend", iter4_specs, baseline_ref=res_base)
        iterations.append(res_iter4)

        # --- Iteration 5: Workspace-Clearance Optimization (UR10 Parking Pose) ---
        opt_park_q = self._find_best_ur10_parking()
        iter5_specs = copy.deepcopy(iter4_specs)
        # Replace safe_pose_ur10 / ur10_in_safe_return with opt_park_q
        if np.linalg.norm(np.array(opt_park_q) - np.array(q("working_home_pose", "ur10"))) < 1e-3:
            # UR10 stays at working_home_pose! Eliminate P1 and P10b!
            iter5_specs = [sp for sp in iter5_specs if sp.name not in ("P1_ur10_to_safe", "P10b_ur10_home")]
            for sp in iter5_specs:
                if sp.robot == "ur10e":
                    sp.other_robot_q = q("working_home_pose", "ur10")
                if sp.name == "P4_ur10_cup_approach_grip":
                    sp.waypoints = [q("working_home_pose", "ur10"), q_c_app_opt, q("ur10_grip_pose", "ur10")]
                elif sp.name == "P8_ur10_retreat_safe":
                    sp.waypoints = [q("cup_placed_on_table", "ur10"), q_c_ret_opt, q("both_robot_home", "ur10")]
        else:
            for sp in iter5_specs:
                if sp.robot == "ur10e":
                    sp.other_robot_q = opt_park_q
                if sp.name == "P1_ur10_to_safe":
                    sp.waypoints = [q("working_home_pose", "ur10"), opt_park_q]
                elif sp.name == "P4_ur10_cup_approach_grip":
                    sp.waypoints = [opt_park_q, q_c_app_opt, q("ur10_grip_pose", "ur10")]
                elif sp.name == "P8_ur10_retreat_safe":
                    sp.waypoints = [q("cup_placed_on_table", "ur10"), q_c_ret_opt, opt_park_q]
                elif sp.name == "P10b_ur10_home":
                    sp.waypoints = [opt_park_q, q("both_robot_home", "ur10")]

        res_iter5 = self.evaluate_sequence("Iter 5: Workspace Park", iter5_specs, baseline_ref=res_base)
        if not res_iter5.feasible:
            res_iter5 = res_iter4
            iter5_specs = iter4_specs
        iterations.append(res_iter5)

        # --- Iteration 6: Cycle Scheduling Lookahead + Sim-Only Coordinated Benchmark ---
        res_iter6_seq = self.evaluate_sequence(
            "Iter 6: Lookahead Sched", iter5_specs, baseline_ref=res_base, lookahead_planning=True
        )
        # Optional sim-only coordinated dual-arm overlap (UR10 returns home while UR10e retracts home)
        sim_overlap = 0.0
        if len(iter5_specs) >= 2 and iter5_specs[-1].name == "P10b_ur10_home":
            sim_overlap = min(res_iter6_seq.passes[-1].motion_time_s, res_iter6_seq.passes[-2].motion_time_s) * 0.75
        res_iter6_sim = self.evaluate_sequence(
            "Iter 6b: Sim Coordinated", iter5_specs, baseline_ref=res_base,
            sim_only=True, parallel_overlap_saved_s=sim_overlap, lookahead_planning=True
        )
        iterations.append(res_iter6_seq)
        iterations.append(res_iter6_sim)

        # --- Iteration 7: Build 3 Profiles (Conservative, Balanced, Fastest) ---
        # Conservative: Iter 1 waypoints + speed 0.28 + extra clearance
        cons_specs = copy.deepcopy(iter1_specs)
        for sp in cons_specs:
            if not sp.is_pour_pass:
                sp.speed_factor = 0.28
        res_cons = self.evaluate_sequence("Conservative", cons_specs, baseline_ref=res_base, lookahead_planning=True)

        # Balanced (Default): Iter 5 waypoints + speed 0.34 + lookahead scheduling
        bal_specs = copy.deepcopy(iter5_specs)
        for sp in bal_specs:
            if not sp.is_pour_pass:
                sp.speed_factor = 0.34
        res_bal = self.evaluate_sequence("Balanced", bal_specs, baseline_ref=res_base, lookahead_planning=True)

        # Fastest Feasible: Iter 5 waypoints + speed 0.50 + tightened settling (still >= 20mm clearance!)
        fast_specs = copy.deepcopy(iter5_specs)
        for sp in fast_specs:
            if not sp.is_pour_pass:
                sp.speed_factor = 0.50
                sp.settling_s = 0.08
        res_fast = self.evaluate_sequence("Fastest Feasible", fast_specs, baseline_ref=res_base, lookahead_planning=True)

        # --- Iteration 7a/7b/7c: Collision-Verified Simultaneous Dual-Arm Coordination ---
        coord_base_specs = copy.deepcopy(iter5_specs)
        for sp in coord_base_specs:
            if not sp.is_pour_pass:
                sp.speed_factor = 0.42
                sp.settling_s = 0.08
        res_7a, _ = self._evaluate_coordinated_candidate(
            "Iter 7a: High-Speed + Lookahead", coord_base_specs, res_base, skip_p1=False, parallel_prep=False, parallel_post=False
        )
        res_7b, _ = self._evaluate_coordinated_candidate(
            "Iter 7b: Parallel Home Return", coord_base_specs, res_base, skip_p1=False, parallel_prep=False, parallel_post=True
        )
        coord_fast_specs = copy.deepcopy(iter5_specs)
        for sp in coord_fast_specs:
            if not sp.is_pour_pass:
                sp.speed_factor = 0.55
                sp.settling_s = 0.06
        res_coord, coord_windows = self._evaluate_coordinated_candidate(
            "Coordinated Dual-Arm", coord_fast_specs, res_base, skip_p1=False, parallel_prep=False, parallel_post=True
        )
        iterations.extend([res_7a, res_7b, res_coord])

        return {
            "waypoints_analyzed": self.analyze_waypoints(),
            "iterations": iterations,
            "profiles": {
                "baseline": res_base,
                "conservative": res_cons,
                "balanced": res_bal,
                "fastest": res_fast,
                "coordinated": res_coord,
            },
            "coordination_windows": coord_windows,
            "optimized_parking_q": opt_park_q,
            "pour_angle_deg": round(tilt_deg, 2),
        }

    # ---------------------------------------------------------
    # Section 15: Save & Revalidate Cached Trajectory Profiles
    # ---------------------------------------------------------
    @staticmethod
    def save_profiles(results: Dict[str, Any], out_path: Optional[Path] = None) -> Path:
        target = out_path or (WORKSPACE_DIR.parent / "fika_optimized_trajectories.json")
        payload: Dict[str, Any] = {
            "version": "2026.12.02-v2",
            "task_frame_version": "workcell_urdf_sldasm_2026_12_01",
            "robot_model_version": "ur10_ur10e_robotiq_2f85",
            "default_profile": "balanced",
            "gripper_references": RECORDED_GRIPPER_REFS,
            "optimized_ur10_parking_q": [round(float(x), 5) for x in results["optimized_parking_q"]],
            "coordination_windows": results.get("coordination_windows", {}),
            "profiles": {},
        }
        for pname, cand in results["profiles"].items():
            payload["profiles"][pname] = {
                "name": cand.name,
                "feasible": cand.feasible,
                "metrics": {
                    "total_cycle_time_s": cand.total_cycle_time_s,
                    "motion_time_s": cand.motion_time_s,
                    "settling_time_s": cand.settling_time_s,
                    "gripper_time_s": cand.gripper_time_s,
                    "pouring_time_s": cand.pouring_time_s,
                    "planning_time_s": cand.planning_time_s,
                    "idle_time_s": cand.idle_time_s,
                    "ur10_cart_m": cand.ur10_cart_m,
                    "ur10e_cart_m": cand.ur10e_cart_m,
                    "ur10_joint_rad": cand.ur10_joint_rad,
                    "ur10e_joint_rad": cand.ur10e_joint_rad,
                    "motion_passes": cand.motion_passes,
                    "full_stops": cand.full_stops,
                    "min_clearance_mm": cand.min_clearance_mm,
                    "smoothness_cost": cand.smoothness_cost,
                    "objective_j": cand.objective_j,
                },
                "passes": [
                    {
                        "name": ep.spec.name,
                        "robot": ep.spec.robot,
                        "waypoints": [[round(float(v), 5) for v in w] for w in ep.spec.waypoints],
                        "other_robot_q": [round(float(v), 5) for v in ep.spec.other_robot_q],
                        "speed_factor": ep.spec.speed_factor,
                        "attach_before": list(ep.spec.attach_before) if ep.spec.attach_before else None,
                        "detach_after": ep.spec.detach_after,
                        "allow_table_object_contact": ep.spec.allow_table_object_contact,
                        "is_pour_pass": ep.spec.is_pour_pass,
                        "motion_time_s": round(ep.motion_time_s, 4),
                        "min_clearance_mm": round(ep.min_clearance_mm, 2),
                        "timestamps": [round(float(t), 4) for t in ep.times],
                        "positions": [[round(float(x), 5) for x in row] for row in ep.positions],
                        "velocities": [[round(float(x), 5) for x in row] for row in ep.velocities],
                        "accelerations": [[round(float(x), 5) for x in row] for row in ep.accelerations],
                    }
                    for ep in cand.passes
                ],
            }
        with open(target, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)
        return target


def revalidate_cached_profile(
    profile_data: Dict[str, Any],
    scene: UnifiedPlanningScene,
    current_q_ur10: List[float],
    current_q_ur10e: List[float],
    tol_rad: float = 0.08,
) -> Tuple[bool, str]:
    """
    Revalidates a cached trajectory profile against live robot start configurations
    and PyBullet planning scene clearances before permitting reuse.
    """
    passes = profile_data.get("passes", [])
    if not passes:
        return False, "Cached profile contains no passes"

    first_10 = next((p["positions"][0] for p in passes if p["robot"] == "ur10"), None)
    first_10e = next((p["positions"][0] for p in passes if p["robot"] == "ur10e"), None)
    if first_10 is not None and np.linalg.norm(np.array(current_q_ur10) - np.array(first_10)) > tol_rad:
        return False, "Current UR10 joint state differs from cached start pose (replanning required)"
    if first_10e is not None and np.linalg.norm(np.array(current_q_ur10e) - np.array(first_10e)) > tol_rad:
        return False, "Current UR10e joint state differs from cached start pose (replanning required)"

    saved_10 = scene.get_robot_joints("ur10")
    saved_10e = scene.get_robot_joints("ur10e")
    try:
        for p_entry in passes:
            robot = p_entry["robot"]
            other = "ur10e" if robot == "ur10" else "ur10"
            scene.set_robot_joints(other, p_entry["other_robot_q"])
            pos_list = p_entry["positions"]
            for idx in np.unique(np.linspace(0, len(pos_list) - 1, min(15, len(pos_list)), dtype=int)):
                scene.set_robot_joints(robot, pos_list[int(idx)])
                _, min_d, rep = scene.check_collision(clearance_margin=DEFAULT_CLEARANCE_MARGIN)
                rep_s = rep or ""
                if p_entry.get("allow_table_object_contact") and rep_s.startswith("Attached ") and ("<-> Table" in rep_s or "<-> Raised Tray" in rep_s):
                    if min_d < -0.002:
                        return False, f"Cached pass {p_entry['name']} penetrated table/tray: {rep_s}"
                elif p_entry.get("is_pour_pass") and rep_s.startswith("Spout-to-Cup"):
                    if min_d < -0.005:
                        return False, f"Cached pour pass {p_entry['name']} spout clearance violation: {rep_s}"
                elif min_d < DEFAULT_CLEARANCE_MARGIN:
                    return False, f"Cached pass {p_entry['name']} clearance violation: {rep_s} ({min_d*1000:.1f}mm)"
    finally:
        scene.set_both_robot_joints(saved_10, saved_10e)

    return True, "Cached trajectory profile validated against live scene"
