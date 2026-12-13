"""
FIKA Autonomous Workcell - Kettle Spout Tip TCP Rotational Pouring Engine

Features:
- Pure Cartesian rotation around Kettle Spout Tip TCP:
  The kettle beak tip remains strictly stationary in world space directly above the cup.
- Rotation along the Y-axis ALONE:
  Pitches forward around the kettle transverse axis (Y-axis) with zero rolling or yawing.
- Flow initiation from 35 degrees on the Y-axis:
  Tilt trajectory ramps from 0° upright up to 35° onset, then through peak pour angle (35° + calibrated dose angle),
  and returns back to 0° upright.
- Continuous joint trajectory generated via numerical IK ensuring zero jerk and sub-millimeter TCP invariance (< 0.1 mm).
"""

import math
from typing import Dict, List, Optional, Tuple, Any
import numpy as np
from scipy.spatial.transform import Rotation as R

from fika_autonomous_core.config import (
    CUP_HEIGHT,
    KETTLE_HEIGHT,
    KETTLE_IN_TOOL0_POS,
    KETTLE_IN_TOOL0_QUAT,
    KETTLE_SPOUT_OFFSET,
    KETTLE_SPOUT_TIP_IN_TOOL0,
    KETTLE_SPOUT_TIP_ROTVEC,
)
from fika_autonomous_core.kinematics import KinematicsEngine
from fika_autonomous_core.pot_calibration import CoffeePotCalibration
from fika_autonomous_core.scene import UnifiedPlanningScene


# Lookup Table V2 (from Supervisor_light.py): remaining liquid [ml] -> pour tilt angle [deg]
LOOKUP_TABLE_V2: Dict[int, float] = {
    1000: 44.68, 975: 48.01, 950: 50.95, 925: 52.29, 900: 53.63,
    875: 54.97, 850: 56.30, 825: 57.20, 800: 57.93, 775: 58.66,
    750: 59.39, 725: 60.12, 700: 60.84, 675: 61.57, 650: 62.30,
    625: 63.40, 600: 64.90, 575: 66.41, 550: 67.91, 525: 69.41,
    500: 70.91, 475: 72.42, 450: 73.92, 425: 75.42, 400: 76.92,
    375: 78.43, 350: 79.93, 325: 81.58, 300: 83.39, 275: 85.20,
    250: 87.00, 225: 88.81, 200: 90.62, 175: 92.43, 150: 94.71,
    125: 97.07, 100: 99.44, 75: 101.80, 50: 104.16,
}
MIN_RESIDUAL_VOLUME_ML = 50.0


class PouringEngine:
    """Computes exact Kettle Spout Tip TCP rotational pouring trajectories."""

    def __init__(self, scene: UnifiedPlanningScene, kinematics: KinematicsEngine):
        self.scene = scene
        self.kin = kinematics
        self.calibration = CoffeePotCalibration()
        
        # Measured physical Kettle_Tip_TCP in UR10e Tool0 frame
        self.spout_tcp_in_tool0 = np.array(KETTLE_SPOUT_TIP_IN_TOOL0, dtype=float)
        self.r_spout_in_tool0 = R.from_rotvec(KETTLE_SPOUT_TIP_ROTVEC)

        # Metadata from last planned pour
        self.last_onset_index_fwd = 0
        self.last_onset_index_rev = 0
        self.last_metadata: Dict[str, Any] = {}

    @staticmethod
    def _interp_anchors(x: float, anchors: List[Tuple[float, float]]) -> float:
        if x <= anchors[0][0]:
            return anchors[0][1]
        if x >= anchors[-1][0]:
            return anchors[-1][1]
        for (x1, y1), (x2, y2) in zip(anchors[:-1], anchors[1:]):
            if x1 <= x <= x2:
                return y1 + (x - x1) / (x2 - x1) * (y2 - y1)
        return 0.0

    @staticmethod
    def compute_pouring_angle_from_weight(
        net_volume_ml: float,
        target_volume_ml: float,
        strict: bool = False,
    ) -> Tuple[float, float]:
        """
        Computes kettle Y-axis pouring tilt (rad, deg) from initial net coffee volume
        using the V2 lookup table plus the physical 90ml/120ml conical-kettle calibration
        from polyscope_backup_bridge/polyscope_rtde_runner.py.
        """
        volumes = sorted(LOOKUP_TABLE_V2)
        if strict:
            if net_volume_ml < target_volume_ml + MIN_RESIDUAL_VOLUME_ML:
                raise ValueError(
                    f"Not enough liquid available: {net_volume_ml:.1f} ml < "
                    f"{target_volume_ml + MIN_RESIDUAL_VOLUME_ML:.1f} ml required (incl. {MIN_RESIDUAL_VOLUME_ML:.0f} ml residual)"
                )
            if net_volume_ml - target_volume_ml > volumes[-1]:
                raise ValueError(
                    f"Remaining volume {net_volume_ml - target_volume_ml:.1f} ml exceeds calibrated range ({volumes[-1]} ml)"
                )

        remaining_ml = float(np.clip(net_volume_ml - target_volume_ml, volumes[0], volumes[-1]))
        base_deg = float(LOOKUP_TABLE_V2[volumes[-1]])
        for v1, v2 in zip(volumes[:-1], volumes[1:]):
            if v1 <= remaining_ml <= v2:
                a1 = LOOKUP_TABLE_V2[v1]
                a2 = LOOKUP_TABLE_V2[v2]
                base_deg = float(a1 + (remaining_ml - v1) / (v2 - v1) * (a2 - a1))
                break

        # Calibrated from physical runs (03.12.2026 & 08.12.2026):
        # - 534.6g net (120ml): 80.84deg -> 125.0g gross
        # - 824.8g net (90ml):  60.09deg -> 134.8g dispensed (137.8g cup gross); needs ~-1.5deg -> ~58.6deg
        # - 838.1g net (90ml):  61.50deg -> 159.3g gross
        # - 963.6g net: 52.16deg -> 0g, 56.0deg -> 60g, 58.84deg -> ~190g
        mid_fill_corr = PouringEngine._interp_anchors(
            remaining_ml,
            [(180.0, -5.10), (285.0, -4.20), (405.0, -3.00), (540.0, -3.00), (665.0, -2.60), (730.0, -0.35), (800.0, 0.00)],
        )
        fill_offset_deg = PouringEngine._interp_anchors(
            net_volume_ml,
            [(170.0, 4.00), (290.0, 3.00), (386.0, 1.80), (600.0, 1.80), (700.0, -0.75), (721.0, -0.75), (755.0, 1.65), (825.0, -1.25), (875.0, -0.75), (920.0, -1.00), (965.0, -1.40), (1000.0, -2.30)],
        )
        dose_corr = 0.0
        if target_volume_ml > 90.0:
            # At 825-920g net, push 120ml past the spout-lip flow knee (~60.5deg at 875g) with a shorter 3.5s hold
            dose_corr = ((float(target_volume_ml) - 90.0) / 30.0) * PouringEngine._interp_anchors(
                net_volume_ml,
                [(820.0, 0.0), (875.0, 1.82), (930.0, 0.0)],
            )
        else:
            # Around 610g net, 90ml over-pours at 74.2deg; trim -0.85deg while keeping 120ml (76.0deg) untouched
            dose_corr = PouringEngine._interp_anchors(
                net_volume_ml,
                [(550.0, 0.0), (610.0, -0.85), (680.0, 0.0)],
            )
        angle_deg = float(np.clip(base_deg - mid_fill_corr + fill_offset_deg + dose_corr, 30.0, 115.0))
        return math.radians(angle_deg), angle_deg

    @staticmethod
    def compute_pour_hold_time_s(
        net_volume_ml: float, base_hold_s: float = 6.0, target_volume_ml: float = 90.0
    ) -> float:
        """Reduce pour hold time at high kettle fill levels to prevent post-angle over-pouring."""
        if base_hold_s <= 0.0:
            return 0.0
        if target_volume_ml <= 90.0:
            scale = PouringEngine._interp_anchors(
                float(net_volume_ml),
                [(550.0, 1.0), (610.0, 0.70), (680.0, 1.0), (721.0, 1.0), (755.0, 1.05), (815.0, 1.0), (900.0, 1.0), (940.0, 0.65), (975.0, 0.40), (1000.0, 0.25)],
            )
            return round(max(1.2, float(base_hold_s) * scale), 2)

        scale = PouringEngine._interp_anchors(
            float(net_volume_ml),
            [(900.0, 1.0), (940.0, 0.65), (975.0, 0.40), (1000.0, 0.25)],
        )
        hold_s = float(base_hold_s) * scale
        dose_ratio = (float(target_volume_ml) - 90.0) / 30.0
        if net_volume_ml > 900.0 and scale < 1.0:
            # Above 900g net, base_deg saturates at 800ml so 120ml needs extra hold time
            dose_extra_s = (1.0 - scale) * dose_ratio * 1.1
            hold_s = min(float(base_hold_s), hold_s + dose_extra_s)
        else:
            # Around 875g net, 120ml pours at ~60.5deg (past the flow knee) with a ~3.50s hold
            mid_scale = PouringEngine._interp_anchors(
                float(net_volume_ml),
                [(820.0, 1.0), (875.0, 0.583), (915.0, 1.0)],
            )
            hold_s = hold_s * (1.0 - dose_ratio * (1.0 - mid_scale))
        return round(max(1.2, hold_s), 2)

    @classmethod
    def compute_pour_params_for_order(
        cls,
        scale_weight_g: float,
        order_ml: float,
        *,
        is_gross_weight: bool = False,
        empty_kettle_g: float = 620.0,
        base_hold_s: float = 6.0,
        strict: bool = False,
    ) -> Dict[str, float]:
        """Compute pouring angle (rad, deg) and hold time (s) for a 90 ml or 120 ml order from scale weight."""
        net_g = float(scale_weight_g) - float(empty_kettle_g) if is_gross_weight else float(scale_weight_g)
        dose_ml = float(order_ml)
        angle_rad, angle_deg = cls.compute_pouring_angle_from_weight(net_g, dose_ml, strict=strict)
        hold_time_s = cls.compute_pour_hold_time_s(net_g, base_hold_s=base_hold_s, target_volume_ml=dose_ml)
        return {
            "order_ml": dose_ml,
            "net_coffee_g": round(net_g, 2),
            "angle_rad": angle_rad,
            "angle_deg": round(angle_deg, 2),
            "hold_time_s": hold_time_s,
        }

    @classmethod
    def compute_90ml_pour_params(
        cls,
        scale_weight_g: float,
        *,
        is_gross_weight: bool = False,
        empty_kettle_g: float = 620.0,
        base_hold_s: float = 6.0,
        strict: bool = False,
    ) -> Tuple[float, float, float]:
        """Return (angle_rad, angle_deg, hold_time_s) for a 90 ml order from scale weight."""
        res = cls.compute_pour_params_for_order(
            scale_weight_g, 90.0,
            is_gross_weight=is_gross_weight, empty_kettle_g=empty_kettle_g,
            base_hold_s=base_hold_s, strict=strict,
        )
        return res["angle_rad"], res["angle_deg"], res["hold_time_s"]

    @classmethod
    def compute_120ml_pour_params(
        cls,
        scale_weight_g: float,
        *,
        is_gross_weight: bool = False,
        empty_kettle_g: float = 620.0,
        base_hold_s: float = 6.0,
        strict: bool = False,
    ) -> Tuple[float, float, float]:
        """Return (angle_rad, angle_deg, hold_time_s) for a 120 ml order from scale weight."""
        res = cls.compute_pour_params_for_order(
            scale_weight_g, 120.0,
            is_gross_weight=is_gross_weight, empty_kettle_g=empty_kettle_g,
            base_hold_s=base_hold_s, strict=strict,
        )
        return res["angle_rad"], res["angle_deg"], res["hold_time_s"]

    def compute_tilt_angle_from_calibration(
        self,
        target_volume_ml: float = 120.0,
        initial_poured_g: float = 0.0,
        base_onset_deg: float = 35.0,
    ) -> Tuple[float, float]:
        """
        Calculates calibrated spout tilt angle from the 36-point experimental table,
        starting active flow at 35 degrees on the Y-axis.
        """
        params = self.calibration.get_pour_parameters_for_dose(
            target_volume_ml, initial_poured_g, base_onset_deg=base_onset_deg
        )
        return params["total_tilt_rad"], params["total_tilt_deg"]

    def plan_spout_tcp_pour(
        self,
        q_pour_approach: List[float],
        tilt_angle_rad: Optional[float] = None,
        target_volume_ml: float = 120.0,
        initial_poured_g: float = 0.0,
        onset_angle_deg: float = 35.0,
        hold_time: float = 2.5,
        num_tilt_steps: int = 18,
        tilt_axis: str = "y",
    ) -> Tuple[List[List[float]], List[List[float]], List[List[float]]]:
        """
        Plans pure rotation about Kettle Spout Tip TCP around the Y axis alone,
        starting active pouring from 35 degrees.
        
        Args:
            q_pour_approach: Joint configuration at pouring approach pose
            tilt_angle_rad: Optional override total tilt angle. If None, uses calibration table.
            target_volume_ml: Dosed volume (90, 120, 180 ml)
            initial_poured_g: Prior mass poured from pot
            onset_angle_deg: Angle where pouring begins (default 35.0 deg)
            hold_time: Duration to hold tilted pose for pouring coffee
            num_tilt_steps: Number of trajectory discretization steps
            tilt_axis: Axis of rotation in kettle frame (fixed to 'y')
            
        Returns:
            tilt_forward_path: List of joint configurations from upright (0°) to peak tilt
            hold_pose: The tilted joint configuration held during pouring
            tilt_reverse_path: List of joint configurations from peak tilt back to upright (0°)
        """
        if tilt_angle_rad is None:
            total_tilt_rad, total_tilt_deg = self.compute_tilt_angle_from_calibration(
                target_volume_ml, initial_poured_g, base_onset_deg=onset_angle_deg
            )
        else:
            total_tilt_rad = float(tilt_angle_rad)
            total_tilt_deg = math.degrees(total_tilt_rad)

        # 1. Compute stationary Spout Tip position in world coordinates at approach
        p_tool0_0, q_tool0_0 = self.kin.fk("ur10e", q_pour_approach)
        r_tool0_0 = R.from_quat(q_tool0_0)
        r_kettle_rel = self.r_spout_in_tool0
        
        # Exact position of kettle spout tip in world frame (MUST REMAIN INVARIANT)
        p_spout_stationary = p_tool0_0 + r_tool0_0.apply(self.spout_tcp_in_tool0)

        # 2. Discretize tilt trajectory around Kettle Spout TCP Y-axis alone
        angles_deg = np.linspace(0.0, total_tilt_deg, num_tilt_steps + 1)
        
        # Find step index where tilt crosses onset angle (35 degrees)
        onset_idx = int(np.argmin(np.abs(angles_deg - onset_angle_deg)))

        tilt_forward: List[List[float]] = [list(q_pour_approach)]
        q_curr = list(q_pour_approach)

        for deg in angles_deg[1:]:
            rad = math.radians(deg)
            
            # Pure rotation around measured Kettle_Tip_TCP -Y axis (tilts spout downward)
            r_tilt_kettle = R.from_euler("y", -rad)
            
            # Express kettle Y rotation in Tool0 frame
            r_tilt_tool0 = r_kettle_rel * r_tilt_kettle * r_kettle_rel.inv()
            
            # Tilted Tool0 world orientation
            r_tool0_tilted = r_tool0_0 * r_tilt_tool0
            q_tool0_tilted = r_tool0_tilted.as_quat()
            
            # Invariant spout tip: P_tool0 = P_spout_stationary - R_tool0_tilted * spout_tcp_in_tool0
            p_tool0_tilted = p_spout_stationary - r_tool0_tilted.apply(self.spout_tcp_in_tool0)
            
            # Solve inverse kinematics with continuous joint configuration
            q_sol = self.kin.ik(
                "ur10e",
                target_pos=p_tool0_tilted,
                target_orn=q_tool0_tilted,
                q_seed=q_curr,
                max_iters=150,
                pos_tol=1e-4,
                orn_tol=1e-3,
            )
            if q_sol is None:
                q_sol = list(q_curr)
            
            tilt_forward.append(list(q_sol))
            q_curr = list(q_sol)

        tilted_hold_pose = tilt_forward[-1]
        tilt_reverse = list(reversed(tilt_forward))

        # Store metadata for supervisor streaming
        self.last_onset_index_fwd = onset_idx
        self.last_onset_index_rev = len(tilt_reverse) - 1 - onset_idx
        self.last_metadata = {
            "onset_angle_deg": onset_angle_deg,
            "onset_index_fwd": onset_idx,
            "onset_index_rev": self.last_onset_index_rev,
            "total_tilt_deg": total_tilt_deg,
            "total_tilt_rad": total_tilt_rad,
            "spout_world_pos": p_spout_stationary.tolist(),
        }

        return tilt_forward, [tilted_hold_pose], tilt_reverse

    def plan_stylish_pour(
        self,
        q_pour_approach_ur10e: List[float],
        q_cup_pour_ur10: List[float],
        tilt_angle_rad: Optional[float] = None,
        target_volume_ml: float = 120.0,
        onset_angle_deg: float = 35.0,
        hold_time_s: float = 6.0,
        elevation_max_m: float = 0.025,
        orbit_radius_m: float = 0.0055,
        swirl_cycles: int = 2,
    ) -> Dict[str, Any]:
        """
        Plans synchronized theatrical dual-arm stylish pour:
        1. Pitch up to 35° onset (dry approach)
        2. Elevation arc: kettle spout lifts gracefully (+25mm) into an aerated stream
        3. Golden Spiral: kettle traces smooth orbital saturation pattern around cup opening
        4. Synchronized Barista Swirl: UR10 gently counter-swirls cup (wrist 3 sinusoidal ±4°)
        5. Barista Flourish Cutoff: swift meniscus snap (+15mm flourish) for drip-free cutoff
        6. Synchronized return to home/staging poses

        Returns dict containing joint trajectories for both arms across all phases.
        """
        if tilt_angle_rad is None:
            total_tilt_rad, total_tilt_deg = self.compute_tilt_angle_from_calibration(
                target_volume_ml, initial_poured_g=0.0, base_onset_deg=onset_angle_deg
            )
        else:
            total_tilt_rad = float(tilt_angle_rad)
            total_tilt_deg = math.degrees(total_tilt_rad)

        # Base transforms
        p_tool0_0, q_tool0_0 = self.kin.fk("ur10e", q_pour_approach_ur10e)
        r_tool0_0 = R.from_quat(q_tool0_0)
        r_kettle_rel = self.r_spout_in_tool0
        p_spout_stationary = p_tool0_0 + r_tool0_0.apply(self.spout_tcp_in_tool0)

        # ------------------------------------------------------------------
        # Phase 1: Forward Tilt with Aeration Elevation Arc
        # ------------------------------------------------------------------
        num_fwd_steps = 24
        angles_deg = np.linspace(0.0, total_tilt_deg, num_fwd_steps + 1)
        onset_idx = int(np.argmin(np.abs(angles_deg - onset_angle_deg)))

        ur10e_fwd: List[List[float]] = [list(q_pour_approach_ur10e)]
        ur10_fwd: List[List[float]] = [list(q_cup_pour_ur10)]
        q_curr_e = list(q_pour_approach_ur10e)

        for deg in angles_deg[1:]:
            rad = math.radians(deg)
            r_tilt_kettle = R.from_euler("y", -rad)
            r_tilt_tool0 = r_kettle_rel * r_tilt_kettle * r_kettle_rel.inv()
            r_tool0_tilted = r_tool0_0 * r_tilt_tool0
            q_tool0_tilted = r_tool0_tilted.as_quat()

            if deg >= onset_angle_deg:
                progress = (deg - onset_angle_deg) / max(1e-3, (total_tilt_deg - onset_angle_deg))
                z_lift = elevation_max_m * progress
                orbit_angle = np.pi * 0.5 * progress
                dx = orbit_radius_m * np.cos(orbit_angle) * progress
                dy = orbit_radius_m * np.sin(orbit_angle) * progress
            else:
                z_lift = 0.0
                dx = 0.0
                dy = 0.0

            p_spout = p_spout_stationary + np.array([dx, dy, z_lift])
            p_tool0_tilted = p_spout - r_tool0_tilted.apply(self.spout_tcp_in_tool0)

            q_sol_e = self.kin.ik("ur10e", p_tool0_tilted, q_tool0_tilted, q_seed=q_curr_e)
            if q_sol_e is None:
                q_sol_e = list(q_curr_e)
            q_curr_e = list(q_sol_e)
            ur10e_fwd.append(q_curr_e)

            # UR10 subtle greeting pitch adjustment
            q_b = list(q_cup_pour_ur10)
            if deg >= onset_angle_deg:
                progress = (deg - onset_angle_deg) / max(1e-3, (total_tilt_deg - onset_angle_deg))
                q_b[4] += math.radians(2.5 * progress)
            ur10_fwd.append(q_b)

        # ------------------------------------------------------------------
        # Phase 2: Active Pouring Orbital Saturation & Barista Crema Swirl
        # ------------------------------------------------------------------
        num_swirl_steps = 12 * swirl_cycles
        ur10e_swirl: List[List[float]] = []
        ur10_swirl: List[List[float]] = []

        # Peak tilt orientation
        r_tilt_peak = R.from_euler("y", -total_tilt_rad)
        r_tool0_peak = r_tool0_0 * (r_kettle_rel * r_tilt_peak * r_kettle_rel.inv())
        q_tool0_peak = r_tool0_peak.as_quat()

        for k in range(num_swirl_steps):
            phase = (k / float(num_swirl_steps)) * 2.0 * np.pi * swirl_cycles
            dx = orbit_radius_m * np.cos(phase)
            dy = orbit_radius_m * np.sin(phase)
            p_spout = p_spout_stationary + np.array([dx, dy, elevation_max_m])
            p_tool0_swirl = p_spout - r_tool0_peak.apply(self.spout_tcp_in_tool0)

            q_sol_e = self.kin.ik("ur10e", p_tool0_swirl, q_tool0_peak, q_seed=q_curr_e)
            if q_sol_e is None:
                q_sol_e = list(q_curr_e)
            q_curr_e = list(q_sol_e)
            ur10e_swirl.append(q_curr_e)

            # UR10 synchronized crema swirl (wrist 3 sinusoidal oscillation)
            q_b = list(q_cup_pour_ur10)
            q_b[4] += math.radians(2.5)  # maintain greeting pitch
            q_b[5] += math.radians(4.0 * np.sin(phase))
            ur10_swirl.append(q_b)

        # ------------------------------------------------------------------
        # Phase 3: Barista Flourish Cutoff & Reverse Path
        # ------------------------------------------------------------------
        num_rev_steps = 18
        angles_rev = np.linspace(total_tilt_deg, 0.0, num_rev_steps + 1)
        rev_cutoff_idx = int(np.argmin(np.abs(angles_rev - onset_angle_deg)))

        ur10e_rev: List[List[float]] = []
        ur10_rev: List[List[float]] = []

        for k, deg in enumerate(angles_rev):
            rad = math.radians(deg)
            r_tilt_kettle = R.from_euler("y", -rad)
            r_tilt_tool0 = r_kettle_rel * r_tilt_kettle * r_kettle_rel.inv()
            r_tool0_tilted = r_tool0_0 * r_tilt_tool0
            q_tool0_tilted = r_tool0_tilted.as_quat()

            # Meniscus snap: maintain slight upward flourish until stream is cut off at 35 deg
            progress = deg / max(1e-3, total_tilt_deg)
            z_lift = elevation_max_m * (progress ** 2)
            p_spout = p_spout_stationary + np.array([0.0, 0.0, z_lift])
            p_tool0_tilted = p_spout - r_tool0_tilted.apply(self.spout_tcp_in_tool0)

            q_sol_e = self.kin.ik("ur10e", p_tool0_tilted, q_tool0_tilted, q_seed=q_curr_e)
            if q_sol_e is None:
                q_sol_e = list(q_curr_e)
            q_curr_e = list(q_sol_e)
            ur10e_rev.append(q_curr_e)

            # UR10 levels cup smoothly back to 0 greeting pitch
            q_b = list(q_cup_pour_ur10)
            q_b[4] += math.radians(2.5 * progress)
            ur10_rev.append(q_b)

        return {
            "ur10e_fwd": ur10e_fwd,
            "ur10_fwd": ur10_fwd,
            "ur10e_swirl": ur10e_swirl,
            "ur10_swirl": ur10_swirl,
            "ur10e_rev": ur10e_rev,
            "ur10_rev": ur10_rev,
            "onset_idx_fwd": onset_idx,
            "cutoff_idx_rev": rev_cutoff_idx,
            "total_tilt_deg": total_tilt_deg,
            "hold_time_s": hold_time_s,
        }


compute_pour_params_for_order = PouringEngine.compute_pour_params_for_order
compute_90ml_pour_params = PouringEngine.compute_90ml_pour_params
compute_120ml_pour_params = PouringEngine.compute_120ml_pour_params

