#!/usr/bin/env python3
"""
FIKA Workcell - Kettle Pouring Model & Spout TCP Kinematics
Calculates the required kettle tilt angle and timing based on initial gross weight
for a target 200 ml pour, and generates waypoints that pivot strictly around
the kettle spout tip TCP to prevent liquid spilling.
"""

import math
import os
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

DEFAULT_CONFIG_PATH = Path("/home/mullai/fika/fika_ws/src/workcell_urdf/config/pouring_lookup_table.yaml")

DEFAULT_CALIBRATION_POINTS = [
    # [gross_weight_g, max_tilt_deg, tilt_duration_s, hold_time_s]
    # Calibrated with empty kettle raw tare weight = 620.0 g:
    [820.0, 78.0, 3.5, 4.0],   # 200g liquid
    [920.0, 71.0, 3.2, 3.8],   # 300g liquid
    [1020.0, 64.0, 3.0, 3.5],  # 400g liquid
    [1120.0, 56.0, 2.8, 3.2],  # 500g liquid
    [1220.0, 49.0, 2.5, 3.0],  # 600g liquid
    [1370.0, 42.0, 2.2, 2.8],  # 750g liquid
    [1570.0, 36.0, 2.0, 2.5],  # 950g liquid
]

DEFAULT_SPOUT_OFFSET = {"x": 0.000, "y": 0.160, "z": 0.220}


class KettlePouringModel:
    """Manages pouring calibration lookup, interpolation, and spout TCP kinematics."""

    def __init__(self, config_path: Optional[Path] = None):
        self.config_path = config_path or DEFAULT_CONFIG_PATH
        self.target_volume_ml = 200.0
        self.kettle_tare_weight_g = 620.0  # Empty kettle raw weight read from scale
        self.min_safe_weight_g = 820.0     # 620g tare + 200g min liquid
        self.max_tilt_limit_deg = 85.0
        self.spout_offset = np.array([DEFAULT_SPOUT_OFFSET["x"],
                                      DEFAULT_SPOUT_OFFSET["y"],
                                      DEFAULT_SPOUT_OFFSET["z"]], dtype=float)
        self.calibration_points = list(DEFAULT_CALIBRATION_POINTS)
        self.load_config()

    def load_config(self):
        """Loads calibration parameters and lookup table from YAML config if available."""
        if self.config_path.exists():
            try:
                data = yaml.safe_load(self.config_path.read_text())
                params = data.get("pouring_parameters", {})
                self.target_volume_ml = float(params.get("target_volume_ml", self.target_volume_ml))
                self.kettle_tare_weight_g = float(params.get("kettle_tare_weight_g", self.kettle_tare_weight_g))
                self.min_safe_weight_g = float(params.get("min_safe_weight_g", self.min_safe_weight_g))
                self.max_tilt_limit_deg = float(params.get("max_tilt_limit_deg", self.max_tilt_limit_deg))

                spout = data.get("spout_tcp_offset", {})
                self.spout_offset = np.array([
                    float(spout.get("x", DEFAULT_SPOUT_OFFSET["x"])),
                    float(spout.get("y", DEFAULT_SPOUT_OFFSET["y"])),
                    float(spout.get("z", DEFAULT_SPOUT_OFFSET["z"])),
                ], dtype=float)

                calib = data.get("calibration_points", [])
                if calib:
                    self.calibration_points = sorted([[float(x) for x in pt] for pt in calib], key=lambda p: p[0])
            except Exception as e:
                print(f"[KettlePouringModel] Warning: Error parsing config {self.config_path}: {e}; using defaults.")

    def compute_tilt_profile(self, initial_gross_weight_g: float, target_volume_ml: float = 200.0) -> Dict:
        """
        Computes required tilt angle (degrees and radians), tilt duration, and hold time
        based on the initial gross weight of the kettle on the scale.
        """
        net_liquid_g = initial_gross_weight_g - self.kettle_tare_weight_g
        insufficient_liquid = net_liquid_g < target_volume_ml or initial_gross_weight_g < self.min_safe_weight_g

        weights = [pt[0] for pt in self.calibration_points]
        tilts = [pt[1] for pt in self.calibration_points]
        durations = [pt[2] for pt in self.calibration_points]
        holds = [pt[3] for pt in self.calibration_points]

        # Clamp weight within calibration table boundaries for interpolation
        w_clamped = max(weights[0], min(weights[-1], initial_gross_weight_g))
        tilt_deg = float(np.interp(w_clamped, weights, tilts))
        tilt_duration_s = float(np.interp(w_clamped, weights, durations))
        hold_time_s = float(np.interp(w_clamped, weights, holds))

        # Scale hold time if target volume differs from nominal 200 ml
        if target_volume_ml != 200.0 and target_volume_ml > 0:
            scale_factor = target_volume_ml / 200.0
            hold_time_s *= scale_factor

        # Safety clamp on max tilt limit
        tilt_deg = min(tilt_deg, self.max_tilt_limit_deg)
        tilt_rad = math.radians(tilt_deg)

        return {
            "initial_gross_weight_g": initial_gross_weight_g,
            "net_liquid_g": max(0.0, net_liquid_g),
            "target_volume_ml": target_volume_ml,
            "max_tilt_deg": round(tilt_deg, 2),
            "max_tilt_rad": round(tilt_rad, 4),
            "tilt_duration_s": round(tilt_duration_s, 2),
            "hold_time_s": round(hold_time_s, 2),
            "insufficient_liquid": insufficient_liquid,
            "estimated_remaining_liquid_g": max(0.0, net_liquid_g - target_volume_ml),
        }

    def compute_spout_world_position(self, flange_position: np.ndarray, flange_quat: np.ndarray) -> np.ndarray:
        """
        Computes the 3D position of the kettle spout tip in world coordinates
        given the flange position and orientation quaternion [qx, qy, qz, qw].
        """
        r = R.from_quat(flange_quat)
        spout_world = flange_position + r.apply(self.spout_offset)
        return spout_world

    def generate_spout_rotation_waypoints(
        self,
        flange_start_pos: np.ndarray,
        flange_start_quat: np.ndarray,
        tilt_rad: float,
        num_steps: int = 20,
        tilt_axis_local: Tuple[float, float, float] = (1.0, 0.0, 0.0)
    ) -> List[Dict]:
        """
        Generates Cartesian waypoints for the robot flange such that the kettle rotates
        around the spout tip TCP. The physical spout tip remains fixed in space while the
        flange moves along an arc compensating for the rotation.

        tilt_axis_local: Rotation axis in the flange frame. With spout at +Y, +Z,
                         pitching forward occurs around the local X axis (1, 0, 0).

        Returns:
            List of waypoints: [{'position': [x, y, z], 'quaternion': [qx, qy, qz, qw], 'time_from_start': t}, ...]
        """
        r_start = R.from_quat(flange_start_quat)
        p_spout_world = flange_start_pos + r_start.apply(self.spout_offset)

        norm_axis = np.array(tilt_axis_local, dtype=float)
        norm_axis = norm_axis / np.linalg.norm(norm_axis)

        waypoints = []
        for i in range(num_steps + 1):
            s = float(i) / float(num_steps)
            # Smooth S-curve (cosine ease-in ease-out) for smooth physical liquid pour
            smooth_s = 0.5 * (1.0 - math.cos(math.pi * s))
            current_tilt = smooth_s * tilt_rad

            # Incremental rotation about the local tilt axis
            r_inc = R.from_rotvec(current_tilt * norm_axis)
            r_current = r_start * r_inc

            # Compute flange position that preserves spout stationary point
            p_flange = p_spout_world - r_current.apply(self.spout_offset)
            q_current = r_current.as_quat()

            waypoints.append({
                "step": i,
                "fraction": s,
                "position": p_flange.tolist(),
                "quaternion": q_current.tolist(),
                "tilt_rad": current_tilt,
                "tilt_deg": math.degrees(current_tilt),
            })

        return waypoints

    def generate_return_waypoints(self, waypoints: List[Dict]) -> List[Dict]:
        """Reverses the pouring waypoints to smoothly return the kettle upright."""
        reversed_wps = []
        n = len(waypoints)
        for i, wp in enumerate(reversed(waypoints)):
            reversed_wps.append({
                "step": i,
                "fraction": float(i) / max(1, n - 1),
                "position": wp["position"],
                "quaternion": wp["quaternion"],
                "tilt_rad": wp["tilt_rad"],
                "tilt_deg": wp["tilt_deg"],
            })
        return reversed_wps


# Standalone self-test
if __name__ == "__main__":
    model = KettlePouringModel()
    print("=== Testing KettlePouringModel ===")
    test_weights = [700.0, 820.0, 950.0, 1120.0, 1400.0]
    for w in test_weights:
        prof = model.compute_tilt_profile(w, target_volume_ml=200.0)
        print(f"Gross {w:6.1f}g -> Tilt: {prof['max_tilt_deg']:4.1f} deg ({prof['max_tilt_rad']:.3f} rad), "
              f"Duration: {prof['tilt_duration_s']}s, Hold: {prof['hold_time_s']}s, "
              f"Insufficient: {prof['insufficient_liquid']}")

    print("\n=== Testing Spout TCP Waypoint Generation ===")
    start_pos = np.array([-0.320, 0.182, 0.250])
    # Neutral downward/forward orientation quaternion: identity or slight tilt
    start_quat = np.array([0.0, 0.0, 0.0, 1.0])
    prof = model.compute_tilt_profile(1120.0)
    wps = model.generate_spout_rotation_waypoints(start_pos, start_quat, prof["max_tilt_rad"], num_steps=5)

    spout_init = model.compute_spout_world_position(start_pos, start_quat)
    print(f"Stationary Spout World Pos: {spout_init}")
    for wp in wps:
        p_flange = np.array(wp["position"])
        q_flange = np.array(wp["quaternion"])
        p_spout = model.compute_spout_world_position(p_flange, q_flange)
        error = np.linalg.norm(p_spout - spout_init)
        print(f"Step {wp['step']} (Tilt {wp['tilt_deg']:4.1f}°): Flange Z={p_flange[2]:.4f}m, "
              f"Spout Error={error*1000:.4f} mm")
