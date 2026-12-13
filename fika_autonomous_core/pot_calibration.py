"""
FIKA Autonomous Workcell - Coffee Pot Calibration Model & Interpolator

Implements exact 36-point calibration lookup and interpolation from
UR10e_Coffee_Pot_Measurements.pdf:
- Poured mass [g] (0g to 945g) mapped to UR10e rotation vector [RX, RY, RZ] (rad & deg).
- Monotonic PCHIP interpolation preserving empirical curvature without overshoot.
- Computes intrinsic relative rotation in the tool/pouring frame.
- Tracks cumulative poured mass across multi-cup batches.
"""

import math
from typing import Dict, List, Tuple
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation as R

# 36 experimental calibration points from UR10e_Coffee_Pot_Measurements.pdf
COFFEE_POT_CALIBRATION_TABLE = [
    # (mass_g, rx_rad, ry_rad, rz_rad, rx_deg, ry_deg, rz_deg)
    (0.0,   0.119, 3.602, 0.054,  6.82, 206.38, 3.09),
    (4.0,   0.117, 3.573, 0.055,  6.70, 204.72, 3.15),
    (8.0,   0.117, 3.568, 0.055,  6.70, 204.43, 3.15),
    (13.0,  0.115, 3.552, 0.056,  6.59, 203.51, 3.21),
    (49.0,  0.114, 3.525, 0.057,  6.53, 201.97, 3.27),
    (80.0,  0.111, 3.477, 0.059,  6.36, 199.22, 3.38),
    (110.0, 0.108, 3.442, 0.060,  6.19, 197.21, 3.44),
    (138.0, 0.105, 3.410, 0.061,  6.02, 195.38, 3.50),
    (190.0, 0.103, 3.361, 0.060,  5.90, 192.57, 3.44),
    (214.0, 0.101, 3.341, 0.063,  5.79, 191.43, 3.61),
    (240.0, 0.099, 3.313, 0.064,  5.67, 189.82, 3.67),
    (269.0, 0.097, 3.287, 0.064,  5.56, 188.33, 3.67),
    (310.0, 0.095, 3.246, 0.065,  5.44, 185.98, 3.72),
    (330.0, 0.093, 3.228, 0.066,  5.33, 184.95, 3.78),
    (356.0, 0.092, 3.201, 0.066,  5.27, 183.40, 3.78),
    (390.0, 0.090, 3.167, 0.067,  5.16, 181.46, 3.84),
    (412.0, 0.088, 3.142, 0.068,  5.04, 180.02, 3.90),
    (444.0, 0.086, 3.109, 0.068,  4.93, 178.13, 3.90),
    (471.0, 0.084, 3.079, 0.069,  4.81, 176.41, 3.95),
    (495.0, 0.083, 3.052, 0.070,  4.76, 174.87, 4.01),
    (516.0, 0.081, 3.029, 0.070,  4.64, 173.55, 4.01),
    (543.0, 0.079, 2.998, 0.071,  4.53, 171.77, 4.07),
    (565.0, 0.078, 2.974, 0.071,  4.47, 170.40, 4.07),
    (596.0, 0.076, 2.939, 0.072,  4.35, 168.39, 4.13),
    (631.0, 0.073, 2.893, 0.073,  4.18, 165.76, 4.18),
    (650.0, 0.072, 2.869, 0.073,  4.13, 164.38, 4.18),
    (684.0, 0.070, 2.829, 0.074,  4.01, 162.09, 4.24),
    (711.0, 0.068, 2.794, 0.074,  3.90, 160.08, 4.24),
    (731.0, 0.066, 2.771, 0.074,  3.78, 158.77, 4.24),
    (750.0, 0.065, 2.738, 0.075,  3.72, 156.88, 4.30),
    (798.0, 0.059, 2.645, 0.076,  3.38, 151.55, 4.35),
    (824.0, 0.057, 2.590, 0.076,  3.27, 148.40, 4.35),
    (871.0, 0.052, 2.498, 0.077,  2.98, 143.12, 4.41),
    (912.0, 0.045, 2.365, 0.078,  2.58, 135.50, 4.47),
    (934.0, 0.038, 2.206, 0.079,  2.18, 126.39, 4.53),
    (945.0, 0.022, 1.863, 0.079,  1.26, 106.74, 4.53),
]


class CoffeePotCalibration:
    """Manages pouring calibration mapping between poured mass and rotation vector."""

    def __init__(self):
        data = np.array(COFFEE_POT_CALIBRATION_TABLE)
        self.masses = data[:, 0]
        self.rx_vals = data[:, 1]
        self.ry_vals = data[:, 2]
        self.rz_vals = data[:, 3]

        # Monotonic shape-preserving cubic interpolators
        self._pchip_rx = PchipInterpolator(self.masses, self.rx_vals)
        self._pchip_ry = PchipInterpolator(self.masses, self.ry_vals)
        self._pchip_rz = PchipInterpolator(self.masses, self.rz_vals)

        # Reference orientation at 0g poured (full pot, upright)
        self.r0_vec = np.array([self.rx_vals[0], self.ry_vals[0], self.rz_vals[0]])
        self.R0 = R.from_rotvec(self.r0_vec)

        # Track cumulative mass poured from this kettle batch
        self.cumulative_poured_g = 0.0

    def get_rotation_vector(self, poured_mass_g: float) -> np.ndarray:
        """
        Returns interpolated [RX, RY, RZ] rotation vector (rad) for given poured mass.
        Clamped to [0.0, 945.0] g.
        """
        m = np.clip(poured_mass_g, 0.0, 945.0)
        return np.array([
            float(self._pchip_rx(m)),
            float(self._pchip_ry(m)),
            float(self._pchip_rz(m)),
        ])

    def get_relative_rotation(self, poured_mass_g: float) -> R:
        """
        Computes the relative rotation R_rel in the tool/pouring frame that tilts
        the kettle from upright (0g) to the target poured mass.
        R_target = R0 * R_rel  =>  R_rel = R0^-1 * R_target
        """
        rotvec = self.get_rotation_vector(poured_mass_g)
        R_target = R.from_rotvec(rotvec)
        return self.R0.inv() * R_target

    def get_pour_parameters_for_dose(
        self,
        dose_ml: float,
        initial_poured_g: float = 0.0,
        base_onset_deg: float = 35.0,
    ) -> Dict[str, float]:
        """
        Calculates pouring parameters starting from 35 degrees on the Y-axis.
        
        Args:
            dose_ml: Volume to pour in ml (e.g. 90, 120, 180 ml)
            initial_poured_g: Mass already poured from the kettle prior to this dose.
            base_onset_deg: Onset tilt angle where pouring begins (default 35.0 deg).
            
        Returns:
            Dictionary with:
              - 'start_mass_g': initial poured mass
              - 'target_mass_g': final poured mass
              - 'dose_g': net mass poured
              - 'onset_deg': 35.0 deg
              - 'onset_rad': onset angle in radians
              - 'delta_tilt_deg': additional calibrated tilt for the dose
              - 'delta_tilt_rad': additional calibrated tilt in radians
              - 'total_tilt_deg': total peak tilt angle in degrees (onset + delta)
              - 'total_tilt_rad': total peak tilt angle in radians
              - 'rotvec_start': [RX, RY, RZ] at start
              - 'rotvec_target': [RX, RY, RZ] at peak pour
              - 'rel_rotvec_tool': relative rotation vector in tool frame
        """
        m_start = float(initial_poured_g)
        m_target = min(945.0, m_start + float(dose_ml))

        # In 36-point calibration table, column 2 is RY in radians (starts at 3.602 rad = 206.38 deg)
        ry_start_rad = float(self._pchip_ry(m_start))
        ry_target_rad = float(self._pchip_ry(m_target))
        delta_tilt_rad = abs(ry_start_rad - ry_target_rad)
        delta_tilt_deg = math.degrees(delta_tilt_rad)

        total_tilt_deg = base_onset_deg + delta_tilt_deg
        total_tilt_rad = math.radians(total_tilt_deg)

        r_start = self.get_rotation_vector(m_start)
        r_target = self.get_rotation_vector(m_target)
        r_rel = self.get_relative_rotation(m_target)
        rel_vec = r_rel.as_rotvec()

        return {
            "start_mass_g": m_start,
            "target_mass_g": m_target,
            "dose_g": float(dose_ml),
            "onset_deg": float(base_onset_deg),
            "onset_rad": math.radians(base_onset_deg),
            "delta_tilt_deg": delta_tilt_deg,
            "delta_tilt_rad": delta_tilt_rad,
            "total_tilt_deg": total_tilt_deg,
            "total_tilt_rad": total_tilt_rad,
            "rotvec_start": r_start.tolist(),
            "rotvec_target": r_target.tolist(),
            "rel_rotvec_tool": rel_vec.tolist(),
        }
