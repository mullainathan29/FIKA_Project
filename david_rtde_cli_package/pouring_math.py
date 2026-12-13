"""
Pouring angle calculation for FIKA UR10e PolyScope RTDE Evaluation.
Uses LOOKUP_TABLE_V2 (36-point calibration) + mid-fill and high-fill anchors.
"""

import math
from typing import List, Tuple

KETTLE_EMPTY_WEIGHT_G = 629.0
LIQUID_DENSITY = 1.0  # g/ml
MIN_RESIDUAL_VOLUME_ML = 50.0
ANGLE_OFFSET_DEG = -1.8  # Calibrated 03.12.2026: negative = deeper tilt in PolyScope
OVERSHOOT_COMPENSATION_ML = 0.0

HIGH_FILL_BACKOFF_ANCHORS: List[Tuple[float, float]] = [
    (850.0, 0.00),
    (920.0, 0.40),
    (965.0, 1.10),
    (1000.0, 1.50),
]

MID_FILL_CORR_ANCHORS: List[Tuple[float, float]] = [
    (180.0, -5.10),
    (285.0, -4.20),
    (405.0, -3.00),
    (540.0, -3.00),
    (665.0, -2.60),
    (730.0, -0.35),
    (800.0, 0.00),
]

LOOKUP_TABLE = {
    1000: 44.68, 975: 48.01, 950: 50.95, 925: 52.29, 900: 53.63,
    875: 54.97, 850: 56.30, 825: 57.20, 800: 57.93, 775: 58.66,
    750: 59.39, 725: 60.12, 700: 60.84, 675: 61.57, 650: 62.30,
    625: 63.40, 600: 64.90, 575: 66.41, 550: 67.91, 525: 69.41,
    500: 70.91, 475: 72.42, 450: 73.92, 425: 75.42, 400: 76.92,
    375: 78.43, 350: 79.93, 325: 81.58, 300: 83.39, 275: 85.20,
    250: 87.00, 225: 88.81, 200: 90.62, 175: 92.43, 150: 94.71,
    125: 97.07, 100: 99.44, 75: 101.80, 50: 104.16,
}


def calculate_pouring_angle(volume_ml: float) -> float:
    volumes = sorted(LOOKUP_TABLE)
    if not volumes[0] <= volume_ml <= volumes[-1]:
        raise ValueError(f"Volume {volume_ml:.1f} ml outside lookup table range [{volumes[0]}, {volumes[-1]}].")
    for v1, v2 in zip(volumes[:-1], volumes[1:]):
        if v1 <= volume_ml <= v2:
            a1 = LOOKUP_TABLE[v1]
            a2 = LOOKUP_TABLE[v2]
            return -(a1 + (volume_ml - v1) / (v2 - v1) * (a2 - a1))
    raise ValueError("Failed to interpolate pouring angle.")


def _interp_anchors(x: float, anchors: List[Tuple[float, float]]) -> float:
    if x <= anchors[0][0]:
        return anchors[0][1]
    if x >= anchors[-1][0]:
        return anchors[-1][1]
    for (x1, y1), (x2, y2) in zip(anchors[:-1], anchors[1:]):
        if x1 <= x <= x2:
            return y1 + (x - x1) / (x2 - x1) * (y2 - y1)
    return 0.0


def compute_pour_params(
    gross_weight_g: float,
    target_volume_ml: float,
    empty_kettle_g: float = KETTLE_EMPTY_WEIGHT_G,
    angle_offset_deg: float = ANGLE_OFFSET_DEG,
    overshoot_comp_ml: float = OVERSHOOT_COMPENSATION_ML,
) -> float:
    """Returns PolyScope negative Y-axis pouring angle in degrees."""
    if not math.isfinite(gross_weight_g):
        raise ValueError("Invalid weight measurement.")
    net_weight_g = gross_weight_g - empty_kettle_g
    if net_weight_g < 0:
        raise ValueError(f"Weight {gross_weight_g:.1f} g is below empty kettle weight ({empty_kettle_g:.1f} g).")
    volume_ml = net_weight_g / LIQUID_DENSITY
    if volume_ml > max(LOOKUP_TABLE):
        raise ValueError(f"Volume {volume_ml:.1f} ml exceeds calibrated range.")
    if volume_ml < target_volume_ml + MIN_RESIDUAL_VOLUME_ML:
        raise ValueError(
            f"Not enough liquid: available={volume_ml:.1f} ml, required={target_volume_ml + MIN_RESIDUAL_VOLUME_ML:.1f} ml"
        )
    effective_target_ml = max(0.0, target_volume_ml - overshoot_comp_ml)
    target_remaining_ml = volume_ml - effective_target_ml
    high_fill_backoff_deg = _interp_anchors(volume_ml, HIGH_FILL_BACKOFF_ANCHORS)
    mid_fill_corr_deg = _interp_anchors(target_remaining_ml, MID_FILL_CORR_ANCHORS)
    return calculate_pouring_angle(target_remaining_ml) + angle_offset_deg + high_fill_backoff_deg + mid_fill_corr_deg
