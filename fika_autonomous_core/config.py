"""
FIKA Autonomous Dual-Arm Coffee Serving System - Central Configuration

Defines coordinate frames, station locations, TCP offsets, joint limits,
collision clearance margins, and task parameters.
"""

import math
from pathlib import Path
from typing import Dict, List, Tuple
import numpy as np

# Project root paths
CORE_DIR = Path(__file__).resolve().parent
PROJECT_DIR = CORE_DIR.parent
WORKSPACE_DIR = PROJECT_DIR / "fika_ws"
URDF_PATH = WORKSPACE_DIR / "src/workcell_urdf/urdf/workcell_urdf.urdf"
RECORDED_CSV_PATH = PROJECT_DIR / "fika_recorded_waypoints.csv"
RECORDED_JSON_PATH = PROJECT_DIR / "fika_recorded_waypoints.json"
TASK_FRAMES_YAML_PATH = CORE_DIR / "config/task_frames.yaml"
SIMULATION_CONFIG_PATH = CORE_DIR / "config/simulation_config.yaml"

# Package mesh resolution paths
PACKAGE_DIRS = {
    "package://ur_description": str(WORKSPACE_DIR / "install/ur_description/share/ur_description"),
    "package://robotiq_description": str(WORKSPACE_DIR / "install/robotiq_description/share/robotiq_description"),
    "package://workcell_urdf": str(WORKSPACE_DIR / "src/workcell_urdf"),
}

# Robot Joint Names
UR10_JOINTS = [
    "ur10_shoulder_pan_joint",
    "ur10_shoulder_lift_joint",
    "ur10_elbow_joint",
    "ur10_wrist_1_joint",
    "ur10_wrist_2_joint",
    "ur10_wrist_3_joint",
]

UR10E_JOINTS = [
    "ur10e_shoulder_pan_joint",
    "ur10e_shoulder_lift_joint",
    "ur10e_elbow_joint",
    "ur10e_wrist_1_joint",
    "ur10e_wrist_2_joint",
    "ur10e_wrist_3_joint",
]

# Joint limits [min, max] in radians
JOINT_LIMITS_UR10 = {
    "ur10_shoulder_pan_joint": [-2 * math.pi, 2 * math.pi],
    "ur10_shoulder_lift_joint": [-2 * math.pi, 2 * math.pi],
    "ur10_elbow_joint": [-2 * math.pi, 2 * math.pi],
    "ur10_wrist_1_joint": [-2 * math.pi, 2 * math.pi],
    "ur10_wrist_2_joint": [-2 * math.pi, 2 * math.pi],
    "ur10_wrist_3_joint": [-2 * math.pi, 2 * math.pi],
}

JOINT_LIMITS_UR10E = {
    "ur10e_shoulder_pan_joint": [-2 * math.pi, 2 * math.pi],
    "ur10e_shoulder_lift_joint": [-2 * math.pi, 2 * math.pi],
    "ur10e_elbow_joint": [-2 * math.pi, 2 * math.pi],
    "ur10e_wrist_1_joint": [-2 * math.pi, 2 * math.pi],
    "ur10e_wrist_2_joint": [-2 * math.pi, 2 * math.pi],
    "ur10e_wrist_3_joint": [-2 * math.pi, 2 * math.pi],
}

# Velocity and Acceleration Limits (conservative safety defaults)
VELOCITY_LIMITS_UR10 = [2.0, 2.0, 2.0, 3.14, 3.14, 3.14]   # rad/s
ACCELERATION_LIMITS_UR10 = [3.0, 3.0, 3.0, 5.0, 5.0, 5.0]  # rad/s^2

VELOCITY_LIMITS_UR10E = [2.0, 2.0, 2.0, 3.14, 3.14, 3.14]  # rad/s
ACCELERATION_LIMITS_UR10E = [3.0, 3.0, 3.0, 5.0, 5.0, 5.0] # rad/s^2

# TCP and Dimensions
TOOL0_TO_GRIPPER_TCP = np.array([0.0, 0.0, 0.145])  # meters along +Z
KETTLE_RADIUS = 0.069    # meters (138 mm base diameter)
KETTLE_HEIGHT = 0.208    # meters (208 mm total height, 20.54 - 21 cm)
KETTLE_WIDTH_WITH_HANDLE = 0.185 # meters (185 mm total width with handle)
KETTLE_MASS = 0.620      # kg (measured empty kettle raw tare weight: 620.0 g)
KETTLE_EMPTY_MASS_G = 620.0 # grams (calibrated empty kettle tare from ESP32 scale)
KETTLE_FULL_MASS_G = 1120.0 # grams (nominal gross weight with 500 ml coffee)
KETTLE_SPOUT_OFFSET = np.array([0.073, 0.0, 0.186]) # meters from kettle base origin (spout tip)

# Grasp offset of kettle base origin in UR10e tool0 frame
KETTLE_IN_TOOL0_POS = np.array([-0.09437, -0.11784, 0.18282])
KETTLE_IN_TOOL0_QUAT = np.array([-0.02869, -0.69920, -0.71433, 0.00519])

# Exact Kettle Spout Tip TCP offset in UR10e tool0 frame (measured on UR10e Teach Pendant: Kettle_Tip_TCP):
# Position: X=-176.75 mm, Y=40.26 mm, Z=174.11 mm
# Orientation (Rotation Vector [rad]): RX=-1.2163, RY=-1.1851, RZ=1.3631
KETTLE_SPOUT_TIP_IN_TOOL0 = np.array([-0.17675, 0.04026, 0.17411])
KETTLE_SPOUT_TIP_ROTVEC = np.array([-1.2163, -1.1851, 1.3631])

CUP_RADIUS = 0.040       # meters (80 mm top diameter)
CUP_RADIUS_BASE = 0.028  # meters (56 mm bottom diameter)
CUP_HEIGHT = 0.093       # meters (93 mm height)
CUP_MASS = 0.10         # kg
CUP_OPENING_OFFSET = np.array([0.0, 0.0, 0.093])    # meters from cup base

# Grasp offset of cup base origin in UR10 tool0 frame
# Cup center (mid-height) is centered at TCP [0, 0, 0.13165] exactly between Robotiq finger pads
CUP_IN_TOOL0_POS = np.array([0.0465, 0.0, 0.13165])
CUP_IN_TOOL0_QUAT = np.array([0.0, 0.70710678, 0.0, -0.70710678])

# Specific Approach, Grip, and Lift Configurations per Cup Slot in Dispenser
# Slot 1 uses recorded multi-step approach (ur10_approach1 -> ur10_approach2 -> ur10_approah3 -> ur10_grip_pose)
# Slots 2 & 3 use top-down descent centered over the cup slot after prior cup clearance
CUP_SLOT_TRAJECTORIES = {
    1: {
        "pre_approach": [-1.49618, -1.82391, -1.33153, -3.09785, 1.56832, 4.68744],
        "approach_mid": [-1.49617, -2.19655, -1.72260, -2.32797, 1.56853, 4.68848],
        "approach":     [-1.49077, -2.27393, -1.57856, -2.38816, 2.90747, 4.69414],
        "grip":         [-1.35099, -2.25828, -1.60392, -2.34265, 2.89663, 4.72919],
        "lift":         [-1.35126, -2.15957, -1.56345, -2.48258, 2.89732, 4.72859],
        "retreat":      [-1.46951, -2.32495, -1.47361, -2.43083, 2.77822, 4.70411],
    },
    2: {
        "pre_approach": [-1.2721, -2.1561, -1.5268, -2.4846, 2.9761, 4.7669],
        "approach":     [-1.2721, -2.1561, -1.5268, -2.4846, 2.9761, 4.7669],
        "grip":         [-1.2719, -2.2763, -1.5814, -2.3095, 2.9752, 4.7671],
        "lift":         [-1.2721, -2.1561, -1.5268, -2.4846, 2.9761, 4.7669],
    },
    3: {
        "pre_approach": [-1.1377, -2.1262, -1.6120, -1.9856, 3.1060, 5.2110],
        "approach":     [-1.1377, -2.1262, -1.6120, -1.9856, 3.1060, 5.2110],
        "grip":         [-1.1375, -2.2565, -1.6588, -1.8166, 3.1052, 5.2030],
        "lift":         [-1.1377, -2.1262, -1.6120, -1.9856, 3.1060, 5.2110],
    },
}

# Station Coordinates (workcell_link frame)
STATIONS = {
    "kettle_pickup": np.array([-0.430003197767343, 0.181999999999977, 0.046000697857987]),
    "scale_plate": np.array([-0.430003197767343, 0.181999999999977, 0.0210000000000001]),
    "cup_dispenser": {
        1: np.array([-0.210003197767343, 0.0619999999999779, 0.0210000000000001]),
        2: np.array([-0.210003197767343, 0.181999999999978, 0.0210000000000001]),
        3: np.array([-0.210003197767343, 0.301999999999978, 0.0210000000000001]),
    },
    "serving": {
        1: np.array([-0.1692, 0.0209, 0.1066]),
        2: np.array([-0.700, -0.450, 0.021]),
        3: np.array([-0.700, -0.750, 0.101]),
    },
}

# Canonical Robot Joint Configurations from Reference Demonstration
DEMO_POSES_UR10 = {
    "home": [0.0, -1.57076, 0.0, -1.57081, 0.0, 0.0],
    "safe_pose": [-1.49676, -0.68725, -1.93642, -3.11486, 1.56829, 4.68738],
    "cup_pre_approach": [-1.49618, -1.82391, -1.33153, -3.09785, 1.56832, 4.68744],
    "cup_approach_mid": [-1.49617, -2.19655, -1.72260, -2.32797, 1.56853, 4.68848],
    "cup_approach": [-1.49077, -2.27393, -1.57856, -2.38816, 2.90747, 4.69414],
    "cup_grip": [-1.35099, -2.25828, -1.60392, -2.34265, 2.89663, 4.72919],
    "cup_lift": [-1.35126, -2.15957, -1.56345, -2.48258, 2.89732, 4.72859],
    "cup_pour_approach": [-1.47700, -2.23869, -1.42338, -2.56862, 2.77149, 4.70316],
    "cup_safe_pour": [-1.47829, -2.23462, -1.43050, -2.56420, 1.50781, 4.70443],
    "cup_pour": [-1.56495, -2.01417, -1.77358, -2.38101, 1.23844, 4.70412],
    "cup_serve_approach": [-1.47697, -2.23875, -1.42323, -2.56873, 2.77153, 4.70311],
    "cup_safe_serving": [-1.35130, -2.15950, -1.56352, -2.48245, 2.89740, 4.72869],
    "cup_served": [-1.35097, -2.25830, -1.60398, -2.34265, 2.89662, 4.72918],
    "safe_return": [-1.46951, -2.32495, -1.47361, -2.43083, 2.77822, 4.70411],
    "new_home": [-1.49673, -1.52753, -1.58836, -1.57028, 1.56807, 4.75527],
}

DEMO_POSES_UR10E = {
    "home": [-1.57075, -1.57086, -1.57082, -1.57079, 1.57081, -1e-05],
    "safe_pickup_approach": [-2.08584, -2.02370, -2.18497, -2.02890, -0.46717, -0.00709],
    "kettle_grip": [-2.29006, -2.21164, -1.75572, -2.30087, -0.40541, -0.11853],
    "kettle_lift": [-2.28422, -2.12505, -1.72207, -2.42082, -0.39958, -0.11874],
    "pouring_pose": [-1.17965, -1.74758, -2.36196, -2.09346, 0.20118, -0.12108],
    "pouring_tilted": [-1.18100, -1.71419, -2.32444, -2.23090, 0.19415, 0.11768],
    "kettle_drop_safe": [-2.28424, -2.12510, -1.72209, -2.42081, -0.39957, -0.11879],
    "kettle_drop": [-2.29114, -2.19961, -1.76945, -2.29913, -0.40648, -0.11850],
    "retreat_before_home": [-1.55430, -1.88375, -2.45695, -1.95119, 0.40030, 0.02226],
}

# Gripper Values (knuckle joint position in radians, Dec 1 recording)
GRIPPER_OPEN = 0.0094
GRIPPER_APPROACH_KETTLE = 0.4518
GRIPPER_CLOSE_KETTLE = 0.6055
GRIPPER_RELEASE_KETTLE = 0.3890
GRIPPER_CLOSE_CUP = 0.1757

# Collision Clearance Margins (meters)
DEFAULT_CLEARANCE_MARGIN = 0.020    # 20 mm strictly enforced safe clearance margin
POUR_CLEARANCE_MARGIN = 0.020       # 20 mm inter-robot clearance maintained during pouring
CONTACT_TOLERANCE = 0.005           # 5 mm tolerance for grasping/release contact
