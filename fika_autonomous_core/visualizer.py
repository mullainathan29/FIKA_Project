"""
FIKA Autonomous Workcell - Interactive 3D Visualizer

Features:
- Full 3D PyBullet GUI rendering of dual-robot workcell and dynamic objects.
- Real-time TCP coordinate frame markers (RGB axes) for:
  * UR10 / UR10e Tool0
  * Gripper TCPs
  * Kettle Spout Tip TCP
  * Cup Opening Center TCP
- Live clearance distance & collision status display.
- Interactive step-by-step or continuous playback modes.
- Visual comparison between reference demonstration waypoints and autonomous paths.
"""

import math
import time
from typing import Dict, List, Optional, Tuple
import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation as R

from fika_autonomous_core.config import (
    CUP_OPENING_OFFSET,
    DEMO_POSES_UR10,
    DEMO_POSES_UR10E,
    KETTLE_SPOUT_OFFSET,
    TOOL0_TO_GRIPPER_TCP,
)
from fika_autonomous_core.coordinator import DualArmTaskCoordinator
from fika_autonomous_core.scene import UnifiedPlanningScene


class WorkcellVisualizer:
    """Interactive 3D visualization and playback controller."""

    def __init__(self, scene: UnifiedPlanningScene):
        self.scene = scene
        self.client_id = scene.client_id
        self.debug_items: List[int] = []

    def draw_coordinate_frame(self, pos: np.ndarray, orn: np.ndarray, length: float = 0.08, life_time: float = 0.0):
        """Draws an RGB Cartesian coordinate frame triad at (pos, orn)."""
        r = R.from_quat(orn)
        x_axis = pos + r.apply([length, 0, 0])
        y_axis = pos + r.apply([0, length, 0])
        z_axis = pos + r.apply([0, 0, length])

        x_id = p.addUserDebugLine(pos.tolist(), x_axis.tolist(), [1, 0, 0], lineWidth=3, lifeTime=life_time, physicsClientId=self.client_id)
        y_id = p.addUserDebugLine(pos.tolist(), y_axis.tolist(), [0, 1, 0], lineWidth=3, lifeTime=life_time, physicsClientId=self.client_id)
        z_id = p.addUserDebugLine(pos.tolist(), z_axis.tolist(), [0, 0, 1], lineWidth=3, lifeTime=life_time, physicsClientId=self.client_id)

        self.debug_items.extend([x_id, y_id, z_id])

    def draw_tcp_markers(self):
        """Draws live TCP markers for both robots, the kettle spout, and cup opening."""
        self.clear_debug_items()

        # 1. UR10 Tool0 & Gripper TCP
        pos_10, orn_10 = self.scene.get_tool0_pose("ur10")
        self.draw_coordinate_frame(pos_10, orn_10, length=0.06)

        # 2. UR10e Tool0
        pos_10e, orn_10e = self.scene.get_tool0_pose("ur10e")
        self.draw_coordinate_frame(pos_10e, orn_10e, length=0.06)

        # 3. Kettle Spout TCP
        spout_pos, spout_orn = self.scene.get_spout_tcp_pose()
        self.draw_coordinate_frame(spout_pos, spout_orn, length=0.08)

        # 4. Cup Opening TCP
        cup_pos, cup_orn = self.scene.get_cup_opening_pose(cup_id=1)
        self.draw_coordinate_frame(cup_pos, cup_orn, length=0.06)

    def draw_demonstration_ghost_points(self, demo_waypoints: List[Dict]):
        """Visualizes demonstrated reference positions as distinct small markers."""
        for i, wp in enumerate(demo_waypoints):
            # If waypoint has cartesian
            c10 = wp.get("ur10", {}).get("cartesian", {})
            if c10 and "position" in c10:
                p_ur10 = [c10["position"]["x"], c10["position"]["y"], c10["position"]["z"]]
                pt_id = p.addUserDebugText(f"D{i}", p_ur10, textColorRGB=[0.3, 0.7, 1.0], textSize=0.8, lifeTime=0, physicsClientId=self.client_id)
                self.debug_items.append(pt_id)

    def display_status_banner(self, task_id: int, desc: str, clearance_mm: float, state: str):
        """Displays overlay text banner in PyBullet 3D view."""
        text = f"Task [{task_id:02d}/20]: {desc}\nState: {state} | Min Clearance: {clearance_mm:.1f} mm"
        color = [0.1, 0.9, 0.2] if clearance_mm >= 10.0 else [1.0, 0.3, 0.1]
        text_id = p.addUserDebugText(
            text,
            textPosition=[-0.8, -0.6, 1.1],
            textColorRGB=color,
            textSize=1.3,
            lifeTime=0.1,
            physicsClientId=self.client_id
        )
        self.debug_items.append(text_id)

    def clear_debug_items(self):
        """Removes all transient debug markers."""
        for item in self.debug_items:
            try:
                p.removeUserDebugItem(item, physicsClientId=self.client_id)
            except Exception:
                pass
        self.debug_items.clear()
