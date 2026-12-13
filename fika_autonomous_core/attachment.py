"""
FIKA Autonomous Workcell - Dynamic Object Attachment & Contact Manager

Features:
- Maintains rigid SE(3) transforms between robot end-effectors and grasped objects.
- Whitelists only explicitly intended contact pairs during grasp and placement.
- Restores detached objects to the environment with exact resting poses.
- Supports concurrent attached objects (e.g. Kettle on UR10e and Cup on UR10).
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple
import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation as R

from fika_autonomous_core.scene import UnifiedPlanningScene


@dataclass
class AttachedObjectRecord:
    object_name: str
    robot_name: str
    tool_link: int
    obj_id: int
    local_pos: Tuple[float, float, float]
    local_orn: Tuple[float, float, float, float]
    allowed_contacts: Set[Tuple[int, int]]


class ObjectAttachmentManager:
    """Manages dynamic grasping, rigid transform maintenance, and contact whitelisting."""

    def __init__(self, scene: UnifiedPlanningScene):
        self.scene = scene
        self.client_id = scene.client_id
        self.attached_records: Dict[str, AttachedObjectRecord] = {}

    def attach(self, robot_name: str, object_name: str) -> AttachedObjectRecord:
        """
        Attaches the object to the robot tool0 frame.
        Computes the relative transform T_tool_obj so the object follows the tool rigid body.
        Adds intended contact pairs to the local collision whitelist.
        """
        if object_name not in self.scene.objects:
            raise ValueError(f"Object '{object_name}' not found in planning scene.")

        obj_id = self.scene.objects[object_name]
        tool_link = self.scene.ur10_tool0_id if robot_name == "ur10" else self.scene.ur10e_tool0_id

        # World poses
        tool_pos, tool_orn = p.getLinkState(self.scene.robot_id, tool_link, computeForwardKinematics=True, physicsClientId=self.client_id)[:2]
        obj_pos, obj_orn = p.getBasePositionAndOrientation(obj_id, physicsClientId=self.client_id)

        # Invert tool transform to get relative transform
        inv_tool_pos, inv_tool_orn = p.invertTransform(tool_pos, tool_orn)
        local_pos, local_orn = p.multiplyTransforms(inv_tool_pos, inv_tool_orn, obj_pos, obj_orn)

        # Whitelist contacts between this object and gripper finger links
        gripper_links = self.scene.ur10_gripper_links if robot_name == "ur10" else self.scene.ur10e_gripper_links
        allowed = set()
        for g_link in gripper_links:
            allowed.add((obj_id, g_link))

        record = AttachedObjectRecord(
            object_name=object_name,
            robot_name=robot_name,
            tool_link=tool_link,
            obj_id=obj_id,
            local_pos=local_pos,
            local_orn=local_orn,
            allowed_contacts=allowed,
        )

        self.attached_records[object_name] = record
        # Synchronize with scene attached objects dict
        self.scene.attached_objects[object_name] = {
            "robot": robot_name,
            "tool_link": tool_link,
            "obj_id": obj_id,
            "local_pos": local_pos,
            "local_orn": local_orn,
        }
        return record

    def detach(self, object_name: str, final_world_pose: Optional[Tuple[np.ndarray, np.ndarray]] = None):
        """
        Detaches the object from the robot tool frame.
        Sets its resting world pose and returns it to the static/independent planning scene.
        """
        if object_name in self.attached_records:
            record = self.attached_records[object_name]
            if final_world_pose is not None:
                pos, orn = final_world_pose
                p.resetBasePositionAndOrientation(
                    record.obj_id, pos.tolist(), orn.tolist(), physicsClientId=self.client_id
                )
            del self.attached_records[object_name]
            if object_name in self.scene.attached_objects:
                del self.scene.attached_objects[object_name]

    def sync(self):
        """Forces immediate forward synchronization of all attached objects."""
        self.scene._sync_attached_objects()

    def is_attached(self, object_name: str) -> bool:
        """Checks if an object is currently attached to any robot."""
        return object_name in self.attached_records
