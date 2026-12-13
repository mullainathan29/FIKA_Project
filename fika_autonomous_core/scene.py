"""
FIKA Autonomous Workcell - Unified Planning Scene & Dynamic Object Environment

Features:
- Standalone PyBullet physics/collision engine (supports both GUI and DIRECT headless).
- Complete dual-arm workcell URDF loader with automated mesh resolution.
- Dynamic object tracking for Kettle, Scale, and Cups (independent rigid bodies).
- Dynamic object attachment: rigid tool0 grasping, detached world placement.
- Multi-body collision engine with customizable collision clearance margins.
- Intended grasp contact whitelisting to eliminate false positive grasp collisions.
"""

import math
import os
import re
import tempfile
from typing import Dict, List, Optional, Set, Tuple
import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation as R

from fika_autonomous_core.config import (
    CUP_HEIGHT,
    CUP_MASS,
    CUP_OPENING_OFFSET,
    CUP_RADIUS,
    DEFAULT_CLEARANCE_MARGIN,
    DEMO_POSES_UR10,
    DEMO_POSES_UR10E,
    GRIPPER_CLOSE_CUP,
    GRIPPER_CLOSE_KETTLE,
    GRIPPER_OPEN,
    KETTLE_HEIGHT,
    KETTLE_MASS,
    KETTLE_RADIUS,
    KETTLE_SPOUT_OFFSET,
    PACKAGE_DIRS,
    POUR_CLEARANCE_MARGIN,
    STATIONS,
    TOOL0_TO_GRIPPER_TCP,
    UR10_JOINTS,
    UR10E_JOINTS,
    URDF_PATH,
    WORKSPACE_DIR,
)


class UnifiedPlanningScene:
    """Unified Planning Scene and Kinematic/Collision Model for FIKA Dual-Arm System."""

    def __init__(self, gui: bool = False):
        self.gui = gui
        self.client_id = p.connect(p.GUI if gui else p.DIRECT)
        if gui:
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)
            p.resetDebugVisualizerCamera(
                cameraDistance=2.2,
                cameraYaw=45.0,
                cameraPitch=-30.0,
                cameraTargetPosition=[-0.5, -0.2, 0.4]
            )

        p.setGravity(0, 0, -9.81, physicsClientId=self.client_id)

        # Pre-process URDF to resolve package:// mesh paths
        self._temp_urdf = self._resolve_urdf_paths()
        self.robot_id = p.loadURDF(
            self._temp_urdf,
            useFixedBase=True,
            flags=p.URDF_USE_SELF_COLLISION,
            physicsClientId=self.client_id
        )

        # Map joint names and link names
        self.joint_name_to_id: Dict[str, int] = {}
        self.link_name_to_id: Dict[str, int] = {}
        self._init_joint_and_link_maps()

        # Identify key controllable joints
        self.ur10_arm_joint_ids = [self.joint_name_to_id[j] for j in UR10_JOINTS]
        self.ur10e_arm_joint_ids = [self.joint_name_to_id[j] for j in UR10E_JOINTS]
        self.ur10_tool0_id = self.link_name_to_id["ur10_tool0"]
        self.ur10e_tool0_id = self.link_name_to_id["ur10e_tool0"]

        # Gripper joints
        self.ur10_gripper_joint = self.joint_name_to_id.get("ur10_robotiq_85_left_knuckle_joint", 28)
        self.ur10e_gripper_joint = self.joint_name_to_id.get("ur10e_robotiq_85_left_knuckle_joint", 54)
        self.ur10_gripper_links = [i for name, i in self.link_name_to_id.items() if "ur10_robotiq" in name]
        self.ur10e_gripper_links = [i for name, i in self.link_name_to_id.items() if "ur10e_robotiq" in name]

        # In-tree objects to ignore in collision (they will be replaced by dynamic objects)
        self.in_tree_object_links = [
            self.link_name_to_id.get("kettle_link", -1),
            self.link_name_to_id.get("cup1_link", -1),
            self.link_name_to_id.get("cup2_link", -1),
            self.link_name_to_id.get("cup3_link", -1),
            self.link_name_to_id.get("camera_link", -1),
            self.link_name_to_id.get("scale_link", -1),
        ]

        # Spawn dynamic objects
        self.objects: Dict[str, int] = {}
        self.attached_objects: Dict[str, Dict] = {}  # obj_name -> {robot, tool_link, local_pos, local_orn}
        self.table_id: int = -1
        self.fixture_ids: List[Tuple[str, int]] = []
        self.spawn_dynamic_objects()

        # Build Allowed Collision Matrix (ACM) from SRDF and mechanical coupling rules
        self.acm_disabled_pairs: Set[Tuple[int, int]] = self._build_allowed_collision_matrix()

        # Robot links that are naturally rigidly mounted to or resting on the table
        w_id = self.link_name_to_id.get("workcell_link", 0)
        self.table_ignore_links: Set[int] = {
            w_id,
            self.link_name_to_id.get("ur10_base_link", -1),
            self.link_name_to_id.get("ur10e_base_link", -1),
            self.link_name_to_id.get("ur10_base_link_inertia", -1),
            self.link_name_to_id.get("ur10e_base_link_inertia", -1),
            self.link_name_to_id.get("ur10_link", -1),
            self.link_name_to_id.get("ur10e_link", -1),
            self.link_name_to_id.get("robot_a_mount", -1),
            self.link_name_to_id.get("robot_b_mount", -1),
            self.link_name_to_id.get("ur10e_mount_plate", -1),
            self.link_name_to_id.get("camera_link", -1),
            self.link_name_to_id.get("scale_link", -1),
            self.link_name_to_id.get("kettle_link", -1),
            self.link_name_to_id.get("cup1_link", -1),
            self.link_name_to_id.get("cup2_link", -1),
            self.link_name_to_id.get("cup3_link", -1),
        }

        # Initialize to home configurations
        self.reset_to_home()

    def _resolve_urdf_paths(self) -> str:
        """Substitutes ROS package:// URIs with absolute local paths and removes convex workcell hull."""
        content = URDF_PATH.read_text(encoding="utf-8")
        for pkg_uri, abs_path in PACKAGE_DIRS.items():
            content = content.replace(pkg_uri, abs_path)

        # Remove the workcell_collision mesh from workcell_link to avoid PyBullet artificial convex hull wrapping
        # The physical table surface is accurately represented by a tabletop collision box.
        content = re.sub(r'<collision name="workcell_collision">[\s\S]*?</collision>', '', content)

        with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as tf:
            tf.write(content)
            return tf.name

    def _init_joint_and_link_maps(self):
        """Indexes all joint and link names to PyBullet indices."""
        num_joints = p.getNumJoints(self.robot_id, physicsClientId=self.client_id)
        for i in range(num_joints):
            info = p.getJointInfo(self.robot_id, i, physicsClientId=self.client_id)
            jname = info[1].decode("utf-8")
            lname = info[12].decode("utf-8")
            self.joint_name_to_id[jname] = i
            self.link_name_to_id[lname] = i

    def _build_allowed_collision_matrix(self) -> Set[Tuple[int, int]]:
        """Finds parent-child and rigidly coupled link pairs that should not be collision-checked."""
        import xml.etree.ElementTree as ET

        disabled = set()
        num_joints = p.getNumJoints(self.robot_id, physicsClientId=self.client_id)

        # 1. Adjacent parent-child links in kinematic tree
        for i in range(num_joints):
            info = p.getJointInfo(self.robot_id, i, physicsClientId=self.client_id)
            parent_idx = info[16]
            if parent_idx >= -1:
                p1, p2 = min(i, parent_idx), max(i, parent_idx)
                disabled.add((p1, p2))
                p.setCollisionFilterPair(self.robot_id, self.robot_id, i, parent_idx, enableCollision=0,
                                         physicsClientId=self.client_id)

        # 2. Parse SRDF Allowed Collision Matrix (ACM)
        srdf_path = WORKSPACE_DIR / "src/workcell_urdf/config/workcell_urdf.srdf"
        if srdf_path.exists():
            tree = ET.parse(srdf_path)
            for el in tree.getroot().findall("disable_collisions"):
                l1 = el.get("link1")
                l2 = el.get("link2")
                id1 = self.link_name_to_id.get(l1)
                id2 = self.link_name_to_id.get(l2)
                if id1 is not None and id2 is not None:
                    p1, p2 = min(id1, id2), max(id1, id2)
                    disabled.add((p1, p2))
                    p.setCollisionFilterPair(self.robot_id, self.robot_id, id1, id2, enableCollision=0,
                                             physicsClientId=self.client_id)

        # 3. Disable collision on dummy in-tree object links
        for dummy_idx in self.in_tree_object_links:
            if dummy_idx >= 0:
                for i in range(-1, num_joints):
                    disabled.add((min(dummy_idx, i), max(dummy_idx, i)))
                    p.setCollisionFilterPair(self.robot_id, self.robot_id, dummy_idx, i, enableCollision=0,
                                             physicsClientId=self.client_id)

        # 4. Workcell table mesh convex hull filtering for base mount links
        workcell_id = self.link_name_to_id.get("workcell_link", 0)
        table_base_links = [
            "ur10_shoulder_link", "ur10_upper_arm_link", "ur10_base_link", "ur10_base_link_inertia",
            "ur10e_shoulder_link", "ur10e_upper_arm_link", "ur10e_base_link", "ur10e_base_link_inertia",
            "ur10e_mount_plate", "robot_a_mount", "robot_b_mount", "camera_link", "scale_link"
        ]
        for name in table_base_links:
            lid = self.link_name_to_id.get(name)
            if lid is not None:
                p1, p2 = min(workcell_id, lid), max(workcell_id, lid)
                disabled.add((p1, p2))
                p.setCollisionFilterPair(self.robot_id, self.robot_id, workcell_id, lid, enableCollision=0,
                                         physicsClientId=self.client_id)

        # 5. Robotiq 2F-85 internal mimic linkages & adapter coupling pairs
        for pref in ["ur10", "ur10e"]:
            robotiq_pairs = [
                (f"{pref}_robotiq_85_left_finger_tip_link", f"{pref}_robotiq_85_left_inner_knuckle_link"),
                (f"{pref}_robotiq_85_right_finger_tip_link", f"{pref}_robotiq_85_right_inner_knuckle_link"),
                (f"{pref}_robotiq_85_left_finger_tip_link", f"{pref}_robotiq_85_base_link"),
                (f"{pref}_robotiq_85_right_finger_tip_link", f"{pref}_robotiq_85_base_link"),
                (f"{pref}_robotiq_85_left_finger_link", f"{pref}_robotiq_85_base_link"),
                (f"{pref}_robotiq_85_right_finger_link", f"{pref}_robotiq_85_base_link"),
                (f"{pref}_ur_to_robotiq_link", f"{pref}_robotiq_85_base_link"),
                (f"{pref}_wrist_3_link", f"{pref}_ur_to_robotiq_link"),
                (f"{pref}_wrist_3_link", f"{pref}_robotiq_mount"),
                (f"{pref}_tool0", f"{pref}_robotiq_mount"),
                (f"{pref}_forearm_link", f"{pref}_wrist_2_link"),
                (f"{pref}_base_link_inertia", f"{pref}_upper_arm_link"),
            ]
            for p_a, p_b in robotiq_pairs:
                id_a = self.link_name_to_id.get(p_a)
                id_b = self.link_name_to_id.get(p_b)
                if id_a is not None and id_b is not None:
                    p1, p2 = min(id_a, id_b), max(id_a, id_b)
                    disabled.add((p1, p2))
                    p.setCollisionFilterPair(self.robot_id, self.robot_id, id_a, id_b, enableCollision=0,
                                             physicsClientId=self.client_id)

        return disabled

    def spawn_dynamic_objects(self):
        """Spawns Table, Kettle, and Cups as independent rigid bodies with physics/collision shapes."""
        # 0. Table Surface (height z=0.0, top surface of table)
        table_col = p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=[1.2, 0.9, 0.05],
            physicsClientId=self.client_id
        )
        table_vis = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[1.2, 0.9, 0.05],
            rgbaColor=[0.75, 0.78, 0.82, 0.6],
            physicsClientId=self.client_id
        )
        self.table_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=table_col,
            baseVisualShapeIndex=table_vis,
            basePosition=[-0.5, 0.0, -0.05],
            physicsClientId=self.client_id
        )

        # 0b. Raised Station Tray (z = 0..0.021) + Overhead Camera Mast & Boom from workcell CAD
        fixtures = [
            ("Raised Tray", [0.250, 0.259, 0.0105], [-0.3260, 0.1020, 0.0105]),
            ("Camera Post", [0.015, 0.015, 0.2500], [-0.0800, 0.1720, 0.2300]),
            ("Camera Boom", [0.160, 0.0235, 0.0185], [-0.2300, 0.1585, 0.4820]),
        ]
        for fname, half_ext, fpos in fixtures:
            f_col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_ext, physicsClientId=self.client_id)
            fid = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=f_col, basePosition=fpos, physicsClientId=self.client_id)
            self.fixture_ids.append((fname, fid))

        # 1. Kettle: Cylinder with visual orientation marker
        kettle_pos = STATIONS["kettle_pickup"] + np.array([0.0, 0.0, KETTLE_HEIGHT / 2.0])
        col_kettle = p.createCollisionShape(
            p.GEOM_CYLINDER,
            radius=KETTLE_RADIUS,
            height=KETTLE_HEIGHT,
            physicsClientId=self.client_id
        )
        vis_kettle = p.createVisualShape(
            p.GEOM_CYLINDER,
            radius=KETTLE_RADIUS,
            length=KETTLE_HEIGHT,
            rgbaColor=[0.85, 0.25, 0.20, 1.0],
            physicsClientId=self.client_id
        )
        self.objects["kettle"] = p.createMultiBody(
            baseMass=KETTLE_MASS,
            baseCollisionShapeIndex=col_kettle,
            baseVisualShapeIndex=vis_kettle,
            basePosition=kettle_pos.tolist(),
            baseOrientation=[0, 0, 0, 1],
            physicsClientId=self.client_id
        )

        # 2. Cups: Cylinder cups at dispenser stations
        for cup_id, pos in STATIONS["cup_dispenser"].items():
            c_pos = pos + np.array([0.0, 0.0, CUP_HEIGHT / 2.0])
            col_cup = p.createCollisionShape(
                p.GEOM_CYLINDER,
                radius=CUP_RADIUS,
                height=CUP_HEIGHT,
                physicsClientId=self.client_id
            )
            vis_cup = p.createVisualShape(
                p.GEOM_CYLINDER,
                radius=CUP_RADIUS,
                length=CUP_HEIGHT,
                rgbaColor=[0.20, 0.45, 0.85, 1.0],
                physicsClientId=self.client_id
            )
            self.objects[f"cup_{cup_id}"] = p.createMultiBody(
                baseMass=CUP_MASS,
                baseCollisionShapeIndex=col_cup,
                baseVisualShapeIndex=vis_cup,
                basePosition=c_pos.tolist(),
                baseOrientation=[0, 0, 0, 1],
                physicsClientId=self.client_id
            )

    def attach_object(self, robot_name: str, object_name: str):
        """
        Dynamically attaches an object (kettle or cup) to the specified robot tool frame.
        Computes the relative transform at the moment of grasp so the object maintains its relative pose.
        """
        if object_name not in self.objects:
            raise ValueError(f"Object {object_name} does not exist in scene.")

        obj_id = self.objects[object_name]
        tool_link = self.ur10_tool0_id if robot_name == "ur10" else self.ur10e_tool0_id

        # Get current tool pose in world frame
        tool_pos, tool_orn = p.getLinkState(self.robot_id, tool_link, physicsClientId=self.client_id)[:2]
        obj_pos, obj_orn = p.getBasePositionAndOrientation(obj_id, physicsClientId=self.client_id)

        # Compute relative transform: T_tool_obj = inv(T_world_tool) * T_world_obj
        inv_tool_pos, inv_tool_orn = p.invertTransform(tool_pos, tool_orn)
        local_pos, local_orn = p.multiplyTransforms(inv_tool_pos, inv_tool_orn, obj_pos, obj_orn)

        self.attached_objects[object_name] = {
            "robot": robot_name,
            "tool_link": tool_link,
            "obj_id": obj_id,
            "local_pos": local_pos,
            "local_orn": local_orn,
        }

    def detach_object(self, object_name: str, new_world_pose: Optional[Tuple[List[float], List[float]]] = None):
        """Detaches object from robot and updates its resting world coordinates."""
        if new_world_pose and object_name in self.objects:
            p.resetBasePositionAndOrientation(
                self.objects[object_name],
                new_world_pose[0],
                new_world_pose[1],
                physicsClientId=self.client_id,
            )
        if object_name in self.attached_objects:
            del self.attached_objects[object_name]

    def _sync_attached_objects(self):
        """Keeps attached object coordinates synchronized with tool link forward kinematics."""
        for name, data in self.attached_objects.items():
            tool_pos, tool_orn = p.getLinkState(self.robot_id, data["tool_link"], physicsClientId=self.client_id)[:2]
            world_pos, world_orn = p.multiplyTransforms(
                tool_pos, tool_orn, data["local_pos"], data["local_orn"]
            )
            p.resetBasePositionAndOrientation(
                data["obj_id"], world_pos, world_orn, physicsClientId=self.client_id
            )

    def set_robot_joints(self, robot_name: str, joint_positions: List[float]):
        """Sets arm joint angles and synchronizes forward kinematics and attached objects."""
        joint_ids = self.ur10_arm_joint_ids if robot_name == "ur10" else self.ur10e_arm_joint_ids
        for jid, q in zip(joint_ids, joint_positions):
            p.resetJointState(self.robot_id, jid, float(q), physicsClientId=self.client_id)
        self._sync_attached_objects()

    def set_both_robot_joints(self, ur10_q: List[float], ur10e_q: List[float]):
        """Sets both arms simultaneously."""
        for jid, q in zip(self.ur10_arm_joint_ids, ur10_q):
            p.resetJointState(self.robot_id, jid, float(q), physicsClientId=self.client_id)
        for jid, q in zip(self.ur10e_arm_joint_ids, ur10e_q):
            p.resetJointState(self.robot_id, jid, float(q), physicsClientId=self.client_id)
        self._sync_attached_objects()

    def set_gripper(self, robot_name: str, knuckle_pos: float):
        """Actuates the Robotiq 2F-85 gripper knuckle and mimic joints with correct kinematic signs."""
        k = float(knuckle_pos)
        if robot_name == "ur10":
            # UR10 Robotiq 2F-85 mimic joints
            p.resetJointState(self.robot_id, 28,  k, physicsClientId=self.client_id)  # left knuckle
            p.resetJointState(self.robot_id, 31, -k, physicsClientId=self.client_id)  # right knuckle (-1)
            p.resetJointState(self.robot_id, 34,  k, physicsClientId=self.client_id)  # left inner knuckle (+1)
            p.resetJointState(self.robot_id, 35, -k, physicsClientId=self.client_id)  # right inner knuckle (-1)
            p.resetJointState(self.robot_id, 30, -k, physicsClientId=self.client_id)  # left finger tip (-1)
            p.resetJointState(self.robot_id, 33,  k, physicsClientId=self.client_id)  # right finger tip (+1)
        else:
            # UR10e Robotiq 2F-85 mimic joints
            p.resetJointState(self.robot_id, 55,  k, physicsClientId=self.client_id)  # left knuckle
            p.resetJointState(self.robot_id, 58, -k, physicsClientId=self.client_id)  # right knuckle (-1)
            p.resetJointState(self.robot_id, 61,  k, physicsClientId=self.client_id)  # left inner knuckle (+1)
            p.resetJointState(self.robot_id, 62, -k, physicsClientId=self.client_id)  # right inner knuckle (-1)
            p.resetJointState(self.robot_id, 57, -k, physicsClientId=self.client_id)  # left finger tip (-1)
            p.resetJointState(self.robot_id, 60,  k, physicsClientId=self.client_id)  # right finger tip (+1)
        self._sync_attached_objects()

    def get_robot_joints(self, robot_name: str) -> List[float]:
        """Returns instantaneous joint positions for the given robot."""
        joint_ids = self.ur10_arm_joint_ids if robot_name == "ur10" else self.ur10e_arm_joint_ids
        return [p.getJointState(self.robot_id, jid, physicsClientId=self.client_id)[0] for jid in joint_ids]

    def get_tool0_pose(self, robot_name: str) -> Tuple[np.ndarray, np.ndarray]:
        """Returns (position [3], orientation quaternion [x,y,z,w]) of tool0."""
        link_id = self.ur10_tool0_id if robot_name == "ur10" else self.ur10e_tool0_id
        pos, orn = p.getLinkState(self.robot_id, link_id, computeForwardKinematics=True, physicsClientId=self.client_id)[:2]
        return np.array(pos), np.array(orn)

    def get_spout_tcp_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """Returns the world Cartesian pose of the Kettle Spout Tip TCP."""
        if "kettle" in self.attached_objects:
            kettle_pos, kettle_orn = p.getBasePositionAndOrientation(self.objects["kettle"], physicsClientId=self.client_id)
        else:
            kettle_pos, kettle_orn = p.getBasePositionAndOrientation(self.objects["kettle"], physicsClientId=self.client_id)

        # Spout offset rotated by kettle orientation (body origin sits at cylinder mid-height)
        r = R.from_quat(kettle_orn)
        spout_world_pos = np.array(kettle_pos) + r.apply(
            KETTLE_SPOUT_OFFSET - np.array([0.0, 0.0, KETTLE_HEIGHT / 2.0])
        )
        return spout_world_pos, np.array(kettle_orn)

    def get_cup_opening_pose(self, cup_id: int = 1) -> Tuple[np.ndarray, np.ndarray]:
        """Returns the world Cartesian pose of the Cup Opening Center."""
        c_name = f"cup_{cup_id}"
        cup_obj = self.objects.get(c_name, list(self.objects.values())[1])
        c_pos, c_orn = p.getBasePositionAndOrientation(cup_obj, physicsClientId=self.client_id)
        r = R.from_quat(c_orn)
        opening_world_pos = np.array(c_pos) + r.apply(CUP_OPENING_OFFSET)
        return opening_world_pos, np.array(c_orn)

    def check_collision(
        self,
        clearance_margin: float = DEFAULT_CLEARANCE_MARGIN,
        allow_contacts: Optional[List[Tuple[int, int]]] = None
    ) -> Tuple[bool, float, Optional[str]]:
        """
        Comprehensive collision query across:
        - Robot self-collisions.
        - Cross-arm collisions.
        - Robot-to-environment & table collisions.
        - Attached object collisions (Kettle / Cup vs Environment / other arm).
        - Kettle-to-Cup proximity clearance.

        Returns:
            is_collision_free (bool): True if min_clearance >= clearance_margin.
            min_clearance (float): Smallest separation distance (meters). Negative indicates penetration.
            report (str): Link/body names involved in closest proximity or penetration.
        """
        self._sync_attached_objects()
        min_dist = float("inf")
        closest_report = None
        whitelist = set(allow_contacts or [])

        # 1. Multi-body self-collision on robot workcell
        p.performCollisionDetection(physicsClientId=self.client_id)
        contact_pts = p.getClosestPoints(self.robot_id, self.robot_id, distance=clearance_margin + 0.05,
                                         physicsClientId=self.client_id)

        for pt in contact_pts:
            l1, l2 = pt[3], pt[4]
            if l1 == l2:
                continue
            pair = (min(l1, l2), max(l1, l2))
            if pair in self.acm_disabled_pairs or pair in whitelist:
                continue

            dist = pt[8]
            if dist < min_dist:
                min_dist = dist
                name1 = p.getJointInfo(self.robot_id, l1, physicsClientId=self.client_id)[12].decode() if l1 >= 0 else "base"
                name2 = p.getJointInfo(self.robot_id, l2, physicsClientId=self.client_id)[12].decode() if l2 >= 0 else "base"
                closest_report = f"Robot internal proximity: {name1} <-> {name2} (dist={dist*1000:.1f}mm)"

        # 2. Table surface & static CAD fixture (tray, camera post/boom) collision checking
        env_bodies = ([("Table", self.table_id)] if self.table_id >= 0 else []) + list(self.fixture_ids)
        for env_name, env_id in env_bodies:
            tbl_pts = p.getClosestPoints(self.robot_id, env_id, distance=clearance_margin + 0.05,
                                         physicsClientId=self.client_id)
            for pt in tbl_pts:
                r_link = pt[3]
                if r_link in self.table_ignore_links:
                    continue
                dist = pt[8]
                if dist < min_dist:
                    min_dist = dist
                    r_name = p.getJointInfo(self.robot_id, r_link, physicsClientId=self.client_id)[12].decode() if r_link >= 0 else "base"
                    closest_report = f"Robot link <-> {env_name}: {r_name} (dist={dist*1000:.1f}mm)"

        # 3. Attached objects vs robot, table, and other objects
        for obj_name, data in self.attached_objects.items():
            obj_id = data["obj_id"]
            robot_pts = p.getClosestPoints(obj_id, self.robot_id, distance=clearance_margin + 0.05,
                                           physicsClientId=self.client_id)
            for pt in robot_pts:
                r_link = pt[4]
                # Ignore dummy in-tree URDF placeholder objects
                if r_link in self.in_tree_object_links:
                    continue

                # Allow gripper fingers and mounting flanges holding this specific object
                allowed_holding_links = (
                    self.ur10_gripper_links + [
                        self.ur10_tool0_id,
                        self.link_name_to_id.get("ur10_ur_to_robotiq_link", -1),
                        self.link_name_to_id.get("ur10_robotiq_mount", -1),
                        self.link_name_to_id.get("ur10_robotiq_85_base_link", -1),
                    ]
                    if data["robot"] == "ur10"
                    else self.ur10e_gripper_links + [
                        self.ur10e_tool0_id,
                        self.link_name_to_id.get("ur10e_ur_to_robotiq_link", -1),
                        self.link_name_to_id.get("ur10e_robotiq_mount", -1),
                        self.link_name_to_id.get("ur10e_robotiq_85_base_link", -1),
                    ]
                )
                if r_link in allowed_holding_links:
                    continue

                dist = pt[8]
                if dist < min_dist:
                    min_dist = dist
                    r_name = p.getJointInfo(self.robot_id, r_link, physicsClientId=self.client_id)[12].decode() if r_link >= 0 else "base"
                    closest_report = f"Attached {obj_name} <-> {r_name} (dist={dist*1000:.1f}mm)"

            # Attached object vs table and workcell fixtures (tray, camera post/boom)
            env_bodies = ([("Table", self.table_id)] if self.table_id >= 0 else []) + list(self.fixture_ids)
            for env_name, env_id in env_bodies:
                if env_id >= 0 and (obj_id, env_id) not in whitelist:
                    env_obj_pts = p.getClosestPoints(obj_id, env_id, distance=clearance_margin + 0.05,
                                                     physicsClientId=self.client_id)
                    for pt in env_obj_pts:
                        dist = pt[8]
                        if dist < min_dist:
                            min_dist = dist
                            closest_report = f"Attached {obj_name} <-> {env_name} (dist={dist*1000:.1f}mm)"

            # Attached object vs other objects (e.g. Kettle vs Cup)
            for other_name, other_id in self.objects.items():
                if other_name == obj_name or (obj_id, other_id) in whitelist:
                    continue

                # For kettle vs cup, evaluate precise spout tip clearance above cup rim
                if "kettle" in (obj_name, other_name) and any(
                    n.startswith("cup") for n in (obj_name, other_name)
                ):
                    spout_pos, _ = self.get_spout_tcp_pose()
                    c_id = 1
                    for cid in range(1, 4):
                        if f"cup_{cid}" in (obj_name, other_name):
                            c_id = cid
                            break
                    cup_opening_pos, _ = self.get_cup_opening_pose(c_id)
                    spout_cup_dist = float(np.linalg.norm(spout_pos - cup_opening_pos))
                    # Clearance is distance above opening center
                    dist = spout_cup_dist - 0.010
                    if dist < min_dist:
                        min_dist = dist
                        closest_report = f"Spout-to-Cup proximity: dist={dist*1000:.1f}mm"
                    continue

                obj_pts = p.getClosestPoints(obj_id, other_id, distance=clearance_margin + 0.05,
                                             physicsClientId=self.client_id)
                for pt in obj_pts:
                    dist = pt[8]
                    if dist < min_dist:
                        min_dist = dist
                        closest_report = f"Object proximity: {obj_name} <-> {other_name} (dist={dist*1000:.1f}mm)"

        is_free = min_dist >= clearance_margin
        return is_free, min_dist, closest_report

    def reset_to_home(self):
        """Sets both arms to reference initial home poses and detaches objects."""
        self.attached_objects.clear()
        self.set_robot_joints("ur10", DEMO_POSES_UR10["home"])
        self.set_robot_joints("ur10e", DEMO_POSES_UR10E["home"])
        self.set_gripper("ur10", GRIPPER_OPEN)
        self.set_gripper("ur10e", GRIPPER_OPEN)

        # Reset kettle to scale plate
        kettle_pos = STATIONS["kettle_pickup"] + np.array([0.0, 0.0, KETTLE_HEIGHT / 2.0])
        p.resetBasePositionAndOrientation(
            self.objects["kettle"], kettle_pos.tolist(), [0, 0, 0, 1], physicsClientId=self.client_id
        )

        # Reset cups to dispenser
        for cup_id, pos in STATIONS["cup_dispenser"].items():
            c_pos = pos + np.array([0.0, 0.0, CUP_HEIGHT / 2.0])
            p.resetBasePositionAndOrientation(
                self.objects[f"cup_{cup_id}"], c_pos.tolist(), [0, 0, 0, 1], physicsClientId=self.client_id
            )

    def close(self):
        """Disconnects PyBullet physics engine and deletes temporary files."""
        if p.isConnected(physicsClientId=self.client_id):
            p.disconnect(physicsClientId=self.client_id)
        if os.path.exists(self._temp_urdf):
            try:
                os.unlink(self._temp_urdf)
            except Exception:
                pass
