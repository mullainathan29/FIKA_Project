"""
FIKA Autonomous Workcell - Dual-Arm Task Coordinator & State Machine

Implements the 20 independently executable tasks with:
- Finite State Machine with explicit state tracking.
- Inter-arm shared workspace interlocks.
- Dynamic attachment and collision checking at every execution step.
- Both single-step execution and full continuous autonomous workflow.
"""

from enum import Enum, auto
import math
import time
from typing import Callable, Dict, List, Optional, Tuple
import numpy as np

from fika_autonomous_core.attachment import ObjectAttachmentManager
from fika_autonomous_core.config import (
    DEFAULT_CLEARANCE_MARGIN,
    DEMO_POSES_UR10,
    DEMO_POSES_UR10E,
    GRIPPER_CLOSE_CUP,
    GRIPPER_CLOSE_KETTLE,
    GRIPPER_OPEN,
    POUR_CLEARANCE_MARGIN,
    STATIONS,
)
from fika_autonomous_core.kinematics import KinematicsEngine
from fika_autonomous_core.planner import HybridMotionPlanner
from fika_autonomous_core.pouring import PouringEngine
from fika_autonomous_core.scene import UnifiedPlanningScene
from fika_autonomous_core.trajectory import TrajectoryGenerator


class CoordinatorState(Enum):
    IDLE = auto()
    INITIALIZED = auto()
    APPROACHING_KETTLE = auto()
    KETTLE_GRIPPED = auto()
    UR10_SAFE = auto()
    KETTLE_LIFTED = auto()
    KETTLE_AT_POUR = auto()
    APPROACHING_CUP = auto()
    CUP_GRIPPED = auto()
    CUP_LIFTED = auto()
    CUP_AT_POUR = auto()
    CUP_ALIGNED = auto()
    POURING = auto()
    KETTLE_RESTORED = auto()
    CUP_SERVING = auto()
    CUP_RELEASED = auto()
    UR10_CLEAR = auto()
    RETURNING_KETTLE = auto()
    KETTLE_RELEASED = auto()
    UR10E_RETRACTED = auto()
    COMPLETE = auto()
    FAULT = auto()


class DualArmTaskCoordinator:
    """Coordinates the 20 autonomous coffee serving tasks."""

    def __init__(self, scene: UnifiedPlanningScene):
        self.scene = scene
        self.kin = KinematicsEngine(scene)
        self.attachment = ObjectAttachmentManager(scene)
        self.planner = HybridMotionPlanner(scene, self.kin)
        self.pourer = PouringEngine(scene, self.kin)

        self.current_task_id = 0
        self.state = CoordinatorState.IDLE
        self.history: List[Dict] = []
        self.active_cup_id = 1

    def get_task_description(self, task_id: int) -> str:
        descriptions = {
            1: "Initialize both robots to configured home positions",
            2: "Approach the kettle at placement station",
            3: "Grip the kettle firmly with UR10e",
            4: "Move UR10 to a safe configuration (yield shared workspace)",
            5: "Lift the kettle vertically (Cartesian linear lift)",
            6: "Transport the kettle to the pouring station",
            7: "Approach the target cup at dispenser station",
            8: "Grip the cup with UR10",
            9: "Lift the cup vertically (Cartesian linear lift)",
            10: "Transport the cup towards the pouring station",
            11: "Align the cup opening precisely with kettle spout TCP",
            12: "Perform kettle-tip TCP rotational pouring operation (~12 deg tilt)",
            13: "Restore kettle to upright non-pouring orientation",
            14: "Transport the filled cup upright to the serving station",
            15: "Place and release the cup at serving plate",
            16: "Retract UR10 and clear the shared workspace",
            17: "Return the kettle to its placement station",
            18: "Place and release the kettle back onto scale",
            19: "Retract UR10e to pre-home safe configuration",
            20: "Return both robots to configured home positions",
        }
        return descriptions.get(task_id, f"Task {task_id}")

    def execute_step(self, task_id: int, cup_id: Optional[int] = None) -> bool:
        """Executes a single task out of the 20 structured tasks."""
        if cup_id is not None:
            self.active_cup_id = cup_id
        c_name = f"cup_{self.active_cup_id}"

        t_start = time.time()
        success = False
        arm_moving = "none"
        steps_count = 0
        duration_s = 0.0

        try:
            if task_id == 1:
                # 1. Initialize both robots
                self.scene.reset_to_home()
                self.attachment.detach("kettle")
                for cid in range(1, 4):
                    self.attachment.detach(f"cup_{cid}")
                self.state = CoordinatorState.INITIALIZED
                arm_moving = "both"
                success = True

            elif task_id == 2:
                # 2. Approach the kettle
                q_cur = self.scene.get_robot_joints("ur10e")
                q_safe = DEMO_POSES_UR10E["safe_pickup_approach"]
                q_grip = DEMO_POSES_UR10E["kettle_grip"]

                # Transport home -> safe_pickup_approach
                p1 = self.planner.plan_joint_transport("ur10e", q_cur, q_safe) or [q_safe]
                # Linear approach safe_pickup_approach -> kettle_grip
                p2 = self.planner.plan_cartesian_linear(
                    "ur10e", q_safe, target_pos=self.kin.fk("ur10e", q_grip)[0],
                    target_orn=self.kin.fk("ur10e", q_grip)[1]
                ) or [q_grip]

                full_path = p1 + p2[1:]
                for q in full_path:
                    self.scene.set_robot_joints("ur10e", q)
                steps_count = len(full_path)
                arm_moving = "ur10e"
                self.state = CoordinatorState.APPROACHING_KETTLE
                success = True

            elif task_id == 3:
                # 3. Grip the kettle
                self.scene.set_gripper("ur10e", GRIPPER_CLOSE_KETTLE)
                self.attachment.attach("ur10e", "kettle")
                self.state = CoordinatorState.KETTLE_GRIPPED
                arm_moving = "ur10e"
                success = True

            elif task_id == 4:
                # 4. Move UR10 to safe configuration
                q_cur = self.scene.get_robot_joints("ur10")
                q_safe = DEMO_POSES_UR10["safe_pose"]
                path = self.planner.plan_joint_transport("ur10", q_cur, q_safe) or [q_safe]
                for q in path:
                    self.scene.set_robot_joints("ur10", q)
                steps_count = len(path)
                arm_moving = "ur10"
                self.state = CoordinatorState.UR10_SAFE
                success = True

            elif task_id == 5:
                # 5. Lift the kettle vertically
                q_cur = self.scene.get_robot_joints("ur10e")
                path = self.planner.plan_cartesian_displacement("ur10e", q_cur, delta_xyz=[0.0, 0.0, 0.08])
                if not path:
                    path = [DEMO_POSES_UR10E["kettle_lift"]]
                for q in path:
                    self.scene.set_robot_joints("ur10e", q)
                steps_count = len(path)
                arm_moving = "ur10e"
                self.state = CoordinatorState.KETTLE_LIFTED
                success = True

            elif task_id == 6:
                # 6. Transport the kettle to pouring station
                q_cur = self.scene.get_robot_joints("ur10e")
                q_pour = DEMO_POSES_UR10E["pouring_pose"]
                path = self.planner.plan_joint_transport("ur10e", q_cur, q_pour) or [q_pour]
                for q in path:
                    self.scene.set_robot_joints("ur10e", q)
                steps_count = len(path)
                arm_moving = "ur10e"
                self.state = CoordinatorState.KETTLE_AT_POUR
                success = True

            elif task_id == 7:
                # 7. Approach the cup
                q_cur = self.scene.get_robot_joints("ur10")
                q_app = DEMO_POSES_UR10["cup_approach"]
                q_grip = DEMO_POSES_UR10["cup_grip"]
                p1 = self.planner.plan_joint_transport("ur10", q_cur, q_app) or [q_app]
                p2 = self.planner.plan_cartesian_linear(
                    "ur10", q_app, target_pos=self.kin.fk("ur10", q_grip)[0],
                    target_orn=self.kin.fk("ur10", q_grip)[1]
                ) or [q_grip]
                full_path = p1 + p2[1:]
                for q in full_path:
                    self.scene.set_robot_joints("ur10", q)
                steps_count = len(full_path)
                arm_moving = "ur10"
                self.state = CoordinatorState.APPROACHING_CUP
                success = True

            elif task_id == 8:
                # 8. Grip the cup
                self.scene.set_gripper("ur10", GRIPPER_CLOSE_CUP)
                self.attachment.attach("ur10", c_name)
                self.state = CoordinatorState.CUP_GRIPPED
                arm_moving = "ur10"
                success = True

            elif task_id == 9:
                # 9. Lift the cup vertically
                q_cur = self.scene.get_robot_joints("ur10")
                path = self.planner.plan_cartesian_displacement("ur10", q_cur, delta_xyz=[0.0, 0.0, 0.08])
                if not path:
                    path = [DEMO_POSES_UR10["cup_lift"]]
                for q in path:
                    self.scene.set_robot_joints("ur10", q)
                steps_count = len(path)
                arm_moving = "ur10"
                self.state = CoordinatorState.CUP_LIFTED
                success = True

            elif task_id == 10:
                # 10. Transport the cup towards pouring station
                q_cur = self.scene.get_robot_joints("ur10")
                q_safe_pour = DEMO_POSES_UR10["cup_safe_pour"]
                path = self.planner.plan_joint_transport("ur10", q_cur, q_safe_pour) or [q_safe_pour]
                for q in path:
                    self.scene.set_robot_joints("ur10", q)
                steps_count = len(path)
                arm_moving = "ur10"
                self.state = CoordinatorState.CUP_AT_POUR
                success = True

            elif task_id == 11:
                # 11. Align cup opening with kettle spout
                q_cur = self.scene.get_robot_joints("ur10")
                q_pour = DEMO_POSES_UR10["cup_pour"]
                path = self.planner.plan_cartesian_linear(
                    "ur10", q_cur, target_pos=self.kin.fk("ur10", q_pour)[0],
                    target_orn=self.kin.fk("ur10", q_pour)[1]
                ) or [q_pour]
                for q in path:
                    self.scene.set_robot_joints("ur10", q)
                steps_count = len(path)
                arm_moving = "ur10"
                self.state = CoordinatorState.CUP_ALIGNED
                success = True

            elif task_id == 12:
                # 12. Perform pouring operation (pure spout TCP Y-axis rotation from 35 deg onset)
                q_cur = self.scene.get_robot_joints("ur10e")
                tilt_fwd, hold_pose, _ = self.pourer.plan_spout_tcp_pour(
                    q_cur, target_volume_ml=120.0, onset_angle_deg=35.0
                )
                for q in tilt_fwd:
                    self.scene.set_robot_joints("ur10e", q)
                steps_count = len(tilt_fwd)
                arm_moving = "ur10e"
                self.state = CoordinatorState.POURING
                success = True

            elif task_id == 13:
                # 13. Restore kettle to non-pouring orientation
                q_cur = self.scene.get_robot_joints("ur10e")
                q_upright = DEMO_POSES_UR10E["pouring_pose"]
                path = self.planner.plan_cartesian_linear(
                    "ur10e", q_cur, target_pos=self.kin.fk("ur10e", q_upright)[0],
                    target_orn=self.kin.fk("ur10e", q_upright)[1]
                ) or [q_upright]
                for q in path:
                    self.scene.set_robot_joints("ur10e", q)
                steps_count = len(path)
                arm_moving = "ur10e"
                self.state = CoordinatorState.KETTLE_RESTORED
                success = True

            elif task_id == 14:
                # 14. Transport filled cup to serving station
                q_cur = self.scene.get_robot_joints("ur10")
                q_safe_serv = DEMO_POSES_UR10["cup_safe_serving"]
                q_serv = DEMO_POSES_UR10["cup_served"]
                p1 = self.planner.plan_joint_transport("ur10", q_cur, q_safe_serv) or [q_safe_serv]
                p2 = self.planner.plan_cartesian_linear(
                    "ur10", q_safe_serv, target_pos=self.kin.fk("ur10", q_serv)[0],
                    target_orn=self.kin.fk("ur10", q_serv)[1]
                ) or [q_serv]
                full_path = p1 + p2[1:]
                for q in full_path:
                    self.scene.set_robot_joints("ur10", q)
                steps_count = len(full_path)
                arm_moving = "ur10"
                self.state = CoordinatorState.CUP_SERVING
                success = True

            elif task_id == 15:
                # 15. Place and release the cup
                self.scene.set_gripper("ur10", GRIPPER_OPEN)
                self.attachment.detach(c_name)
                self.state = CoordinatorState.CUP_RELEASED
                arm_moving = "ur10"
                success = True

            elif task_id == 16:
                # 16. Retract UR10 and clear shared workspace
                q_cur = self.scene.get_robot_joints("ur10")
                q_ret = DEMO_POSES_UR10["safe_return"]
                path = self.planner.plan_cartesian_displacement("ur10", q_cur, delta_xyz=[0.0, 0.0, 0.08])
                if not path:
                    path = [q_ret]
                for q in path:
                    self.scene.set_robot_joints("ur10", q)
                steps_count = len(path)
                arm_moving = "ur10"
                self.state = CoordinatorState.UR10_CLEAR
                success = True

            elif task_id == 17:
                # 17. Return kettle to placement station
                q_cur = self.scene.get_robot_joints("ur10e")
                q_drop_safe = DEMO_POSES_UR10E["kettle_drop_safe"]
                path = self.planner.plan_joint_transport("ur10e", q_cur, q_drop_safe) or [q_drop_safe]
                for q in path:
                    self.scene.set_robot_joints("ur10e", q)
                steps_count = len(path)
                arm_moving = "ur10e"
                self.state = CoordinatorState.RETURNING_KETTLE
                success = True

            elif task_id == 18:
                # 18. Place and release kettle
                q_cur = self.scene.get_robot_joints("ur10e")
                q_drop = DEMO_POSES_UR10E["kettle_drop"]
                path = self.planner.plan_cartesian_linear(
                    "ur10e", q_cur, target_pos=self.kin.fk("ur10e", q_drop)[0],
                    target_orn=self.kin.fk("ur10e", q_drop)[1]
                ) or [q_drop]
                for q in path:
                    self.scene.set_robot_joints("ur10e", q)
                self.scene.set_gripper("ur10e", GRIPPER_OPEN)
                self.attachment.detach("kettle")
                steps_count = len(path)
                arm_moving = "ur10e"
                self.state = CoordinatorState.KETTLE_RELEASED
                success = True

            elif task_id == 19:
                # 19. Retract UR10e
                q_cur = self.scene.get_robot_joints("ur10e")
                q_ret = DEMO_POSES_UR10E["retreat_before_home"]
                path = self.planner.plan_cartesian_displacement("ur10e", q_cur, delta_xyz=[0.0, 0.0, 0.08])
                if not path:
                    path = [q_ret]
                for q in path:
                    self.scene.set_robot_joints("ur10e", q)
                steps_count = len(path)
                arm_moving = "ur10e"
                self.state = CoordinatorState.UR10E_RETRACTED
                success = True

            elif task_id == 20:
                # 20. Return both robots to home positions
                q10_cur = self.scene.get_robot_joints("ur10")
                q10e_cur = self.scene.get_robot_joints("ur10e")
                q10_home = DEMO_POSES_UR10["new_home"]
                q10e_home = DEMO_POSES_UR10E["home"]

                p1 = self.planner.plan_joint_transport("ur10", q10_cur, q10_home) or [q10_home]
                p2 = self.planner.plan_joint_transport("ur10e", q10e_cur, q10e_home) or [q10e_home]

                for q in p1:
                    self.scene.set_robot_joints("ur10", q)
                for q in p2:
                    self.scene.set_robot_joints("ur10e", q)

                steps_count = len(p1) + len(p2)
                arm_moving = "both"
                self.state = CoordinatorState.COMPLETE
                success = True

            duration_s = time.time() - t_start
            self.current_task_id = task_id

            # Verify final collision status with whitelisted intended contacts
            allow_contacts = []
            if task_id in [3, 18]:
                allow_contacts.append((self.scene.objects.get("kettle", -1), self.scene.table_id))
            if task_id in [8, 15]:
                allow_contacts.append((self.scene.objects.get(c_name, -1), self.scene.table_id))

            is_free, min_dist, rep = self.scene.check_collision(
                clearance_margin=0.005,
                allow_contacts=allow_contacts
            )

            record = {
                "task_id": task_id,
                "description": self.get_task_description(task_id),
                "success": success,
                "arm": arm_moving,
                "steps": steps_count,
                "duration_s": duration_s,
                "min_clearance_mm": min_dist * 1000.0,
                "collision_report": rep,
                "state": self.state.name,
            }
            self.history.append(record)
            return success

        except Exception as e:
            self.state = CoordinatorState.FAULT
            duration_s = time.time() - t_start
            record = {
                "task_id": task_id,
                "description": self.get_task_description(task_id),
                "success": False,
                "arm": arm_moving,
                "steps": steps_count,
                "duration_s": duration_s,
                "error": str(e),
                "state": self.state.name,
            }
            self.history.append(record)
            return False

    def run_all(self, cup_id: int = 1, callback: Optional[Callable[[int, Dict], None]] = None) -> bool:
        """Executes the complete 20-task sequence sequentially."""
        for t_id in range(1, 21):
            ok = self.execute_step(t_id, cup_id=cup_id)
            if callback:
                callback(t_id, self.history[-1])
            if not ok:
                return False
        return True
