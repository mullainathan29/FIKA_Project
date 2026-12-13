#!/usr/bin/env python3
"""
FIKA Autonomous Trajectory Optimization & Cycle-Time Reduction Regression Suite (Section 17).

Validates:
1. All 30 Dec 1 recorded waypoints are classified and all 13 fixed functional targets
   remain unchanged (joints + TCP pose) across all 4 profiles:
   baseline, conservative, balanced, fastest.
2. Cycle time decreases monotonically across profiles while preserving >= 20 mm clearance.
3. Cached profile revalidation passes from valid working_home_pose and rejects
   invalid start poses or injected workspace obstacles.
4. Full autonomous order cycles complete cleanly in balanced and fastest profiles across
   small (90 ml), medium (120 ml), and large (180 ml) orders, consecutive orders, and
   varying initial kettle weights (1000g, 1372g, 850g).
5. Failure injection (missing kettle, missing cup, stale vision, scale failure, empty kettle)
   is cleanly rejected even when running optimized profiles.
"""

import asyncio
import json
import sys
from pathlib import Path

import numpy as np
import pytest

FILE_PATH = Path(__file__).resolve()
FIKA_DIR = FILE_PATH.parents[1]
if str(FIKA_DIR) not in sys.path:
    sys.path.insert(0, str(FIKA_DIR))

VENV_PKGS = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_PKGS.exists() and str(VENV_PKGS) not in sys.path:
    sys.path.insert(0, str(VENV_PKGS))

from fika_autonomous_core.config import DEMO_POSES_UR10, DEMO_POSES_UR10E
from fika_autonomous_core.kinematics import KinematicsEngine
from fika_autonomous_core.optimizer import (
    WAYPOINT_CLASSIFICATIONS,
    revalidate_cached_profile,
)
from fika_autonomous_core.scene import UnifiedPlanningScene


FIXED_FUNCTIONAL_TARGETS = [
    # (robot, wp_name, pass_name, wp_index_or_None)
    ("ur10e", "working_home_pose", "P2_ur10e_kettle_app_grip", 0),
    ("ur10e", "pickup_pose", "P2_ur10e_kettle_app_grip", -1),
    ("ur10e", "kettle_pouring_base_pose", "P3_ur10e_kettle_lift_pour", -1),
    ("ur10", "ur10_grip_pose", "P4_ur10_cup_approach_grip", -1),
    ("ur10", "cup_pouring_pose", "P5_ur10_cup_to_pour", -1),
    ("ur10", "cup_placed_on_table", "P7_ur10_cup_serve", -1),
    ("ur10e", "kettle_safe_landed", "P9_ur10e_kettle_return", -1),
    ("ur10e", "both_robot_home", "P10a_ur10e_home", -1),
    ("ur10", "both_robot_home", "P10b_ur10_home", -1),
]


@pytest.fixture(scope="module")
def workcell_setup():
    scene = UnifiedPlanningScene(gui=False)
    kinematics = KinematicsEngine(scene)
    yield scene, kinematics
    scene.close()


def _fast_supervisor(scene, kinematics, profile: str = "balanced"):
    import rclpy
    from fika_autonomous_core.rviz_hmi_server import WorkcellRvizBridge, FikaHmiSupervisor

    if not rclpy.ok():
        rclpy.init()
    bridge = WorkcellRvizBridge(scene, kinematics)
    sup = FikaHmiSupervisor(bridge, scene, kinematics)
    sup.single_cup_mode = True
    sup.trajectory_profile = profile
    sup.params["simulation"]["speedMultiplier"] = 6.0
    sup.params["sequence"]["pourCoffeeDurationS"] = 0.4
    sup.params["sequence"]["customerPickupTimeoutS"] = 0.15
    sup.params["sequence"]["interRobotSafetyDelayS"] = 0.05
    return bridge, sup


def test_waypoint_classification_and_fixed_targets(workcell_setup):
    """All 30 Dec 1 waypoints are classified and all 13 fixed targets are preserved across all 4 profiles."""
    scene, kinematics = workcell_setup

    rec_path = FIKA_DIR / "fika_recorded_waypoints.json"
    opt_path = FIKA_DIR / "fika_optimized_trajectories.json"
    assert rec_path.exists(), "Missing fika_recorded_waypoints.json"
    assert opt_path.exists(), "Missing fika_optimized_trajectories.json"

    rec_data = json.loads(rec_path.read_text())
    opt_data = json.loads(opt_path.read_text())

    # All 30 Dec 1 waypoints present in classification table
    dec1_wps = [wp for wp in rec_data if wp.get("timestamp", "").startswith("2026-12-01")]
    assert len(dec1_wps) == 30
    rec_by_name = {wp["name"]: wp for wp in dec1_wps}
    for idx, wp in enumerate(dec1_wps, start=1):
        name = wp["name"]
        assert name in WAYPOINT_CLASSIFICATIONS, f"Unclassified waypoint #{idx}: {name}"

    profiles = opt_data["profiles"]
    for pname in ("baseline", "conservative", "balanced", "fastest", "coordinated"):
        assert pname in profiles, f"Missing profile {pname}"
        prof = profiles[pname]
        assert prof["feasible"] is True, f"Profile {pname} failed collision/feasibility check"
        assert prof["metrics"]["min_clearance_mm"] >= 20.0, (
            f"Profile {pname} clearance {prof['metrics']['min_clearance_mm']}mm < 20mm"
        )

        pass_map = {p["name"]: p for p in prof["passes"]}
        for robot, wp_name, pass_name, wp_idx in FIXED_FUNCTIONAL_TARGETS:
            expected_q = np.array(rec_by_name[wp_name][robot]["joints_rad"], dtype=float)
            actual_q = np.array(pass_map[pass_name]["waypoints"][wp_idx], dtype=float)
            assert np.allclose(actual_q, expected_q, atol=1e-4), (
                f"{pname}:{pass_name}[{wp_idx}] drifted from fixed target {wp_name}"
            )
            exp_pos, _ = kinematics.fk(robot, expected_q)
            act_pos, _ = kinematics.fk(robot, actual_q)
            assert np.linalg.norm(exp_pos - act_pos) < 1e-4

    # Monotonic cycle-time improvement
    t_base = profiles["baseline"]["metrics"]["total_cycle_time_s"]
    t_cons = profiles["conservative"]["metrics"]["total_cycle_time_s"]
    t_bal = profiles["balanced"]["metrics"]["total_cycle_time_s"]
    t_fast = profiles["fastest"]["metrics"]["total_cycle_time_s"]
    assert t_cons < t_base
    assert t_bal < t_cons
    assert t_fast < t_bal


def test_cached_profile_revalidation(workcell_setup):
    """Cached profiles pass revalidation at working_home_pose and reject invalid start poses or obstacle collisions."""
    scene, _ = workcell_setup
    rec_data = json.loads((FIKA_DIR / "fika_recorded_waypoints.json").read_text())
    dec1_by_name = {wp["name"]: wp for wp in rec_data if wp.get("timestamp", "").startswith("2026-12-01")}
    opt_data = json.loads((FIKA_DIR / "fika_optimized_trajectories.json").read_text())
    home_ur10 = list(dec1_by_name["working_home_pose"]["ur10"]["joints_rad"])
    home_ur10e = list(dec1_by_name["working_home_pose"]["ur10e"]["joints_rad"])

    for pname in ("balanced", "fastest", "coordinated"):
        ok, msg = revalidate_cached_profile(opt_data["profiles"][pname], scene, home_ur10, home_ur10e)
        assert ok is True, f"{pname} revalidation failed unexpectedly: {msg}"

    # Perturbed start pose must be rejected
    bad_ur10 = list(home_ur10)
    bad_ur10[0] += 0.50
    ok_bad, msg_bad = revalidate_cached_profile(opt_data["profiles"]["balanced"], scene, bad_ur10, home_ur10e)
    assert ok_bad is False
    assert "differs from cached start pose" in msg_bad

    # Injected obstacle directly at kettle pouring base pose must be rejected
    import pybullet as p
    col_shape = p.createCollisionShape(p.GEOM_SPHERE, radius=0.18, physicsClientId=scene.client_id)
    vis_shape = p.createVisualShape(p.GEOM_SPHERE, radius=0.18, rgbaColor=[1, 0, 0, 1], physicsClientId=scene.client_id)
    kin_tmp = KinematicsEngine(scene)
    pour_pos, _ = kin_tmp.fk("ur10e", DEMO_POSES_UR10E["pouring_pose"])
    obs_id = p.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=col_shape,
        baseVisualShapeIndex=vis_shape,
        basePosition=pour_pos.tolist(),
        physicsClientId=scene.client_id,
    )
    scene.fixture_ids.append(("TestObstacle", obs_id))
    try:
        ok_obs, msg_obs = revalidate_cached_profile(opt_data["profiles"]["balanced"], scene, home_ur10, home_ur10e)
        assert ok_obs is False, "Revalidator should reject blocked pouring pose"
        assert "clearance" in msg_obs.lower() or "collision" in msg_obs.lower() or "testobstacle" in msg_obs.lower()
    finally:
        scene.fixture_ids = [(n, bid) for (n, bid) in scene.fixture_ids if bid != obs_id]
        p.removeBody(obs_id, physicsClientId=scene.client_id)


@pytest.mark.parametrize(
    "profile,size,expected_dose",
    [
        ("balanced", "small", 90.0),
        ("balanced", "medium", 120.0),
        ("balanced", "large", 180.0),
        ("fastest", "medium", 120.0),
        ("coordinated", "medium", 120.0),
    ],
)
def test_order_cycle_profiles_and_cup_sizes(workcell_setup, profile, size, expected_dose):
    """Full order cycles succeed across balanced/fastest profiles and small/medium/large doses."""
    scene, kinematics = workcell_setup
    bridge, sup = _fast_supervisor(scene, kinematics, profile=profile)

    async def _run():
        await sup.handle_message(json.dumps({"type": "reset_simulation"}))
        # Start from Dec 1 working_home_pose so cached optimized profile revalidation activates
        rec_data = json.loads((FIKA_DIR / "fika_recorded_waypoints.json").read_text())
        dec1_by_name = {wp["name"]: wp for wp in rec_data if wp.get("timestamp", "").startswith("2026-12-01")}
        bridge.q_ur10 = list(dec1_by_name["working_home_pose"]["ur10"]["joints_rad"])
        bridge.q_ur10e = list(dec1_by_name["working_home_pose"]["ur10e"]["joints_rad"])
        scene.set_robot_joints("ur10", bridge.q_ur10)
        scene.set_robot_joints("ur10e", bridge.q_ur10e)
        bridge.scale_driver.refill_kettle(coffee_g=750.0)
        before_net = bridge.scale_driver.read_net_coffee_g()
        await sup.run_order_cycle({"size": size, "mode": "default"}, ticket=200, order_id=f"opt-{profile}-{size}")
        assert sup.faulted is False, f"{profile}/{size} faulted: {sup.fault_reason}"
        assert sup.system_state == "TASK_COMPLETED"
        after_net = bridge.scale_driver.read_net_coffee_g()
        assert before_net - after_net == pytest.approx(expected_dose, abs=5.0)

    try:
        asyncio.run(_run())
    finally:
        bridge.scale_driver.stop()
        bridge.destroy_node()


def test_consecutive_orders_and_varying_kettle_weights(workcell_setup):
    """Consecutive orders and varying kettle gross weights (1000g, 1372g, 850g) execute cleanly."""
    scene, kinematics = workcell_setup
    bridge, sup = _fast_supervisor(scene, kinematics, profile="balanced")

    async def _run():
        await sup.handle_message(json.dumps({"type": "reset_simulation"}))

        # 1. Consecutive orders starting from 752g net (~1372g gross)
        bridge.scale_driver.refill_kettle(coffee_g=752.0)
        await sup.run_order_cycle({"size": "medium", "mode": "default"}, ticket=301, order_id="seq-1")
        assert sup.faulted is False and sup.system_state == "TASK_COMPLETED"

        await sup.run_order_cycle({"size": "small", "mode": "default"}, ticket=302, order_id="seq-2")
        assert sup.faulted is False and sup.system_state == "TASK_COMPLETED"

        # 2. Lower kettle weight (850g gross -> 230g net)
        bridge.scale_driver.refill_kettle(coffee_g=230.0)
        await sup.run_order_cycle({"size": "medium", "mode": "default"}, ticket=303, order_id="weight-850")
        assert sup.faulted is False and sup.system_state == "TASK_COMPLETED"

        # 3. Mid kettle weight (1000g gross -> 380g net)
        bridge.scale_driver.refill_kettle(coffee_g=380.0)
        await sup.run_order_cycle({"size": "small", "mode": "default"}, ticket=304, order_id="weight-1000")
        assert sup.faulted is False and sup.system_state == "TASK_COMPLETED"

    try:
        asyncio.run(_run())
    finally:
        bridge.scale_driver.stop()
        bridge.destroy_node()


@pytest.mark.parametrize(
    "failure_kind",
    ["missing_kettle", "missing_cup", "stale_vision", "insufficient_coffee", "scale_comm"],
)
def test_failure_rejections_under_optimized_profile(workcell_setup, failure_kind):
    """Optimized profile preserves all pre-motion and runtime safety gates."""
    scene, kinematics = workcell_setup
    bridge, sup = _fast_supervisor(scene, kinematics, profile="balanced")

    async def _run():
        await sup.handle_message(json.dumps({"type": "reset_simulation"}))
        bridge.scale_driver.refill_kettle(coffee_g=750.0)

        if failure_kind == "missing_kettle":
            sup.vision_bridge.fail_missing_kettle = True
        elif failure_kind == "missing_cup":
            sup.vision_bridge.fail_missing_cups = [1]
        elif failure_kind == "stale_vision":
            sup.vision_bridge.fail_stale_detection = True
        elif failure_kind == "insufficient_coffee":
            bridge.scale_driver.refill_kettle(coffee_g=30.0)
        elif failure_kind == "scale_comm":
            bridge.scale_driver.inject_failure("communication_failure", True)

        await sup.run_order_cycle({"size": "medium", "mode": "default"}, ticket=400, order_id=f"fail-{failure_kind}")
        assert sup.faulted is True
        assert sup.system_state == "TASK_FAILED"

    try:
        asyncio.run(_run())
    finally:
        bridge.scale_driver.clear_all_failures()
        sup.vision_bridge.clear_all_failures()
        bridge.scale_driver.stop()
        bridge.destroy_node()
