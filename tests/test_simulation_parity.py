#!/usr/bin/env python3
"""
FIKA Dual-Robot Coffee Serving System - Full Simulation Parity Test Suite

Validates complete physical implementation parity in offline simulation mode:
1. Contact-sensitive gripper physics & empty-air grasp failure
2. Object lifecycle & mid-air attachment gating
3. Multi-mode vision system & failure injection rejection
4. Progressive liquid transfer & multi-order coffee mass persistence
5. Insufficient coffee rejection & scale refill
6. Step-by-step execution mode & gate unblocking
7. Simulation reset to pristine baseline
"""

import asyncio
import copy
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
import pytest

FILE_PATH = Path(__file__).resolve()
FIKA_DIR = FILE_PATH.parents[1]
if str(FIKA_DIR) not in sys.path:
    sys.path.insert(0, str(FIKA_DIR))

# Ensure ROS 2 & Supervisor packages are importable
VENV_PKGS = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_PKGS.exists() and str(VENV_PKGS) not in sys.path:
    sys.path.insert(0, str(VENV_PKGS))

from fika_autonomous_core.config import (
    CUP_HEIGHT,
    DEMO_POSES_UR10,
    DEMO_POSES_UR10E,
    GRIPPER_CLOSE_CUP,
    GRIPPER_CLOSE_KETTLE,
    GRIPPER_OPEN,
    KETTLE_HEIGHT,
    STATIONS,
)
from fika_autonomous_core.execution_verifier import ExecutionVerifier, GripperVerifier
from fika_autonomous_core.kinematics import KinematicsEngine
from fika_autonomous_core.scale_driver import ScaleDriver
from fika_autonomous_core.scene import UnifiedPlanningScene
from fika_autonomous_core.simulated_devices import (
    ObjectState,
    SimulatedObjectManager,
    SimulatedRobotiqGripper,
)
from fika_autonomous_core.vision_bridge import StationVisionBridge, VisionMode


@pytest.fixture(scope="module")
def workcell_setup():
    scene = UnifiedPlanningScene(gui=False)
    kinematics = KinematicsEngine(scene)
    yield scene, kinematics
    scene.close()


def test_gripper_contact_and_empty_air_failure(workcell_setup):
    """
    Physical Parity Check:
    Grasping in open air causes gripper fingers to close completely to 0.800 rad.
    GripperVerifier must fail empty-air grasps and block object attachment.
    """
    scene, kinematics = workcell_setup
    om = SimulatedObjectManager(scene=scene, kinematics=kinematics)
    gripper = SimulatedRobotiqGripper("ur10e_gripper")

    # 1. Grasp attempted far from kettle handle (>25mm)
    far_tcp = np.array([0.0, 0.0, 0.5])
    kettle_target = om.get_kettle_grasp_target()
    gripper.command_grasp(GRIPPER_CLOSE_KETTLE, "kettle", far_tcp, kettle_target)

    # Step gripper forward 0.8s
    for _ in range(40):
        gripper.step(0.02)

    assert not gripper.contact_detected, "Contact should NOT be detected in open space"
    assert gripper.grasped_object is None, "Object should not be grasped"
    assert abs(gripper.current_pos - gripper.EMPTY_CLOSED_RAD) < 0.01, f"Fingers should close to empty limit, got {gripper.current_pos}"

    # Verify that GripperVerifier fails this empty grasp
    res = GripperVerifier.verify_grasp("kettle", GRIPPER_CLOSE_KETTLE, gripper.current_pos, is_simulation_mode=True)
    assert not res.success, "GripperVerifier MUST reject empty-air grasp"
    assert "empty air" in res.reason.lower() or "outside tolerance" in res.reason.lower()

    # Verify that SimulatedObjectManager refuses attachment
    with pytest.raises(RuntimeError):
        om.attach_kettle_to_robot("ur10e", gripper)

    # 2. Grasp attempted at true kettle handle position
    near_tcp = kettle_target + np.array([0.005, 0.005, 0.0])
    gripper.command_move(GRIPPER_OPEN)
    for _ in range(40):
        gripper.step(0.02)
    gripper.command_grasp(GRIPPER_CLOSE_KETTLE, "kettle", near_tcp, kettle_target)
    for _ in range(40):
        gripper.step(0.02)

    assert gripper.contact_detected, "Contact MUST be detected within 25mm"
    assert gripper.grasped_object == "kettle"
    assert abs(gripper.current_pos - GRIPPER_CLOSE_KETTLE) < 0.01

    res_ok = GripperVerifier.verify_grasp("kettle", GRIPPER_CLOSE_KETTLE, gripper.current_pos, is_simulation_mode=True)
    assert res_ok.success, f"GripperVerifier failed valid grasp: {res_ok.reason}"

    om.attach_kettle_to_robot("ur10e", gripper)
    assert om.kettle_state == ObjectState.ATTACHED
    assert om.kettle_holder == "ur10e"


def test_vision_modes_and_failure_injection(workcell_setup):
    """
    Physical Parity Check:
    Vision bridge must verify kettle and cup readiness, and reject orders
    when failure modes are injected.
    """
    scene, kinematics = workcell_setup
    om = SimulatedObjectManager(scene=scene, kinematics=kinematics)
    vb = StationVisionBridge(mode=VisionMode.MODE_A_SIMULATED, object_manager=om)

    async def _test():
        # Baseline readiness
        ok_k, msg_k = await vb.verify_kettle_ready(timeout_s=0.5)
        assert ok_k, f"Baseline kettle check failed: {msg_k}"

        ok_c, msg_c = await vb.verify_cup_ready(1, timeout_s=0.5)
        assert ok_c, f"Baseline cup 1 check failed: {msg_c}"

        # Inject missing kettle failure
        vb.inject_failure("missing_kettle", True)
        ok_fail_k, _ = await vb.verify_kettle_ready(timeout_s=0.1)
        assert not ok_fail_k, "Should fail when missing_kettle injected"
        vb.inject_failure("missing_kettle", False)

        # Inject missing cup failure
        vb.inject_failure("missing_cup", True)
        ok_fail_c, _ = await vb.verify_cup_ready(1, timeout_s=0.1)
        assert not ok_fail_c, "Should fail when missing_cup injected"
        vb.inject_failure("missing_cup", False)

        # Inject serving occupied failure
        vb.inject_failure("serving_occupied", True)
        ok_clear, _ = await vb.verify_serving_clear(timeout_s=0.1)
        assert not ok_clear, "Should fail when serving hatch occupied"
        vb.inject_failure("serving_occupied", False)

    asyncio.run(_test())


def test_scale_liquid_transfer_multi_order_persistence():
    """
    Physical Parity Check:
    Gross scale mass (empty tare 620g + coffee liquid) must persist across orders,
    decrement progressively by dose volume, and reject orders when insufficient liquid remains.
    """
    scale = ScaleDriver()
    scale.refill_kettle(500.0)

    # Initial state
    assert abs(scale.read_mass_g() - 1120.0) < 1.0
    assert abs(scale.read_net_coffee_g() - 500.0) < 1.0

    # Order 1: 120 ml
    ok, _ = scale.check_kettle_has_coffee(120.0)
    assert ok, "Order 1 (120ml) should be accepted"
    scale.simulate_pour(120.0, duration_s=0.1)
    time.sleep(0.2)
    assert abs(scale.read_net_coffee_g() - 380.0) < 2.0
    assert abs(scale.read_mass_g() - 1000.0) < 2.0

    # Order 2: 180 ml
    ok, _ = scale.check_kettle_has_coffee(180.0)
    assert ok, "Order 2 (180ml) should be accepted"
    scale.simulate_pour(180.0, duration_s=0.1)
    time.sleep(0.2)
    assert abs(scale.read_net_coffee_g() - 200.0) < 2.0

    # Order 3: 120 ml
    ok, _ = scale.check_kettle_has_coffee(120.0)
    assert ok, "Order 3 (120ml) should be accepted"
    scale.simulate_pour(120.0, duration_s=0.1)
    time.sleep(0.2)
    assert abs(scale.read_net_coffee_g() - 80.0) < 2.0

    # Order 4: 120 ml (Should be REJECTED - only 80ml remaining!)
    ok_reject, reason = scale.check_kettle_has_coffee(120.0)
    assert not ok_reject, "Order 4 (120ml) MUST be rejected when only 80g coffee remains"
    assert "Insufficient coffee" in reason

    # Refill kettle to 500g
    scale.refill_kettle(500.0)
    assert abs(scale.read_net_coffee_g() - 500.0) < 1.0
    ok_retry, _ = scale.check_kettle_has_coffee(120.0)
    assert ok_retry, "Order 4 must succeed after kettle refill"

    scale.stop()


def test_scale_failure_injection():
    """Validates scale failure injection modes."""
    scale = ScaleDriver()
    scale.refill_kettle(500.0)

    # Communication failure -> 0.0g
    scale.inject_failure("communication_failure", True)
    assert scale.read_mass_g() == 0.0
    scale.inject_failure("communication_failure", False)

    # Invalid weight -> -999.0g
    scale.inject_failure("invalid_weight", True)
    assert scale.read_mass_g() == -999.0
    scale.inject_failure("invalid_weight", False)

    # Cleared failures
    scale.clear_all_failures()
    assert scale.read_mass_g() > 1000.0
    scale.stop()


def test_simulation_reset_lifecycle(workcell_setup):
    """
    Validates that resetting the workcell cleanly restores robots to home,
    grippers to open, objects to stations, and scale to full capacity.
    """
    scene, kinematics = workcell_setup
    om = SimulatedObjectManager(scene=scene, kinematics=kinematics)
    scale = ScaleDriver()

    # Mutate state
    om.kettle_pos = np.array([0.0, 0.0, 0.5])
    om.cup_positions[1] = np.array([-0.700, -0.450, 0.021])  # At serving
    scale.simulate_pour(400.0, duration_s=0.05)
    time.sleep(0.1)

    # Reset
    om.reset_all()
    scale.refill_kettle(500.0)

    assert np.allclose(om.kettle_pos, STATIONS["kettle_pickup"], atol=1e-3)
    assert np.allclose(om.cup_positions[1], STATIONS["cup_dispenser"][1], atol=1e-3)
    assert om.kettle_state == ObjectState.AT_REST
    assert om.cup_states[1] == ObjectState.AT_REST
    assert abs(scale.read_net_coffee_g() - 500.0) < 1.0
    scale.stop()


def test_supervisor_step_mode_and_reset(workcell_setup):
    """
    Validates Supervisor WebSocket command interface:
    - Step-by-step mode toggle and gate advance
    - Failure injection routing
    - Full workcell simulation reset
    """
    import rclpy
    from fika_autonomous_core.rviz_hmi_server import WorkcellRvizBridge, FikaHmiSupervisor

    scene, kinematics = workcell_setup
    if not rclpy.ok():
        rclpy.init()
    bridge = WorkcellRvizBridge(scene, kinematics)
    sup = FikaHmiSupervisor(bridge, scene, kinematics)

    async def _run():
        # 1. Step mode toggle
        await sup.handle_message(json.dumps({"type": "set_step_mode", "enabled": True}))
        assert sup.step_by_step_mode is True

        # Test step unblocking
        async def _unblock():
            await asyncio.sleep(0.05)
            await sup.handle_message(json.dumps({"type": "step_proceed"}))

        asyncio.create_task(_unblock())
        await sup.step_gate("Test Step Gate")
        assert sup.step_event.is_set()

        # Disable step mode
        await sup.handle_message(json.dumps({"type": "set_step_mode", "enabled": False}))
        assert sup.step_by_step_mode is False

        # 2. Failure injection via HMI message
        await sup.handle_message(json.dumps({
            "type": "inject_failure",
            "target": "vision",
            "failure": "missing_kettle",
            "enabled": True
        }))
        assert sup.vision_bridge.fail_missing_kettle is True

        # 3. Simulation Reset
        await sup.handle_message(json.dumps({"type": "reset_simulation"}))
        assert sup.vision_bridge.fail_missing_kettle is False
        assert sup.faulted is False
        assert sup.system_state == "IDLE"

    asyncio.run(_run())
    bridge.scale_driver.stop()
    bridge.destroy_node()


def test_full_autonomous_order_cycle(workcell_setup):
    """
    Validates that a complete autonomous order cycle executes smoothly
    from Step 1 (kettle grip) through pouring to Step 8 (completion)
    with strict ExecutionVerifier checks passing at each waypoint.
    """
    import rclpy
    from fika_autonomous_core.rviz_hmi_server import WorkcellRvizBridge, FikaHmiSupervisor

    scene, kinematics = workcell_setup
    if not rclpy.ok():
        rclpy.init()
    bridge = WorkcellRvizBridge(scene, kinematics)
    sup = FikaHmiSupervisor(bridge, scene, kinematics)
    sup.single_cup_mode = True

    async def _run():
        # Set speed multipliers to run fast in offline unit test
        sup.params["simulation"]["speedMultiplier"] = 5.0
        sup.params["sequence"]["pourCoffeeDurationS"] = 0.5
        sup.params["sequence"]["customerPickupTimeoutS"] = 0.2
        sup.params["sequence"]["interRobotSafetyDelayS"] = 0.05

        # Execute full order cycle
        await sup.run_order_cycle({"size": "small", "mode": "default"}, ticket=101, order_id="ord-101")
        if sup.faulted:
            print(f"\n[TEST FAILURE REASON]: {sup.fault_reason}")
        assert sup.faulted is False, f"Order faulted: {sup.fault_reason}"
        assert sup.system_state == "TASK_COMPLETED"
        assert bridge.process_flags["start_process"] is False

    asyncio.run(_run())
    bridge.scale_driver.stop()
    bridge.destroy_node()


