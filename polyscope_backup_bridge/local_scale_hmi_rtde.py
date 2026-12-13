#!/usr/bin/env python3
"""
All-in-One Local Scale + HMI + PolyScope RTDE Runner (Zero-ROS2)

Runs directly on this laptop:
  1. Reads the ESP32 USB scale via `ScaleDriver` (or `--dummy-scale` for testing).
  2. Serves the Nuxt HMI WebSocket (`ws://0.0.0.0:8765`) and HTTP API (`http://0.0.0.0:9877`).
  3. Connects directly to UR10e (`192.168.50.101`) over RTDE (`REG_START=42`, `REG_ANGLE=42`,
     `REG_STATUS=42`), computes the calibrated pouring angle (with high-fill compensation),
     triggers the pour when an HMI/HTTP order arrives, and reports status back to the HMI.

Usage:
  python3 /home/mullai/fika/polyscope_backup_bridge/local_scale_hmi_rtde.py
  python3 /home/mullai/fika/polyscope_backup_bridge/local_scale_hmi_rtde.py --dry-run --dummy-scale
"""

import argparse
import asyncio
import math
import sys
import threading
import time
from pathlib import Path

BRIDGE_DIR = Path(__file__).resolve().parent
FIKA_DIR = BRIDGE_DIR.parent
if str(BRIDGE_DIR) not in sys.path:
    sys.path.insert(0, str(BRIDGE_DIR))
if str(FIKA_DIR) not in sys.path:
    sys.path.insert(0, str(FIKA_DIR))

try:
    from fika_autonomous_core.controller_lock import acquire_controller_lock, release_controller_lock
except ImportError:
    def acquire_controller_lock(*args, **kwargs):
        return True, "standalone"
    def release_controller_lock(*args, **kwargs):
        pass

from polyscope_rtde_runner import (
    ACK_TIMEOUT,
    ANGLE_OFFSET_DEG,
    CYCLE_TIMEOUT,
    KETTLE_EMPTY_WEIGHT_G,
    OVERSHOOT_COMPENSATION_ML,
    READY_TIMEOUT,
    REG_ANGLE,
    REG_START,
    REG_STATUS,
    STATUS_NAMES,
    UPDATE_INTERVAL,
    UR10E_IP,
    URSIM_IP,
    compute_pour_params,
)
from scale_hmi_bridge import ScaleHmiBridge


def run_local_rtde(
    bridge: ScaleHmiBridge,
    robot_ip: str,
    dry_run: bool = False,
    empty_kettle_g: float = KETTLE_EMPTY_WEIGHT_G,
    angle_offset_deg: float = ANGLE_OFFSET_DEG,
    overshoot_comp_ml: float = OVERSHOOT_COMPENSATION_ML,
):
    if not dry_run:
        try:
            from rtde_receive import RTDEReceiveInterface
            from rtde_io import RTDEIOInterface
        except ImportError as exc:
            raise SystemExit(
                "ERROR: 'ur_rtde' is not installed on this Python environment.\n"
                "Install it with:  pip install ur-rtde\n"
                f"(Details: {exc})"
            )

        print(f"[RTDE] Connecting to UR10e at {robot_ip}...")
        ur10e = RTDEReceiveInterface(robot_ip, frequency=25.0, use_upper_range_registers=True)
        robot_io = RTDEIOInterface(robot_ip, False, True)
        print("[RTDE] Connected to UR10e.")

        def monitor():
            if not ur10e.isConnected() or not robot_io.isConnected():
                raise ConnectionError("UR10e connection lost.")
            return ur10e.getOutputIntRegister(REG_STATUS)

        def wait_for_status(target_status: int, timeout: float):
            deadline = time.monotonic() + timeout
            saw_running_zero = False
            start_t = time.monotonic()
            poll_dt = min(0.05, UPDATE_INTERVAL)
            while time.monotonic() < deadline:
                loop_start = time.monotonic()
                status = monitor()
                running = ur10e.getRuntimeState() == 2
                if status == 0:
                    saw_running_zero = True
                if status == target_status and (target_status == 2 or running):
                    return
                # If PolyScope pulses DONE=2 faster than poll or loops directly back to READY=1 after >=5s
                if target_status == 2 and saw_running_zero and status == 1 and (time.monotonic() - start_t) >= 5.0:
                    return
                if target_status != 1 and not running:
                    raise RuntimeError("Robot program interrupted.")
                time.sleep(max(0.0, poll_dt - (time.monotonic() - loop_start)))
            raise TimeoutError(f"Timeout waiting for {STATUS_NAMES[target_status]}")
    else:
        ur10e = None
        robot_io = None

    print("[LocalRTDE] Ready. Waiting for orders from Nuxt HMI (ws://localhost:8765) or POST http://localhost:9877/order ...")
    while True:
        if not dry_run:
            print("\nWaiting for UR10e READY (status == 1)...")
            wait_for_status(1, READY_TIMEOUT)
            print("[RTDE] UR10e READY (status=1). Waiting for HMI order (ws://localhost:8765 or POST /order)...")
            bridge.update_robot_status("READY", "UR10e ready; waiting for HMI order")

        # Poll in-process bridge state until start == 1
        while True:
            snap = bridge.get_snapshot()
            if snap["start"] == 1:
                break
            time.sleep(0.05)

        order_id = snap["order_id"]
        quantity_ml = float(snap["quantity_ml"])
        gross_weight_g = float(snap["scale_raw_weight_g"])
        print(f"\n[Order Received] id={order_id} | quantity_ml={quantity_ml:.1f} | scale_raw={gross_weight_g:.1f} g")

        try:
            pouring_angle_deg = compute_pour_params(
                gross_weight_g,
                quantity_ml,
                empty_kettle_g=empty_kettle_g,
                angle_offset_deg=angle_offset_deg,
                overshoot_comp_ml=overshoot_comp_ml,
            )
        except ValueError as err:
            print(f"[Order Rejected] {err}")
            bridge.ack_order(order_id)
            bridge.update_robot_status("TASK_FAILED", str(err))
            continue

        pouring_angle_rad = math.radians(pouring_angle_deg)
        print(
            f"[Pour Params] net={(gross_weight_g - empty_kettle_g):.1f} g | "
            f"angle={pouring_angle_deg:.2f} deg (offset={angle_offset_deg:+.2f} deg, comp={overshoot_comp_ml:+.1f} ml)"
        )
        bridge.ack_order(order_id)

        if dry_run:
            print("[DRY-RUN] Skipping RTDE write. Simulating pour completion...")
            bridge.update_robot_status("EXECUTING", f"Dry-run pouring {quantity_ml:.0f} ml @ {pouring_angle_deg:.2f} deg")
            time.sleep(0.5)
            bridge.update_robot_status("DONE", "Dry-run order completed")
            continue

        if not (robot_io.setInputIntRegister(REG_START, 0) and robot_io.setInputDoubleRegister(REG_ANGLE, pouring_angle_rad)):
            raise RuntimeError("RTDE register pre-load failed.")

        if monitor() != 1 or ur10e.getRuntimeState() != 2:
            raise RuntimeError("Robot is no longer ready.")

        cycle_start = time.monotonic()
        if not robot_io.setInputIntRegister(REG_START, 1):
            raise RuntimeError("Failed to send RTDE start signal.")
        bridge.update_robot_status("EXECUTING", f"PolyScope executing {quantity_ml:.0f} ml pour")

        try:
            wait_for_status(0, ACK_TIMEOUT)
            if not robot_io.setInputIntRegister(REG_START, 0):
                raise RuntimeError("Failed to reset RTDE start signal.")

            wait_for_status(2, max(CYCLE_TIMEOUT, 180.0))
            cycle_time = time.monotonic() - cycle_start
            print(f"[DONE] Coffee sequence completed in {cycle_time:.2f} s")
            bridge.update_robot_status("DONE", f"Completed in {cycle_time:.2f} s")
        except Exception as exc:
            print(f"[RTDE Error] {exc}")
            bridge.update_robot_status("TASK_FAILED", str(exc))
            if isinstance(exc, ConnectionError):
                raise
            time.sleep(1.0)


def main():
    parser = argparse.ArgumentParser(description="All-in-One Local Scale + HMI + PolyScope RTDE Runner")
    parser.add_argument("--robot-ip", default=UR10E_IP, help=f"UR10e IP (default: {UR10E_IP})")
    parser.add_argument("--sim", action="store_true", help=f"Use URSim IP ({URSIM_IP})")
    parser.add_argument("--dry-run", action="store_true", help="Test without connecting to UR10e RTDE")
    parser.add_argument("--scale-port", default=None, help="ESP32 serial port (auto-detect if omitted)")
    parser.add_argument("--dummy-scale", action="store_true", help="Use simulated scale instead of serial")
    parser.add_argument("--initial-coffee", type=float, default=750.0, help="Initial net coffee (g) in dummy mode")
    parser.add_argument("--empty-kettle-g", type=float, default=KETTLE_EMPTY_WEIGHT_G, help="Empty kettle weight in grams")
    parser.add_argument("--angle-offset-deg", type=float, default=ANGLE_OFFSET_DEG, help="Tilt angle offset in deg")
    parser.add_argument("--overshoot-comp-ml", type=float, default=OVERSHOOT_COMPENSATION_ML, help="Overshoot compensation in ml")
    args = parser.parse_args()

    robot_ip = URSIM_IP if args.sim else args.robot_ip
    ok_lock, lock_msg = acquire_controller_lock(
        system_name="polyscope_backup",
        mode="dry_run" if args.dry_run else ("simulation" if args.sim else "physical"),
    )
    if not ok_lock:
        raise SystemExit(f"[ControllerLock] {lock_msg}")

    bridge = ScaleHmiBridge(
        scale_port=args.scale_port,
        dummy_scale=args.dummy_scale,
        initial_coffee_g=args.initial_coffee,
    )
    threading.Thread(target=lambda: asyncio.run(bridge.run_async()), daemon=True).start()
    time.sleep(0.3)

    try:
        run_local_rtde(
            bridge,
            robot_ip=robot_ip,
            dry_run=args.dry_run,
            empty_kettle_g=args.empty_kettle_g,
            angle_offset_deg=args.angle_offset_deg,
            overshoot_comp_ml=args.overshoot_comp_ml,
        )
    except KeyboardInterrupt:
        print("\n[LocalRTDE] Shutting down...")
    finally:
        release_controller_lock()
        bridge.stop()


if __name__ == "__main__":
    main()
