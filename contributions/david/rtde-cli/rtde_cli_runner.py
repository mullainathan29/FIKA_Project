#!/usr/bin/env python3
"""
FIKA Standalone RTDE + ESP32 Scale CLI Evaluation Script (for David)

Connects directly to:
  1. ESP32 USB Weight Scale (via ScaleDriver)
  2. UR10e PolyScope RTDE (REG_START=42, REG_ANGLE=42, REG_STATUS=42)

Instead of an HMI, accepts command-line dose input (90 or 120 ml) either via:
  - Interactive prompt:  python3 rtde_cli_runner.py
  - One-shot CLI flag:   python3 rtde_cli_runner.py --dose 90
  - Offline dry-run:     python3 rtde_cli_runner.py --dry-run --dummy-scale --dose 120
"""

import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

from pouring_math import (
    ANGLE_OFFSET_DEG,
    KETTLE_EMPTY_WEIGHT_G,
    OVERSHOOT_COMPENSATION_ML,
    compute_pour_params,
)
from scale_driver import ScaleDriver

UR10E_IP = "192.168.50.101"
URSIM_IP = "172.17.0.2"

REG_START = 42
REG_ANGLE = 42
REG_STATUS = 42

READY_TIMEOUT = 60.0
ACK_TIMEOUT = 5.0
CYCLE_TIMEOUT = 180.0
POLL_DT = 0.05

STATUS_NAMES = {0: "RUNNING/BUSY", 1: "READY", 2: "DONE"}


def log_evaluation_row(csv_path: Path, row: dict):
    write_header = not csv_path.exists()
    with open(csv_path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        if write_header:
            writer.writeheader()
        writer.writerow(row)


def main():
    parser = argparse.ArgumentParser(description="FIKA Standalone RTDE + ESP32 Scale CLI Evaluation")
    parser.add_argument("--robot-ip", default=UR10E_IP, help=f"UR10e IP (default: {UR10E_IP})")
    parser.add_argument("--sim", action="store_true", help=f"Use URSim IP ({URSIM_IP})")
    parser.add_argument("--dry-run", action="store_true", help="Test without connecting to UR10e RTDE")
    parser.add_argument("--scale-port", default=None, help="ESP32 serial port (e.g. /dev/ttyACM0 or COM3)")
    parser.add_argument("--dummy-scale", action="store_true", help="Use simulated scale instead of USB serial")
    parser.add_argument("--initial-coffee", type=float, default=750.0, help="Initial net coffee (g) in dummy mode")
    parser.add_argument("--empty-kettle-g", type=float, default=KETTLE_EMPTY_WEIGHT_G, help="Empty kettle weight (g)")
    parser.add_argument("--angle-offset-deg", type=float, default=ANGLE_OFFSET_DEG, help="Tilt offset in deg")
    parser.add_argument("--overshoot-comp-ml", type=float, default=OVERSHOOT_COMPENSATION_ML, help="Overshoot comp (ml)")
    parser.add_argument("--dose", type=int, choices=[90, 120], default=None, help="Run one-shot pour (90 or 120 ml) and exit")
    parser.add_argument("--log-csv", default="evaluation_log.csv", help="CSV file to log pouring trials")
    args = parser.parse_args()

    robot_ip = URSIM_IP if args.sim else args.robot_ip
    csv_path = Path(args.log_csv)

    print("=" * 66)
    print("  FIKA STANDALONE RTDE + ESP32 SCALE CLI EVALUATOR")
    print("=" * 66)

    scale = ScaleDriver(port=args.scale_port, dummy_mode=args.dummy_scale)
    scale.empty_kettle_mass_g = float(args.empty_kettle_g)

    if args.dummy_scale:
        scale.refill_kettle(args.initial_coffee)
    else:
        print("[Scale] Waiting for valid measurement...")
        deadline = time.monotonic() + 10.0

        while time.monotonic() < deadline:
            if (
                scale.connected
                and scale.hw_mass_g is not None
                and time.time() - scale.last_read_time < 2.0
            ):
                break
            time.sleep(0.1)
        else:
            status = scale.get_status()
            scale.stop()
            raise SystemExit(f"[Scale] ERROR: {status}")
    print(f"[Scale] Connected={scale.connected or scale.dummy_mode} | Port={scale.active_port or 'dummy'} | Mass={scale.read_mass_g():.1f} g")

    if not args.dry_run:
        try:
            from rtde_receive import RTDEReceiveInterface
            from rtde_io import RTDEIOInterface
        except ImportError as exc:
            scale.stop()
            raise SystemExit(f"ERROR: 'ur_rtde' is not installed. Run: pip install ur-rtde\n({exc})")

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
            saw_zero = False
            start_t = time.monotonic()
            while time.monotonic() < deadline:
                t0 = time.monotonic()
                st = monitor()
                running = ur10e.getRuntimeState() == 2
                if st == 0:
                    saw_zero = True
                if st == target_status and (target_status == 2 or running):
                    return
                if target_status == 2 and saw_zero and st == 1 and (time.monotonic() - start_t) >= 5.0:
                    return
                if target_status != 1 and not running:
                    raise RuntimeError("PolyScope program stopped/interrupted.")
                time.sleep(max(0.0, POLL_DT - (time.monotonic() - t0)))
            raise TimeoutError(f"Timeout waiting for {STATUS_NAMES[target_status]}")
    else:
        ur10e = None
        robot_io = None
        print("[RTDE] Dry-run mode (no physical robot connection).")

    trial_num = 0
    try:
        while True:
            if not args.dry_run:
                print("\n[RTDE] Waiting for UR10e READY (REG_STATUS == 1)...")
                wait_for_status(1, READY_TIMEOUT)
                print("[RTDE] UR10e READY.")

            if args.dose is not None:
                cmd = str(args.dose)
            else:
                cmd = input("\nEnter coffee dose [90 | 120 | status | tare | q]: ").strip().lower()

            if cmd in ("q", "quit", "exit"):
                break
            if cmd == "status":
                g = scale.read_mass_g()
                print(f"[Scale] Gross={g:.1f} g | Empty={args.empty_kettle_g:.1f} g | Net={g - args.empty_kettle_g:.1f} g")
                continue
            if cmd == "tare":
                scale.tare()
                print(f"[Scale] Tared. Current reading={scale.read_mass_g():.1f} g")
                continue
            if cmd not in ("90", "120"):
                print("Please enter 90 or 120 (or status / tare / q).")
                continue

            dose_ml = float(cmd)
            pre_gross_g = float(scale.read_mass_g())
            pre_net_g = pre_gross_g - float(args.empty_kettle_g)

            try:
                angle_deg = compute_pour_params(
                    pre_gross_g,
                    dose_ml,
                    empty_kettle_g=args.empty_kettle_g,
                    angle_offset_deg=args.angle_offset_deg,
                    overshoot_comp_ml=args.overshoot_comp_ml,
                )
            except ValueError as err:
                print(f"[Rejected] {err}")
                if args.dose is not None:
                    break
                continue

            angle_rad = math.radians(angle_deg)
            trial_num += 1
            print(
                f"[Trial #{trial_num}] Dose={dose_ml:.0f} ml | PreGross={pre_gross_g:.1f} g | "
                f"Net={pre_net_g:.1f} g | Angle={angle_deg:.2f} deg (offset={args.angle_offset_deg:+.2f} deg)"
            )

            if args.dry_run:
                t0 = time.monotonic()
                scale.coffee_mass_g = max(0.0, scale.coffee_mass_g - dose_ml)
                scale.live_mass_g = scale.empty_kettle_mass_g + scale.coffee_mass_g
                time.sleep(0.3)
                cycle_s = time.monotonic() - t0
                post_gross_g = float(scale.read_mass_g())
            else:
                if not (robot_io.setInputIntRegister(REG_START, 0) and robot_io.setInputDoubleRegister(REG_ANGLE, angle_rad)):
                    raise RuntimeError("RTDE register pre-load failed.")
                if monitor() != 1 or ur10e.getRuntimeState() != 2:
                    raise RuntimeError("UR10e no longer READY.")
                t0 = time.monotonic()
                if not robot_io.setInputIntRegister(REG_START, 1):
                    raise RuntimeError("Failed to set REG_START=1.")
                wait_for_status(0, ACK_TIMEOUT)
                robot_io.setInputIntRegister(REG_START, 0)
                wait_for_status(2, CYCLE_TIMEOUT)
                cycle_s = time.monotonic() - t0
                time.sleep(0.5)
                post_gross_g = float(scale.read_mass_g())

            dispensed_g = pre_gross_g - post_gross_g
            print(f"[Completed] Cycle={cycle_s:.2f} s | PostGross={post_gross_g:.1f} g | Dispensed={dispensed_g:.1f} g")
            log_evaluation_row(csv_path, {
                "timestamp": datetime.now().isoformat(timespec="seconds"),
                "trial": trial_num,
                "mode": "dry_run" if args.dry_run else "physical",
                "dose_ml": dose_ml,
                "pre_gross_g": round(pre_gross_g, 2),
                "pre_net_g": round(pre_net_g, 2),
                "angle_deg": round(angle_deg, 2),
                "post_gross_g": round(post_gross_g, 2),
                "dispensed_g": round(dispensed_g, 2),
                "cycle_time_s": round(cycle_s, 2),
            })

            if args.dose is not None:
                break
    except KeyboardInterrupt:
        print("\n[CLI] Interrupted by user.")
    finally:
        scale.stop()


if __name__ == "__main__":
    main()
