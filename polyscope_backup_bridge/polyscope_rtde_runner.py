#!/usr/bin/env python3
"""
Standalone PolyScope RTDE Runner (Zero-ROS2 Backup Plan)

Subscribes to `scale_hmi_bridge.py` over the local network via `ScaleHmiSubscriber`
to receive:
  - start (0/1 HMI order trigger)
  - quantity_ml (ordered coffee volume in ml)
  - scale_raw_weight_g (live gross scale reading in grams)

Triggers UR10e via RTDE registers (REG_START=42, REG_ANGLE=42, REG_STATUS=42),
while UR10e triggers UR10 via Digital I/O in PolyScope.
"""

import argparse
import math
import time

from colleague_client import ScaleHmiSubscriber

# ============================================================
# CONFIGURATION
# ============================================================

URSIM_IP = "172.17.0.2"
UR10E_IP = "192.168.50.101"
BRIDGE_IP = "192.168.50.7"

UPDATE_INTERVAL = 0.2  # seconds

# RTDE registers
REG_START = 42
REG_ANGLE = 42
REG_STATUS = 42

READY_TIMEOUT = 60.0
ACK_TIMEOUT = 5.0
CYCLE_TIMEOUT = 120.0

STATUS_NAMES = {
    0: "NOT READY / RUNNING",
    1: "READY",
    2: "DONE",
}

# ============================================================
# POURING CONFIGURATION
# ============================================================

KETTLE_EMPTY_WEIGHT_G = 629.0
LIQUID_DENSITY = 1.0  # g/ml
MIN_RESIDUAL_VOLUME_ML = 50.0
ANGLE_OFFSET_DEG = -1.8            # Calibrated 03.12.2026: -1.8 deg deeper tilt (120ml -> 125g gross)
OVERSHOOT_COMPENSATION_ML = 0.0    # Subtracted from requested pour before table lookup

# High-fill angle backoff anchors: (start_volume_ml, backoff_deg)
# Positive reduces negative tilt to prevent narrow-neck surge/slosh above 825 ml
HIGH_FILL_BACKOFF_ANCHORS = [
    (825.0,  0.00),
    (910.0,  3.00),
    (965.0,  6.20),
    (1000.0, 6.50),
]

# Smooth monotonic angle correction anchors: (target_remaining_ml, correction_deg)
# Calibrated for 90 ml / 120 ml pours across the 180 ml .. 965 ml range
MID_FILL_CORR_ANCHORS = [
    (180.0, -5.10),
    (285.0, -4.20),
    (405.0, -3.00),
    (540.0, -3.00),
    (665.0, -2.60),
    (730.0, -0.35),
    (800.0,  0.00),
]

# LOOKUP TABLE V2 - 26.11.2026 (Remaining liquid [ml] : Pour angle [deg])
LOOKUP_TABLE = {
    1000:  44.68,
     975:  48.01,
     950:  50.95,
     925:  52.29,
     900:  53.63,
     875:  54.97,
     850:  56.30,
     825:  57.20,
     800:  57.93,
     775:  58.66,
     750:  59.39,
     725:  60.12,
     700:  60.84,
     675:  61.57,
     650:  62.30,
     625:  63.40,
     600:  64.90,
     575:  66.41,
     550:  67.91,
     525:  69.41,
     500:  70.91,
     475:  72.42,
     450:  73.92,
     425:  75.42,
     400:  76.92,
     375:  78.43,
     350:  79.93,
     325:  81.58,
     300:  83.39,
     275:  85.20,
     250:  87.00,
     225:  88.81,
     200:  90.62,
     175:  92.43,
     150:  94.71,
     125:  97.07,
     100:  99.44,
      75: 101.80,
      50: 104.16,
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


def _interp_anchors(x: float, anchors) -> float:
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


def run_rtde_loop(
    bridge_host: str,
    bridge_port: int,
    robot_ip: str,
    dry_run: bool = False,
    empty_kettle_g: float = KETTLE_EMPTY_WEIGHT_G,
    angle_offset_deg: float = ANGLE_OFFSET_DEG,
    overshoot_comp_ml: float = OVERSHOOT_COMPENSATION_ML,
):
    sub = ScaleHmiSubscriber(host=bridge_host, port=bridge_port)
    print(f"[Subscriber] Connecting to Scale/HMI bridge at {bridge_host}:{bridge_port}...")

    if not dry_run:
        from rtde_receive import RTDEReceiveInterface
        from rtde_io import RTDEIOInterface

        print(f"[RTDE] Connecting to UR10e at {robot_ip}...")
        ur10e = RTDEReceiveInterface(robot_ip, frequency=25.0, use_upper_range_registers=True)
        robot_io = RTDEIOInterface(robot_ip, False, True)
        print("[RTDE] Connection established.")

        def monitor():
            if not ur10e.isConnected() or not robot_io.isConnected():
                raise ConnectionError("UR10e connection lost.")
            return ur10e.getOutputIntRegister(REG_STATUS)

        def wait_for_status(target_status, timeout):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                loop_start = time.monotonic()
                status = monitor()
                running = ur10e.getRuntimeState() == 2
                if status == target_status and (target_status == 2 or running):
                    return
                if target_status != 1 and not running:
                    raise RuntimeError("Robot program interrupted.")
                time.sleep(max(0.0, UPDATE_INTERVAL - (time.monotonic() - loop_start)))
            raise TimeoutError(f"Timeout waiting for {STATUS_NAMES[target_status]}")
    else:
        ur10e = None
        robot_io = None

    try:
        while True:
            if not dry_run:
                print("\nWaiting for UR10e READY (status == 1)...")
                wait_for_status(1, READY_TIMEOUT)
                print("[RTDE] UR10e READY (status=1). Waiting for HMI order trigger (start == 1)...")
                sub.report_status("READY", "UR10e ready; waiting for HMI order trigger")

            print("Waiting for HMI order trigger (start == 1)...")
            order = sub.wait_for_order(timeout_s=None)
            if order is None:
                continue
            start, quantity_ml, gross_weight_g, order_id = order
            print(f"\n[Order Received] id={order_id} | start={start} | quantity_ml={quantity_ml:.1f} | raw={gross_weight_g:.1f} g")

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
                sub.ack_order(order_id)
                sub.report_status("TASK_FAILED", str(err))
                continue

            pouring_angle_rad = math.radians(pouring_angle_deg)
            print(
                f"[Pour Params] net={(gross_weight_g - empty_kettle_g):.1f} g | "
                f"angle={pouring_angle_deg:.2f} deg (offset={angle_offset_deg:+.2f} deg, "
                f"comp={overshoot_comp_ml:+.1f} ml)"
            )
            sub.ack_order(order_id)

            if dry_run:
                print("[DRY-RUN] Would write RTDE REG_ANGLE and pulse REG_START=1 -> 0.")
                sub.report_status("EXECUTING", f"Dry-run pouring {quantity_ml:.0f} ml @ {pouring_angle_deg:.2f} deg")
                time.sleep(1.0)
                sub.report_status("DONE", "Dry-run order completed")
                continue

            if not (robot_io.setInputIntRegister(REG_START, 0) and robot_io.setInputDoubleRegister(REG_ANGLE, pouring_angle_rad)):
                raise RuntimeError("RTDE register pre-load failed.")

            if monitor() != 1 or ur10e.getRuntimeState() != 2:
                raise RuntimeError("Robot is no longer ready.")

            cycle_start = time.monotonic()
            if not robot_io.setInputIntRegister(REG_START, 1):
                raise RuntimeError("Failed to send RTDE start signal.")
            sub.report_status("EXECUTING", f"PolyScope executing {quantity_ml:.0f} ml pour")

            wait_for_status(0, ACK_TIMEOUT)
            if not robot_io.setInputIntRegister(REG_START, 0):
                raise RuntimeError("Failed to reset RTDE start signal.")

            wait_for_status(2, CYCLE_TIMEOUT)
            cycle_time = time.monotonic() - cycle_start
            print(f"[DONE] Coffee sequence completed in {cycle_time:.2f} s")
            sub.report_status("DONE", f"Completed in {cycle_time:.2f} s")
    except KeyboardInterrupt:
        print("\nMonitoring interrupted.")
    finally:
        sub.close()


def main():
    parser = argparse.ArgumentParser(description="Standalone PolyScope RTDE Runner with Scale+HMI Subscription")
    parser.add_argument("--bridge-host", default=BRIDGE_IP, help=f"IP of PC running scale_hmi_bridge.py (default: {BRIDGE_IP})")
    parser.add_argument("--bridge-port", type=int, default=9876, help="TCP stream port (default: 9876)")
    parser.add_argument("--robot-ip", default=UR10E_IP, help=f"UR10e IP (default: {UR10E_IP}, or 172.17.0.2 for URSim)")
    parser.add_argument("--sim", action="store_true", help="Use URSim IP (172.17.0.2)")
    parser.add_argument("--dry-run", action="store_true", help="Test subscription + angle math without connecting to UR10e")
    parser.add_argument("--empty-kettle-g", type=float, default=KETTLE_EMPTY_WEIGHT_G, help="Empty kettle weight in grams")
    parser.add_argument("--angle-offset-deg", type=float, default=ANGLE_OFFSET_DEG, help="Tilt angle offset in deg (+ reduces negative tilt)")
    parser.add_argument("--overshoot-comp-ml", type=float, default=OVERSHOOT_COMPENSATION_ML, help="Dynamic overshoot compensation in ml")
    args = parser.parse_args()

    robot_ip = URSIM_IP if args.sim else args.robot_ip
    run_rtde_loop(
        args.bridge_host,
        args.bridge_port,
        robot_ip,
        dry_run=args.dry_run,
        empty_kettle_g=args.empty_kettle_g,
        angle_offset_deg=args.angle_offset_deg,
        overshoot_comp_ml=args.overshoot_comp_ml,
    )


if __name__ == "__main__":
    main()
