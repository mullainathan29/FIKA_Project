#!/usr/bin/env python3
"""
FIKA Main Autonomous External Control CLI Evaluation Runner

Connects to the running FIKA Main Autonomous Server (launch_fika_main.sh -> ws://localhost:8765)
and lets you run repeated 90 ml / 120 ml evaluation trials from the terminal (either
interactive or automated batch `--doses 90 120 90`), while `rviz_hmi_server.py`
logs every trial automatically to `/home/mullai/fika/autonomous_evaluation_log.csv`.
"""

import argparse
import asyncio
import json
import sys
import time
from pathlib import Path

FIKA_DIR = Path(__file__).resolve().parents[1]
VENV_PKGS = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_PKGS.exists() and str(VENV_PKGS) not in sys.path:
    sys.path.insert(0, str(VENV_PKGS))

import websockets


async def wait_until_ready(ws, timeout_s: float = 15.0) -> dict:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = await asyncio.wait_for(ws.recv(), timeout=5.0)
        msg = json.loads(raw)
        if msg.get("type") == "system_state" and msg.get("customer_view") == "READY":
            return msg
    raise TimeoutError("Timed out waiting for autonomous server READY state.")


async def run_single_dose(ws, dose_ml: int):
    size_map = {90: "small", 120: "medium", 180: "large"}
    size = size_map[dose_ml]
    req_id = f"cli-{int(time.time() * 1000)}"
    await ws.send(json.dumps({"type": "submit_order", "requestId": req_id, "options": {"size": size}}))

    order_id = None
    last_stage = None
    while True:
        raw = await ws.recv()
        msg = json.loads(raw)
        mtype = msg.get("type")
        if mtype == "command_ack" and msg.get("command") == "submit_order":
            if not msg.get("ok"):
                print(f"[REJECTED] {msg.get('message')}")
                return False
            order_id = msg.get("orderId")
            print(f"[ACCEPTED] {order_id} ({dose_ml} ml)")
        elif mtype == "system_state":
            view = msg.get("customer_view")
            ao = msg.get("active_order") or {}
            stage = ao.get("stage")
            if stage and stage != last_stage:
                last_stage = stage
                print(f"  -> {view} ({ao.get('progress_label', stage)})")
            if view == "COMPLETED":
                print(f"[COMPLETED] {order_id} in {ao.get('elapsed_seconds')} s — waiting 5s reset...")
            elif view == "FAILED":
                print(f"[FAILED] {order_id}: {ao.get('faultReason')}")
                return False
            elif view == "READY" and last_stage == "completed":
                return True
        elif mtype == "system_telemetry" and last_stage == "completed":
            hist = msg.get("order_history") or []
            if hist and hist[-1].get("order_id") == order_id:
                last = hist[-1]
                sc = msg.get("scale") or {}
                print(
                    f"  [Metrics] angle={sc.get('pour_angle_deg')}° | "
                    f"pre={sc.get('pre_pour_mass_g')}g | post={sc.get('post_pour_mass_g')}g | "
                    f"dispensed={last.get('dispensed_g')}g | err={last.get('error_g')}g | "
                    f"cycle={last.get('duration_s')}s"
                )


async def async_main(args):
    async with websockets.connect(args.ws_url) as ws:
        print(f"[Connected] {args.ws_url}")
        if args.profile:
            await ws.send(json.dumps({"type": "set_trajectory_profile", "profile": args.profile}))
            print(f"[Profile] Requested '{args.profile}'")

        if args.doses:
            for idx, d in enumerate(args.doses, 1):
                print(f"\n=== Trial {idx}/{len(args.doses)}: {d} ml ===")
                await wait_until_ready(ws, timeout_s=30.0)
                ok = await run_single_dose(ws, d)
                if not ok:
                    print("[Batch] Stopping batch on failure/rejection.")
                    break
            print(f"\nResults logged to: {FIKA_DIR / 'autonomous_evaluation_log.csv'}")
            return

        while True:
            cmd = input("\nEnter dose [90 | 120 | profile <name> | q]: ").strip().lower()
            if cmd in ("q", "quit", "exit"):
                break
            if cmd.startswith("profile "):
                prof = cmd.split(None, 1)[1].strip()
                await ws.send(json.dumps({"type": "set_trajectory_profile", "profile": prof}))
                print(f"[Profile] Requested '{prof}'")
                continue
            if cmd not in ("90", "120"):
                print("Enter 90 or 120 (or 'profile balanced/fastest/coordinated', or 'q').")
                continue
            await run_single_dose(ws, int(cmd))


def main():
    parser = argparse.ArgumentParser(description="FIKA Main Autonomous CLI Evaluation Runner")
    parser.add_argument("--ws-url", default="ws://localhost:8765", help="Supervisor WebSocket URL")
    parser.add_argument("--profile", default=None, choices=["baseline", "conservative", "balanced", "fastest", "coordinated"], help="Set trajectory profile before running")
    parser.add_argument("--doses", type=int, nargs="+", choices=[90, 120], default=None, help="Run sequential batch of doses (e.g. --doses 90 120 90)")
    args = parser.parse_args()
    asyncio.run(async_main(args))


if __name__ == "__main__":
    main()
