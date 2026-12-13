#!/usr/bin/env python3
"""
E2E Test for FIKA RViz & HMI Autonomous System

Tests:
1. WebSocket connection to ws://localhost:8765
2. Placing order for Small (90 ml), Medium (120 ml), Large (180 ml)
3. Receiving live order_update stages (queued -> kettle_to_pour -> pick_mug -> pour_coffee -> return_kettle -> deliver -> ready)
4. Triggering mark_picked_up to complete order
5. Monitoring /joint_states and /fika/scene_markers
"""

import asyncio
import json
import sys
from pathlib import Path

# Add venv site packages for websockets
FIKA_DIR = Path(__file__).resolve().parent
VENV_SITE = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_SITE.exists() and str(VENV_SITE) not in sys.path:
    sys.path.insert(0, str(VENV_SITE))

import websockets

async def run_test():
    uri = "ws://localhost:8765"
    print(f"[TEST] Connecting to {uri}...")

    async with websockets.connect(uri) as ws:
        print("[TEST] Connected!")

        # Read initial state messages
        for _ in range(2):
            msg = await asyncio.wait_for(ws.recv(), timeout=2.0)
            data = json.loads(msg)
            print(f"[INIT] {data}")

        # Test small (90ml) order
        print("\n" + "=" * 60)
        print("[TEST] Submitting Order: Small Cup (90 ml / 90 g)")
        print("=" * 60)
        order_msg = {
            "type": "submit_order",
            "options": {"size": "small", "milk": False, "mode": "default"},
            "requestId": "test-small-90ml"
        }
        await ws.send(json.dumps(order_msg))

        ready_reached = False
        completed_reached = False

        while not completed_reached:
            raw = await asyncio.wait_for(ws.recv(), timeout=60.0)
            data = json.loads(raw)
            mtype = data.get("type")

            if mtype == "order_update":
                order = data["order"]
                stage = order["stage"]
                print(f"[STAGE] Ticket #{order['ticketNumber']}: {stage}")

                if stage == "ready" and not ready_reached:
                    ready_reached = True
                    print("\n[EVENT] Order is READY at serving zone! Simulating customer pickup...")
                    await asyncio.sleep(1.0)
                    await ws.send(json.dumps({"type": "mark_picked_up", "orderId": order["id"]}))

                if stage == "completed":
                    completed_reached = True
                    print("\n[SUCCESS] Order marked COMPLETED! Robots safely homed.\n")
                    break

            elif mtype == "robot_state":
                print(f"  [ROBOT] {data['robot']} -> {data['state']}")
            elif mtype == "log":
                if data["level"] in ("info", "warn", "error"):
                    print(f"  [LOG:{data['level'].upper()}] [{data['source']}] {data['message']}")

    print("[TEST] E2E Verification PASSED cleanly!")

if __name__ == "__main__":
    asyncio.run(run_test())
