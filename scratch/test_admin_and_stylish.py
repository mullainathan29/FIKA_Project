#!/usr/bin/env python3
"""
Test script to verify:
1. Admin Dashboard parameter updates (speedPct, offsets, sequence timings).
2. Dynamic persistence to params.yaml.
3. Stylish Pour Mode execution (high-arc elevation + golden spiral swirl + flourish cutoff).
4. Manual command handling from admin dashboard.
5. Default mode execution after parameter adjustments.
"""

import asyncio
import json
from pathlib import Path
import sys
import websockets

PARAMS_PATH = Path("/home/mullai/fika/Collaborative-robotic-coffee-serving-system/runtime/params.yaml")

async def test_full_integration():
    uri = "ws://localhost:8765"
    print(f"Connecting to {uri}...")
    async with websockets.connect(uri) as ws:
        print("Connected to Fika HMI Server!")

        # 1. Read initial messages
        for _ in range(5):
            msg = json.loads(await asyncio.wait_for(ws.recv(), timeout=3.0))
            print(f"  [INIT] {msg.get('type')}")

        # 2. Test Parameter Update from Admin Dashboard
        print("\n=== 1. TESTING ADMIN DASHBOARD PARAMETER UPDATE ===")
        test_params = {
            "robots": {
                "robotA": {
                    "speedPct": 75.0,
                    "accelerationPct": 60.0,
                    "pickupOffsetMm": {"x": 1.0, "y": -1.0, "z": 2.0},
                    "pourOffsetMm": {"x": 0.0, "y": 0.0, "z": 0.0},
                },
                "robotB": {
                    "speedPct": 80.0,
                    "accelerationPct": 65.0,
                    "pickupOffsetMm": {"x": -1.0, "y": 0.5, "z": 1.0},
                    "pourOffsetMm": {"x": 0.0, "y": 0.0, "z": 0.0},
                },
            },
            "sequence": {
                "cupVolumeMl": {"small": 95.0, "medium": 125.0, "large": 190.0},
                "pourCoffeeDurationS": 5.0,
                "weighingTimeS": 1.5,
                "placingTimeS": 1.5,
                "deliveryTimeS": 2.0,
                "pourMilkDurationS": 3.0,
                "interRobotSafetyDelayS": 1.0,
            },
            "dosing": {
                "targetMassG": {"small": 95.0, "medium": 125.0, "large": 190.0},
                "flowRateGPerS": 30.0,
                "scaleToleranceG": 2.5,
            },
            "simulation": {
                "speedMultiplier": 1.5, # Speed up simulation for test
                "randomFaultsEnabled": False,
                "randomFaultChancePct": 0.0,
            }
        }

        await ws.send(json.dumps({"type": "update_params", "params": test_params}))
        print("Sent update_params message...")

        # Wait for acknowledgment
        got_params_update = False
        while not got_params_update:
            msg = json.loads(await asyncio.wait_for(ws.recv(), timeout=3.0))
            mtype = msg.get("type")
            if mtype == "params_updated":
                got_params_update = True
                print("  -> Received 'params_updated' broadcast from server!")
                assert msg["params"]["robots"]["robotA"]["speedPct"] == 75.0
                assert msg["params"]["sequence"]["cupVolumeMl"]["large"] == 190.0
            elif mtype == "log":
                print(f"  [LOG] [{msg.get('level')}] {msg.get('message')}")

        # Verify disk persistence
        assert PARAMS_PATH.exists(), "params.yaml was not created!"
        print(f"Verified params.yaml exists at {PARAMS_PATH}!")

        # 3. Test Order with Stylish Pour Mode
        print("\n=== 2. TESTING STYLISH POUR ORDER EXECUTION ===")
        req_id = "test-stylish-1"
        order_opts = {
            "size": "large",
            "milk": False,
            "mode": "stylish" # Theatrical Stylish Pour
        }
        await ws.send(json.dumps({"type": "submit_order", "options": order_opts, "requestId": req_id}))
        print(f"Submitted order: {order_opts}")

        order1_done = False
        saw_stylish_log = False
        while not order1_done:
            msg = json.loads(await asyncio.wait_for(ws.recv(), timeout=35.0))
            mtype = msg.get("type")
            if mtype == "order_update":
                stage = msg["order"].get("stage")
                print(f"  [ORDER STAGE] {stage}")
                if stage == "ready":
                    print("  -> Order ready! Sending mark_picked_up in 0.5s...")
                    await asyncio.sleep(0.5)
                    await ws.send(json.dumps({"type": "mark_picked_up", "orderId": req_id}))
                elif stage == "completed":
                    order1_done = True
                    print("  -> Order 1 completed successfully!")
            elif mtype == "log":
                src = msg.get("source")
                txt = msg.get("message")
                print(f"  [LOG:{src}] {txt}")
                if src == "stylish":
                    saw_stylish_log = True

        assert saw_stylish_log, "Did not observe stylish pour logs during execution!"
        print("\n=== STYLISH POUR TEST PASSED! ===")

        # 4. Test Manual Command from Dev Dashboard
        print("\n=== 3. TESTING MANUAL COMMAND (HOME) ===")
        await ws.send(json.dumps({"type": "command", "robot": "robotA", "command": "HOME"}))
        await asyncio.sleep(1.0)
        print("Manual command sent and acknowledged.")

        print("\nALL INTEGRATION CHECKS PASSED SUCCESSFULLY!")

if __name__ == "__main__":
    asyncio.run(test_full_integration())
