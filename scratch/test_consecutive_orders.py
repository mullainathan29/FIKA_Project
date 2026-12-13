import asyncio
import json
import sys
import websockets

async def test_two_orders():
    uri = "ws://localhost:8765"
    print("Connecting to ws://localhost:8765...")
    async with websockets.connect(uri) as ws:
        print("Connected!")

        # Drain initial backlog briefly
        await asyncio.sleep(0.5)
        while True:
            try:
                msg = await asyncio.wait_for(ws.recv(), timeout=0.2)
                data = json.loads(msg)
                print("  [INIT]", data.get("type"))
            except asyncio.TimeoutError:
                break

        # ========================================================
        # SUBMIT ORDER 1
        # ========================================================
        print("\n=== SUBMITTING ORDER 1 (Small) ===")
        await ws.send(json.dumps({
            "type": "submit_order",
            "options": {"size": "small", "milk": False, "mode": "default"},
            "requestId": "test-ord-1"
        }))

        order1_done = False
        while not order1_done:
            msg = await ws.recv()
            data = json.loads(msg)
            mtype = data.get("type")
            if mtype == "order_update":
                stage = data["order"].get("stage")
                print(f"  [ORDER 1 STAGE] {stage}")
                if stage == "ready":
                    print("  -> Order 1 ready! Sending mark_picked_up in 1 sec...")
                    await asyncio.sleep(1.0)
                    await ws.send(json.dumps({"type": "mark_picked_up", "orderId": "test-ord-1"}))
                elif stage == "completed":
                    print("  -> Order 1 completed successfully!")
                    order1_done = True
            elif mtype == "log":
                print(f"  [LOG] [{data.get('level')}] {data.get('message')}")

        print("\nWaiting 2 seconds between orders...")
        await asyncio.sleep(2.0)

        # ========================================================
        # SUBMIT ORDER 2
        # ========================================================
        print("\n=== SUBMITTING ORDER 2 (Medium) ===")
        await ws.send(json.dumps({
            "type": "submit_order",
            "options": {"size": "medium", "milk": False, "mode": "default"},
            "requestId": "test-ord-2"
        }))

        order2_timeout = 65.0
        start_t = asyncio.get_event_loop().time()
        while asyncio.get_event_loop().time() - start_t < order2_timeout:
            try:
                msg = await asyncio.wait_for(ws.recv(), timeout=6.0)
                data = json.loads(msg)
                mtype = data.get("type")
                if mtype == "order_update":
                    stage = data["order"].get("stage")
                    print(f"  [ORDER 2 STAGE] {stage}")
                    if stage == "ready":
                        print("  -> Order 2 ready! Sending mark_picked_up in 1 sec...")
                        await asyncio.sleep(1.0)
                        await ws.send(json.dumps({"type": "mark_picked_up", "orderId": "test-ord-2"}))
                    elif stage == "completed":
                        print("  -> Order 2 completed successfully! TEST PASSED!")
                        return True
                elif mtype == "log":
                    print(f"  [LOG] [{data.get('level')}] {data.get('message')}")
            except asyncio.TimeoutError:
                print("  [WARN] No message for 6s, still waiting...")

        print("ERROR: Order 2 timed out or froze!")
        return False

if __name__ == "__main__":
    success = asyncio.run(test_two_orders())
    sys.exit(0 if success else 1)
