#!/usr/bin/env python3
"""
FIKA Workcell - Interactive Real-Robot Step & Commissioning Console

Connects to the running rviz_hmi_server WebSocket (ws://localhost:8765) so you can
safely step through physical robot execution one serialized step at a time, submit
a test order, inspect live logs/state, or trigger a software stop from the terminal.
"""

import asyncio
import json
import sys
from pathlib import Path

FIKA_DIR = Path(__file__).resolve().parents[1]
VENV_SITE_PACKAGES = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_SITE_PACKAGES.exists() and str(VENV_SITE_PACKAGES) not in sys.path:
    sys.path.append(str(VENV_SITE_PACKAGES))

import websockets


PRINT_HELP = """
========================================================================
       FIKA REAL-ROBOT COMMISSIONING & STEP-BY-STEP CONSOLE
========================================================================
  [Enter] or n   -> Advance to NEXT STEP (send 'step_proceed')
  o              -> Submit 90ml Cup-1 test order
  o120 / o180    -> Submit 120ml / 180ml test order
  h1 / h2        -> Manual HOME UR10e (Robot A) / UR10 (Robot B)
  step on / off  -> Enable or disable step-by-step pause mode
  e / stop       -> Software fault / STOP trigger
  clear          -> Clear fault state
  ?              -> Show this command list
  q              -> Quit console (leaves ROS 2 / RViz running)
========================================================================
"""


async def receiver(ws):
    async for raw in ws:
        try:
            msg = json.loads(raw)
        except Exception:
            continue
        mtype = msg.get("type")
        if mtype == "system_state":
            state = msg.get("state")
            details = msg.get("details", "")
            print(f"\n[STATE] {state}: {details}")
            if state == "STEP_PAUSED":
                print(">>> Press [Enter] (or type 'n') when clear to proceed to next step <<<")
        elif mtype == "step_paused":
            print(f"\n[STEP PAUSED] {msg.get('step', '')}")
            print(">>> Press [Enter] (or type 'n') when clear to proceed <<<")
        elif mtype == "order_update":
            order = msg.get("order", {})
            print(f"[ORDER #{order.get('ticketNumber')}] stage={order.get('stage')} faulted={order.get('faulted')}")
        elif mtype == "log":
            lvl = msg.get("level", "info").upper()
            src = msg.get("source", "sys")
            text = msg.get("message", "")
            print(f"[{lvl}] [{src}] {text}")


async def sender(ws):
    loop = asyncio.get_running_loop()
    while True:
        line = await loop.run_in_executor(None, sys.stdin.readline)
        if not line:
            break
        cmd = line.strip().lower()

        if cmd in ("", "n", "next", "proceed"):
            await ws.send(json.dumps({"type": "step_proceed"}))
            print("[SENT] step_proceed")
        elif cmd == "o":
            await ws.send(json.dumps({"type": "submit_order", "options": {"size": "small", "milk": False, "mode": "default"}}))
            print("[SENT] submit_order (90ml)")
        elif cmd == "o120":
            await ws.send(json.dumps({"type": "submit_order", "options": {"size": "medium", "milk": False, "mode": "default"}}))
            print("[SENT] submit_order (120ml)")
        elif cmd == "o180":
            await ws.send(json.dumps({"type": "submit_order", "options": {"size": "large", "milk": False, "mode": "default"}}))
            print("[SENT] submit_order (180ml)")
        elif cmd == "h1":
            await ws.send(json.dumps({"type": "command", "robot": "robotA", "command": "HOME"}))
            print("[SENT] HOME Robot A (UR10e)")
        elif cmd == "h2":
            await ws.send(json.dumps({"type": "command", "robot": "robotB", "command": "HOME"}))
            print("[SENT] HOME Robot B (UR10)")
        elif cmd == "step on":
            await ws.send(json.dumps({"type": "set_step_mode", "enabled": True}))
        elif cmd == "step off":
            await ws.send(json.dumps({"type": "set_step_mode", "enabled": False}))
        elif cmd in ("e", "stop"):
            await ws.send(json.dumps({"type": "trigger_fault", "robot": "robotA", "reason": "Operator stop from step_console"}))
            print("[SENT] Software STOP / FAULT triggered")
        elif cmd == "clear":
            await ws.send(json.dumps({"type": "clear_fault"}))
            print("[SENT] clear_fault")
        elif cmd == "?":
            print(PRINT_HELP)
        elif cmd == "q":
            print("Closing console.")
            break
        else:
            print(f"Unknown command '{cmd}'. Type '?' for help.")


async def main():
    uri = "ws://localhost:8765"
    print(PRINT_HELP)
    print(f"Connecting to {uri}...")
    async with websockets.connect(uri) as ws:
        print("Connected! Waiting for commands (type 'o' for 90ml test order, or use HMI at http://localhost:3000).\n")
        recv_task = asyncio.create_task(receiver(ws))
        send_task = asyncio.create_task(sender(ws))
        done, pending = await asyncio.wait([recv_task, send_task], return_when=asyncio.FIRST_COMPLETED)
        for task in pending:
            task.cancel()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nConsole stopped.")
    except Exception as e:
        print(f"Connection error: {e}")
        sys.exit(1)
