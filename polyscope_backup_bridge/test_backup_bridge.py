#!/usr/bin/env python3
"""End-to-end zero-ROS2 test for polyscope_backup_bridge."""

import asyncio
import json
import socket
import sys
import threading
import time
import urllib.request
from pathlib import Path

import pytest

BRIDGE_DIR = Path(__file__).resolve().parent
FIKA_DIR = BRIDGE_DIR.parent
for p in (str(BRIDGE_DIR), str(FIKA_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

VENV_PKGS = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_PKGS.exists() and str(VENV_PKGS) not in sys.path:
    sys.path.insert(0, str(VENV_PKGS))

import websockets

from colleague_client import ScaleHmiSubscriber
from polyscope_rtde_runner import compute_pour_params
from scale_hmi_bridge import ScaleHmiBridge


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def test_scale_hmi_bridge_and_colleague_subscriber():
    tcp_port = _free_port()
    http_port = _free_port()
    ws_port = _free_port()

    bridge = ScaleHmiBridge(
        dummy_scale=True,
        initial_coffee_g=752.0,
        tcp_port=tcp_port,
        http_port=http_port,
        ws_port=ws_port,
        host="127.0.0.1",
        publish_hz=10.0,
    )

    loop_thread = threading.Thread(target=lambda: asyncio.run(bridge.run_async()), daemon=True)
    loop_thread.start()
    time.sleep(0.3)

    sub = ScaleHmiSubscriber(host="127.0.0.1", port=tcp_port)
    try:
        # 1. Wait for live scale stream
        deadline = time.time() + 3.0
        while not sub.connected and time.time() < deadline:
            time.sleep(0.05)
        assert sub.connected is True

        time.sleep(0.25)
        start, qty, raw_g = sub.get_latest()
        assert start == 0
        assert raw_g == pytest.approx(1372.0, abs=3.0)

        # 2. Trigger order via Nuxt HMI WebSocket (medium -> 120 ml)
        async def _send_ws_order():
            async with websockets.connect(f"ws://127.0.0.1:{ws_port}") as ws:
                await ws.send(json.dumps({
                    "type": "submit_order",
                    "options": {"size": "medium", "milk": False, "mode": "default"},
                }))
                await asyncio.sleep(0.1)

        asyncio.run(_send_ws_order())

        order = sub.wait_for_order(timeout_s=3.0)
        assert order is not None
        o_start, o_qty, o_raw_g, o_id = order
        assert o_start == 1
        assert o_qty == 120.0
        assert o_raw_g == pytest.approx(1372.0, abs=3.0)

        # Compute PolyScope angle from received raw weight and quantity_ml
        angle_deg = compute_pour_params(o_raw_g, o_qty)
        assert -110.0 < angle_deg < -40.0

        # Acknowledge order -> start resets to 0
        assert sub.ack_order(o_id) is True
        time.sleep(0.25)
        start_after, _, _ = sub.get_latest()
        assert start_after == 0

        # 3. Trigger custom 150 ml order via HTTP POST /order
        req = urllib.request.Request(
            f"http://127.0.0.1:{http_port}/order",
            data=json.dumps({"quantity_ml": 150.0}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=3.0) as resp:
            assert resp.status == 200

        order2 = sub.wait_for_order(timeout_s=3.0)
        assert order2 is not None
        assert order2[0] == 1
        assert order2[1] == 150.0
        assert order2[2] == pytest.approx(1372.0, abs=3.0)
        sub.ack_order(order2[3])
    finally:
        sub.close()
        bridge.stop()
