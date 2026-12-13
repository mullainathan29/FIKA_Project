#!/usr/bin/env python3
"""
FIKA PolyScope Backup Bridge (Zero-ROS2)

Runs on the operator/scale PC (same network as colleague's PolyScope PC) and links to
`fika_autonomous_core.scale_driver.ScaleDriver` for real ESP32 scale readings.

Exposes:
  1. TCP JSON-lines stream on 0.0.0.0:9876 -> pushes {start, quantity_ml, scale_raw_weight_g, ...}
     and accepts {"type": "ack"} / {"type": "robot_status"} from the colleague's script.
  2. HTTP/JSON API on 0.0.0.0:9877 -> GET /status, POST /order, POST /ack, POST /robot_status.
  3. Nuxt HMI WebSocket server on 0.0.0.0:8765 -> compatible with `fika-robot-hmi-main`.
"""

import argparse
import asyncio
import json
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional, Set

FIKA_DIR = Path(__file__).resolve().parents[1]
if str(FIKA_DIR) not in sys.path:
    sys.path.insert(0, str(FIKA_DIR))

VENV_PKGS = FIKA_DIR / "Collaborative-robotic-coffee-serving-system/.venv_linux/lib/python3.12/site-packages"
if VENV_PKGS.exists() and str(VENV_PKGS) not in sys.path:
    sys.path.insert(0, str(VENV_PKGS))

import websockets

from fika_autonomous_core.scale_driver import ScaleDriver

CUP_VOLUMES = {"small": 90.0, "medium": 120.0, "large": 180.0}


class ScaleHmiBridge:
    """Coordinates ESP32 scale readings, Nuxt HMI WebSocket, HTTP API, and TCP Pub/Sub."""

    def __init__(
        self,
        scale_port: Optional[str] = None,
        dummy_scale: bool = False,
        initial_coffee_g: float = 750.0,
        tcp_port: int = 9876,
        http_port: int = 9877,
        ws_port: int = 8765,
        host: str = "0.0.0.0",
        publish_hz: float = 5.0,
    ):
        self.host = host
        self.tcp_port = int(tcp_port)
        self.http_port = int(http_port)
        self.ws_port = int(ws_port)
        self.publish_interval_s = 1.0 / max(1.0, float(publish_hz))

        self.scale = ScaleDriver(port=scale_port, dummy_mode=dummy_scale)
        if dummy_scale:
            self.scale.refill_kettle(coffee_g=initial_coffee_g)

        self._state_lock = threading.Lock()
        self.start_flag: int = 0
        self.quantity_ml: float = 0.0
        self.order_id: Optional[str] = None
        self.ticket_counter: int = 100
        self.active_ticket: Optional[int] = None
        self.active_size: Optional[str] = None
        self.robot_stage: str = "IDLE"
        self.robot_message: str = "PolyScope backup bridge ready"

        # TCP subscriber sockets
        self._tcp_clients_lock = threading.Lock()
        self._tcp_clients: Set[socket.socket] = set()
        self._tcp_server_sock: Optional[socket.socket] = None
        self._http_server: Optional[ThreadingHTTPServer] = None

        # WebSocket HMI clients + asyncio loop
        self._ws_clients: Set[websockets.WebSocketServerProtocol] = set()
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._stop_event = threading.Event()

    def get_snapshot(self) -> dict:
        raw_g = float(self.scale.read_mass_g())
        net_g = float(self.scale.read_net_coffee_g())
        with self._state_lock:
            return {
                "type": "state",
                "timestamp": time.time(),
                "start": int(self.start_flag),
                "quantity_ml": float(self.quantity_ml),
                "scale_raw_weight_g": round(raw_g, 2),
                "scale_net_coffee_g": round(net_g, 2),
                "scale_connected": bool(self.scale.connected or self.scale.dummy_mode),
                "order_id": self.order_id,
                "ticket": self.active_ticket,
                "size": self.active_size,
                "robot_stage": self.robot_stage,
                "robot_message": self.robot_message,
            }

    def trigger_order(self, quantity_ml: float, size: str = "custom", source: str = "hmi") -> dict:
        with self._state_lock:
            self.ticket_counter += 1
            self.active_ticket = self.ticket_counter
            self.order_id = f"backup-{self.active_ticket}"
            self.active_size = size
            self.quantity_ml = float(quantity_ml)
            self.start_flag = 1
            self.robot_stage = "QUEUED"
            self.robot_message = f"Order #{self.active_ticket} ({self.quantity_ml:.0f} ml) triggered via {source}"
        snap = self.get_snapshot()
        self._broadcast_tcp_line(snap)
        self._schedule_ws_order_update(snap)
        return snap

    def ack_order(self, order_id: Optional[str] = None) -> dict:
        with self._state_lock:
            if order_id is None or order_id == self.order_id:
                self.start_flag = 0
                if self.robot_stage == "QUEUED":
                    self.robot_stage = "EXECUTING"
                    self.robot_message = f"Order #{self.active_ticket} acknowledged by PolyScope runner"
        snap = self.get_snapshot()
        self._broadcast_tcp_line(snap)
        self._schedule_ws_order_update(snap)
        return snap

    def update_robot_status(self, stage: str, message: str = "") -> dict:
        with self._state_lock:
            self.robot_stage = str(stage)
            if message:
                self.robot_message = str(message)
            if self.robot_stage.upper() in ("DONE", "COMPLETED", "IDLE"):
                self.start_flag = 0
        snap = self.get_snapshot()
        self._broadcast_tcp_line(snap)
        self._schedule_ws_order_update(snap)
        return snap

    def _broadcast_tcp_line(self, payload: dict):
        line = (json.dumps(payload) + "\n").encode("utf-8")
        dead = []
        with self._tcp_clients_lock:
            for c in list(self._tcp_clients):
                try:
                    c.sendall(line)
                except OSError:
                    dead.append(c)
            for c in dead:
                self._tcp_clients.discard(c)
                try:
                    c.close()
                except OSError:
                    pass

    def _schedule_ws_order_update(self, snap: dict):
        if self._loop is None or not self._loop.is_running():
            return
        asyncio.run_coroutine_threadsafe(self._ws_broadcast_snapshot(snap), self._loop)

    async def _ws_broadcast_snapshot(self, snap: dict):
        if not self._ws_clients:
            return
        msg_scale = json.dumps({
            "type": "scale_reading",
            "mass_g": snap["scale_raw_weight_g"],
            "net_coffee_g": snap["scale_net_coffee_g"],
            "connected": snap["scale_connected"],
        })
        msg_state = json.dumps({
            "type": "system_state",
            "state": snap["robot_stage"],
            "reason": snap["robot_message"],
        })
        await asyncio.gather(
            *(c.send(msg_scale) for c in list(self._ws_clients)),
            *(c.send(msg_state) for c in list(self._ws_clients)),
            return_exceptions=True,
        )

    def _tcp_client_reader(self, conn: socket.socket):
        buf = ""
        try:
            conn.settimeout(1.0)
            while not self._stop_event.is_set():
                try:
                    chunk = conn.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk.decode("utf-8", errors="replace")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        msg = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    mtype = msg.get("type")
                    if mtype == "ack":
                        self.ack_order(msg.get("order_id"))
                    elif mtype == "robot_status":
                        self.update_robot_status(msg.get("stage", "EXECUTING"), msg.get("message", ""))
        except OSError:
            pass
        finally:
            with self._tcp_clients_lock:
                self._tcp_clients.discard(conn)
            try:
                conn.close()
            except OSError:
                pass

    def _tcp_accept_loop(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.tcp_port))
        srv.listen(16)
        srv.settimeout(0.5)
        self._tcp_server_sock = srv
        while not self._stop_event.is_set():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with self._tcp_clients_lock:
                self._tcp_clients.add(conn)
            # Send immediate snapshot upon subscribe
            try:
                conn.sendall((json.dumps(self.get_snapshot()) + "\n").encode("utf-8"))
            except OSError:
                pass
            threading.Thread(target=self._tcp_client_reader, args=(conn,), daemon=True).start()

    def _publisher_loop(self):
        while not self._stop_event.is_set():
            snap = self.get_snapshot()
            self._broadcast_tcp_line(snap)
            self._schedule_ws_order_update(snap)
            time.sleep(self.publish_interval_s)

    def _start_http_server(self):
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                return

            def _reply(self, code: int, body: dict):
                raw = json.dumps(body).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def do_GET(self):
                if self.path.rstrip("/") in ("", "/status"):
                    self._reply(200, bridge.get_snapshot())
                else:
                    self._reply(404, {"error": "Not found"})

            def do_POST(self):
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length).decode("utf-8") if length > 0 else "{}"
                try:
                    data = json.loads(raw or "{}")
                except json.JSONDecodeError:
                    self._reply(400, {"error": "Invalid JSON"})
                    return

                path = self.path.rstrip("/")
                if path == "/order":
                    size = str(data.get("size", "medium"))
                    qty = data.get("quantity_ml", CUP_VOLUMES.get(size, 120.0))
                    snap = bridge.trigger_order(float(qty), size=size, source="http")
                    self._reply(200, snap)
                elif path == "/ack":
                    snap = bridge.ack_order(data.get("order_id"))
                    self._reply(200, snap)
                elif path == "/robot_status":
                    snap = bridge.update_robot_status(data.get("stage", "EXECUTING"), data.get("message", ""))
                    self._reply(200, snap)
                else:
                    self._reply(404, {"error": "Not found"})

        self._http_server = ThreadingHTTPServer((self.host, self.http_port), Handler)
        threading.Thread(target=self._http_server.serve_forever, daemon=True).start()

    async def _ws_handler(self, ws):
        self._ws_clients.add(ws)
        try:
            await self._ws_broadcast_snapshot(self.get_snapshot())
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    continue
                mtype = msg.get("type")
                if mtype == "submit_order":
                    options = msg.get("options", {})
                    size = str(options.get("size", "medium"))
                    qty = float(options.get("quantity_ml", CUP_VOLUMES.get(size, 120.0)))
                    self.trigger_order(qty, size=size, source="hmi_ws")
                elif mtype == "tare_scale":
                    self.scale.tare()
                elif mtype == "refill_kettle":
                    self.scale.refill_kettle(float(msg.get("coffee_g", 750.0)))
        except websockets.exceptions.ConnectionClosed:
            pass
        finally:
            self._ws_clients.discard(ws)

    def start_background(self):
        """Starts TCP, HTTP, and publisher threads (plus optional WS server in async loop)."""
        threading.Thread(target=self._tcp_accept_loop, daemon=True).start()
        self._start_http_server()
        threading.Thread(target=self._publisher_loop, daemon=True).start()

    async def run_async(self):
        self._loop = asyncio.get_running_loop()
        self.start_background()
        async with websockets.serve(self._ws_handler, self.host, self.ws_port):
            print(f"[BackupBridge] TCP stream : {self.host}:{self.tcp_port} (for colleague_client.py)")
            print(f"[BackupBridge] HTTP API   : http://{self.host}:{self.http_port}/status")
            print(f"[BackupBridge] HMI WS     : ws://{self.host}:{self.ws_port}")
            while not self._stop_event.is_set():
                await asyncio.sleep(0.25)

    def stop(self):
        self._stop_event.set()
        if self._tcp_server_sock is not None:
            try:
                self._tcp_server_sock.close()
            except OSError:
                pass
        if self._http_server is not None:
            try:
                self._http_server.shutdown()
                self._http_server.server_close()
            except Exception:
                pass
        with self._tcp_clients_lock:
            for c in list(self._tcp_clients):
                try:
                    c.close()
                except OSError:
                    pass
            self._tcp_clients.clear()
        self.scale.stop()


def main():
    parser = argparse.ArgumentParser(description="FIKA Zero-ROS2 Scale & HMI Backup Bridge")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default: 0.0.0.0)")
    parser.add_argument("--tcp-port", type=int, default=9876, help="TCP JSON-lines stream port")
    parser.add_argument("--http-port", type=int, default=9877, help="HTTP status/order port")
    parser.add_argument("--ws-port", type=int, default=8765, help="Nuxt HMI WebSocket port")
    parser.add_argument("--scale-port", default=None, help="ESP32 serial port (auto-detect if omitted)")
    parser.add_argument("--dummy-scale", action="store_true", help="Use simulated ESP32 scale instead of serial")
    parser.add_argument("--initial-coffee", type=float, default=750.0, help="Initial net coffee (g) in dummy mode")
    args = parser.parse_args()

    bridge = ScaleHmiBridge(
        scale_port=args.scale_port,
        dummy_scale=args.dummy_scale,
        initial_coffee_g=args.initial_coffee,
        tcp_port=args.tcp_port,
        http_port=args.http_port,
        ws_port=args.ws_port,
        host=args.host,
    )
    try:
        asyncio.run(bridge.run_async())
    except KeyboardInterrupt:
        print("\n[BackupBridge] Shutting down...")
    finally:
        bridge.stop()


if __name__ == "__main__":
    main()
