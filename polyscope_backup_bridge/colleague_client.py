#!/usr/bin/env python3
"""
Pure-Python, zero-ROS2 network subscriber for the FIKA Scale & HMI Backup Bridge.

Copy this single file to the colleague's machine (only Python 3.8+ stdlib required).
It subscribes to the TCP JSON-lines stream from `scale_hmi_bridge.py` and exposes:
  - start (int: 0 or 1)
  - quantity_ml (float: ordered coffee volume in ml)
  - scale_raw_weight_g (float: live gross weight on ESP32 scale in grams)
"""

import json
import socket
import threading
import time
from typing import Callable, Optional, Tuple


DEFAULT_BRIDGE_HOST = "192.168.50.7"


class ScaleHmiSubscriber:
    """Thread-safe pure-Python client subscribing to scale weight and HMI order triggers."""

    def __init__(self, host: str = DEFAULT_BRIDGE_HOST, port: int = 9876, reconnect_delay_s: float = 1.0):
        self.host = host
        self.port = int(port)
        self.reconnect_delay_s = float(reconnect_delay_s)

        self._lock = threading.Lock()
        self._order_event = threading.Event()
        self._stop_event = threading.Event()
        self._sock: Optional[socket.socket] = None

        self.connected: bool = False
        self.start: int = 0
        self.quantity_ml: float = 0.0
        self.scale_raw_weight_g: float = 0.0
        self.scale_net_coffee_g: float = 0.0
        self.scale_connected: bool = False
        self.order_id: Optional[str] = None
        self.ticket: Optional[int] = None
        self.last_update_ts: float = 0.0

        self._on_update: Optional[Callable[[dict], None]] = None
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def set_callback(self, callback: Callable[[dict], None]):
        """Optional callback invoked on every received JSON state packet."""
        self._on_update = callback

    def _run_loop(self):
        while not self._stop_event.is_set():
            sock = None
            try:
                sock = socket.create_connection((self.host, self.port), timeout=5.0)
                sock.settimeout(2.0)
                with self._lock:
                    self._sock = sock
                    self.connected = True

                buf = ""
                while not self._stop_event.is_set():
                    try:
                        chunk = sock.recv(4096)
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
                        self._handle_packet(msg)
            except OSError:
                pass
            finally:
                with self._lock:
                    self.connected = False
                    if self._sock is sock:
                        self._sock = None
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
                if not self._stop_event.is_set():
                    time.sleep(self.reconnect_delay_s)

    def _handle_packet(self, msg: dict):
        with self._lock:
            self.start = int(msg.get("start", 0))
            self.quantity_ml = float(msg.get("quantity_ml", 0.0))
            self.scale_raw_weight_g = float(msg.get("scale_raw_weight_g", 0.0))
            self.scale_net_coffee_g = float(msg.get("scale_net_coffee_g", 0.0))
            self.scale_connected = bool(msg.get("scale_connected", False))
            self.order_id = msg.get("order_id")
            self.ticket = msg.get("ticket")
            self.last_update_ts = float(msg.get("timestamp", time.time()))
            if self.start == 1:
                self._order_event.set()
            else:
                self._order_event.clear()

        if self._on_update is not None:
            try:
                self._on_update(msg)
            except Exception:
                pass

    def get_latest(self) -> Tuple[int, float, float]:
        """Returns (start, quantity_ml, scale_raw_weight_g)."""
        with self._lock:
            return self.start, self.quantity_ml, self.scale_raw_weight_g

    def wait_for_order(self, timeout_s: Optional[float] = None) -> Optional[Tuple[int, float, float, Optional[str]]]:
        """
        Blocks until an HMI/API order trigger arrives (`start == 1`).
        Returns (start, quantity_ml, scale_raw_weight_g, order_id) or None on timeout.
        """
        if not self._order_event.wait(timeout=timeout_s):
            return None
        with self._lock:
            return self.start, self.quantity_ml, self.scale_raw_weight_g, self.order_id

    def _send_json(self, payload: dict) -> bool:
        data = (json.dumps(payload) + "\n").encode("utf-8")
        with self._lock:
            sock = self._sock
            if sock is None:
                return False
            try:
                sock.sendall(data)
                return True
            except OSError:
                return False

    def ack_order(self, order_id: Optional[str] = None) -> bool:
        """Acknowledges receipt of start=1 so the bridge resets start back to 0."""
        with self._lock:
            oid = order_id if order_id is not None else self.order_id
            self._order_event.clear()
            self.start = 0
        return self._send_json({"type": "ack", "order_id": oid})

    def report_status(self, stage: str, message: str = "") -> bool:
        """Optionally forwards PolyScope execution status back to the HMI."""
        return self._send_json({"type": "robot_status", "stage": stage, "message": message})

    def close(self):
        self._stop_event.set()
        self._order_event.set()
        with self._lock:
            if self._sock is not None:
                try:
                    self._sock.close()
                except OSError:
                    pass
                self._sock = None


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Subscribe to FIKA Scale & HMI Backup Bridge")
    parser.add_argument("--host", default=DEFAULT_BRIDGE_HOST, help=f"IP of machine running scale_hmi_bridge.py (default: {DEFAULT_BRIDGE_HOST})")
    parser.add_argument("--port", type=int, default=9876, help="TCP stream port (default: 9876)")
    args = parser.parse_args()

    sub = ScaleHmiSubscriber(host=args.host, port=args.port)
    print(f"Subscribed to {args.host}:{args.port} (Ctrl+C to quit)")
    try:
        while True:
            start, qty, raw_g = sub.get_latest()
            print(
                f"\rconnected={sub.connected} | start={start} | quantity_ml={qty:6.1f} | "
                f"scale_raw_weight_g={raw_g:7.1f} g   ",
                end="",
                flush=True,
            )
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nClosing subscriber.")
        sub.close()
