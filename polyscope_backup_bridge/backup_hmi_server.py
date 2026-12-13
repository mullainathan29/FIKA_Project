#!/usr/bin/env python3
"""
FIKA Standalone PolyScope Backup Customer HMI (Zero-ROS2, Zero-Node)

Centralized multi-client synchronized backup HMI:
  - Single server-authoritative session: READY -> ORDER_CONFIRMED -> PREPARING -> COMPLETED -> READY (or FAILED)
  - Backend-managed 50s presentation timer gated by real backend DONE/TASK_COMPLETED
  - Supports Small (90 ml) and Medium (120 ml) only
  - Works with local or remote Scale/RTDE HTTP backend (--backend-host)
"""

import argparse
import json
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, Optional

ALLOWED_SIZES = {"small": 90, "medium": 120}

BACKUP_HTML = """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover" />
  <meta name="theme-color" content="#241711" />
  <meta name="apple-mobile-web-app-capable" content="yes" />
  <meta name="apple-mobile-web-app-title" content="FIKA Café Backup" />
  <title>FIKA Café — Backup Kiosk</title>
  <style>
    :root {
      --espresso: #241711;
      --cream: #F5EBDD;
      --gold: #C49A6C;
      --forest: #263D32;
      --err: #b91c1c;
    }
    * { box-sizing: border-box; font-family: system-ui, -apple-system, sans-serif; }
    body {
      margin: 0; min-height: 100vh; background: var(--cream); color: var(--espresso);
      display: flex; align-items: center; justify-content: center; padding: 24px;
      padding-top: max(24px, env(safe-area-inset-top));
      padding-bottom: max(24px, env(safe-area-inset-bottom));
    }
    .card {
      width: 100%; max-width: 640px; background: #fff; border-radius: 28px;
      padding: 36px; box-shadow: 0 20px 50px rgba(36,23,17,.14);
    }
    .header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 24px; }
    .brand { font-size: 26px; font-weight: 800; letter-spacing: -0.02em; }
    .pill {
      padding: 6px 14px; border-radius: 999px; font-size: 13px; font-weight: 700;
      background: #fef3c7; color: #92400e;
    }
    .pill.ready { background: #dcfce7; color: var(--forest); }
    .pill.fault { background: #fee2e2; color: var(--err); }
    h2 { margin: 0 0 8px; font-size: 24px; }
    p.sub { margin: 0 0 22px; color: #6f4e37; font-size: 15px; }
    .sizes { display: grid; grid-template-columns: 1fr 1fr; gap: 16px; margin-bottom: 24px; }
    .size-btn {
      border: 2px solid #e7dfd5; background: #fff; border-radius: 20px; padding: 24px 16px;
      cursor: pointer; text-align: center; transition: .15s ease; min-height: 110px;
    }
    .size-btn.selected { border-color: var(--gold); background: #fffbeb; }
    .size-btn strong { display: block; font-size: 22px; color: var(--espresso); }
    .size-btn span { font-size: 15px; color: #6f4e37; }
    .cta {
      width: 100%; border: 0; border-radius: 999px; padding: 18px; font-size: 18px;
      font-weight: 700; background: var(--espresso); color: var(--cream); cursor: pointer;
    }
    .cta:disabled { background: #cbd5e1; color: #64748b; cursor: not-allowed; }
    .progress-wrap { margin: 22px 0; }
    .bar-bg { height: 14px; border-radius: 999px; background: #f1e8dc; overflow: hidden; }
    .bar-fill { height: 100%; width: 0%; background: var(--gold); transition: width .4s ease; }
    .stage-text { margin-top: 10px; font-weight: 600; font-size: 16px; }
    .timer-text { margin-top: 4px; font-size: 13px; color: #6f4e37; }
    .hidden { display: none; }
  </style>
</head>
<body>
  <div class="card">
    <div class="header">
      <div class="brand">☕ FIKA Café</div>
      <div id="statusPill" class="pill">Connecting…</div>
    </div>

    <div id="orderView">
      <h2>Choose your coffee</h2>
      <p class="sub">Freshly poured by our robotic barista</p>
      <div class="sizes">
        <button class="size-btn" data-size="small" onclick="selectSize('small')">
          <strong>Small</strong>
          <span>90 ml</span>
        </button>
        <button class="size-btn selected" data-size="medium" onclick="selectSize('medium')">
          <strong>Medium</strong>
          <span>120 ml</span>
        </button>
      </div>
      <button id="orderBtn" class="cta" onclick="submitOrder()">Order Coffee</button>
      <p id="orderErr" class="timer-text" style="color:#b91c1c;margin-top:12px;"></p>
    </div>

    <div id="progressView" class="hidden">
      <h2 id="progressTitle">Preparing your coffee…</h2>
      <p id="progressSub" class="sub">Order synced across all café screens</p>
      <div class="progress-wrap">
        <div class="bar-bg"><div id="barFill" class="bar-fill"></div></div>
        <div id="stageText" class="stage-text">Starting…</div>
        <div id="timerText" class="timer-text">Estimated cycle: ~50 s</div>
      </div>
    </div>
  </div>

<script>
  let selectedSize = 'medium';
  let lastStateVersion = -1;

  function selectSize(sz) {
    selectedSize = sz;
    document.querySelectorAll('.size-btn').forEach(b => {
      b.classList.toggle('selected', b.dataset.size === sz);
    });
  }

  async function submitOrder() {
    const errEl = document.getElementById('orderErr');
    errEl.textContent = '';
    const reqId = 'req-' + Date.now() + '-' + Math.random().toString(36).slice(2, 7);
    try {
      const res = await fetch('/api/order', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ size: selectedSize, request_id: reqId })
      });
      const data = await res.json();
      if (!res.ok || !data.ok) {
        errEl.textContent = data.error || 'Unable to place order right now.';
        return;
      }
      await pollStatus();
    } catch (e) {
      errEl.textContent = 'Connection error while submitting order.';
    }
  }

  async function pollStatus() {
    const pill = document.getElementById('statusPill');
    const orderBtn = document.getElementById('orderBtn');
    const orderView = document.getElementById('orderView');
    const progView = document.getElementById('progressView');
    try {
      const res = await fetch('/api/status');
      const st = await res.json();
      if (typeof st.state_version === 'number' && st.state_version < lastStateVersion) return;
      if (typeof st.state_version === 'number') lastStateVersion = st.state_version;

      const view = st.customer_view || 'READY';
      if (view === 'FAILED' || view === 'OFFLINE') {
        pill.textContent = view === 'OFFLINE' ? 'Offline' : 'Unavailable';
        pill.className = 'pill fault';
      } else if (view === 'READY') {
        pill.textContent = 'Ready';
        pill.className = 'pill ready';
      } else {
        pill.textContent = 'Preparing Order';
        pill.className = 'pill';
      }
      orderBtn.disabled = (view !== 'READY');

      if (view === 'READY' || view === 'OFFLINE') {
        progView.classList.add('hidden');
        orderView.classList.remove('hidden');
        if (view === 'OFFLINE') {
          document.getElementById('orderErr').textContent = st.error || 'Backend is offline or not running.';
        } else {
          document.getElementById('orderErr').textContent = '';
        }
      } else {
        orderView.classList.add('hidden');
        progView.classList.remove('hidden');
        document.getElementById('barFill').style.width = (st.progress_percent || 0) + '%';
        if (view === 'COMPLETED') {
          document.getElementById('progressTitle').textContent = 'Enjoy your coffee!';
          document.getElementById('progressSub').textContent = `Order ${st.order_id || ''} (${st.dose_ml || ''} ml) is ready.`;
          document.getElementById('stageText').textContent = 'Completed';
          document.getElementById('timerText').textContent = `Finished in ${(st.elapsed_s || 0).toFixed(1)} s`;
        } else if (view === 'FAILED') {
          document.getElementById('progressTitle').textContent = 'Unable to complete your order';
          document.getElementById('progressSub').textContent = 'Please ask a staff member for assistance.';
          document.getElementById('stageText').textContent = st.error_message || 'Execution interrupted';
          document.getElementById('timerText').textContent = '';
        } else {
          document.getElementById('progressTitle').textContent = view === 'ORDER_CONFIRMED' ? 'Order confirmed!' : 'Preparing your coffee…';
          document.getElementById('progressSub').textContent = `Order ${st.order_id || ''} · ${st.dose_ml || ''} ml`;
          document.getElementById('stageText').textContent = st.progress_label || 'Pouring and serving…';
          const rem = Math.max(0, Math.ceil((st.presentation_estimate_s || 50) - (st.elapsed_s || 0)));
          document.getElementById('timerText').textContent = rem > 0 ? `About ${rem} s remaining` : 'Verifying completion…';
        }
      }
    } catch {
      pill.textContent = 'Offline';
      pill.className = 'pill fault';
      orderBtn.disabled = true;
    }
  }

  setInterval(pollStatus, 700);
  pollStatus();
</script>
</body>
</html>
"""


def compute_presentation_progress(
    elapsed_s: float,
    robot_stage: str,
    estimate_s: float = 50.0,
    require_min_estimate: bool = False,
) -> Dict[str, Any]:
    """Pure helper: caps progress at 95% until backend confirms DONE/TASK_COMPLETED (and min timer if enabled)."""
    stage_u = str(robot_stage or "IDLE").upper()
    if stage_u in ("FAULT", "TASK_FAILED", "ERROR"):
        return {"percent": 0, "completed": False, "failed": True}
    if stage_u in ("DONE", "TASK_COMPLETED"):
        if not require_min_estimate or elapsed_s >= estimate_s:
            return {"percent": 100, "completed": True, "failed": False}
    pct = min(95, max(5, int(round((max(0.0, elapsed_s) / max(1.0, estimate_s)) * 95.0))))
    return {"percent": pct, "completed": False, "failed": False}


class BackupSessionManager:
    """Server-authoritative global session manager for the Standalone PolyScope Backup HMI."""

    def __init__(
        self,
        backend_base_url: str,
        presentation_estimate_s: float = 50.0,
        completion_display_s: float = 5.0,
    ):
        self.backend_base_url = backend_base_url.rstrip("/")
        self.presentation_estimate_s = float(presentation_estimate_s)
        self.completion_display_s = float(completion_display_s)

        self._lock = threading.Lock()
        self.state_version: int = 1
        self.customer_view: str = "READY"
        self.order_seq: int = 0
        self.order_id: Optional[str] = None
        self.size: Optional[str] = None
        self.dose_ml: Optional[int] = None
        self.started_at_ts: Optional[float] = None
        self.completed_at_ts: Optional[float] = None
        self.backend_done: bool = False
        self.error_message: str = ""
        self.progress_label: str = "Ready to order"
        self.processed_request_ids: set = set()

    def submit_order(self, size: str, request_id: Optional[str] = None) -> Dict[str, Any]:
        size_l = str(size or "").lower()
        if size_l not in ALLOWED_SIZES:
            return {"ok": False, "status_code": 400, "error": f"Size '{size_l}' is not enabled in backup mode (90 ml / 120 ml only)."}

        with self._lock:
            if request_id and request_id in self.processed_request_ids:
                return {"ok": False, "status_code": 409, "error": "Duplicate order request ignored."}
            if self.customer_view != "READY":
                return {"ok": False, "status_code": 409, "error": "An order is already active. Please wait."}

            # Check backend status before reserving
            try:
                st = proxy_get_status(self.backend_base_url)
                stage = str(st.get("robot_stage", "IDLE")).upper()
                if st.get("start") == 1 or stage in ("BUSY", "RUNNING", "POURING"):
                    return {"ok": False, "status_code": 409, "error": "Backend is currently busy."}
            except Exception as exc:
                return {"ok": False, "status_code": 503, "error": f"Backend unreachable: {exc}"}

            # Dispatch to backend
            payload = json.dumps({"size": size_l}).encode("utf-8")
            req = urllib.request.Request(
                f"{self.backend_base_url}/order",
                data=payload,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            try:
                with urllib.request.urlopen(req, timeout=2.5) as resp:
                    data = json.loads(resp.read().decode("utf-8"))
                    if not data.get("ok", True):
                        return {"ok": False, "status_code": 409, "error": data.get("error", "Backend rejected order")}
            except urllib.error.HTTPError as he:
                return {"ok": False, "status_code": he.code, "error": he.read().decode("utf-8", errors="ignore")}
            except Exception as exc:
                return {"ok": False, "status_code": 502, "error": str(exc)}

            if request_id:
                self.processed_request_ids.add(request_id)
            self.order_seq += 1
            self.state_version += 1
            self.order_id = f"FIKA-B{self.order_seq:03d}"
            self.size = size_l
            self.dose_ml = ALLOWED_SIZES[size_l]
            self.started_at_ts = time.time()
            self.completed_at_ts = None
            self.backend_done = False
            self.error_message = ""
            self.customer_view = "ORDER_CONFIRMED"
            self.progress_label = "Order confirmed"
            return {"ok": True, "status_code": 200, "order_id": self.order_id, "dose_ml": self.dose_ml}

    def get_synchronized_status(self) -> Dict[str, Any]:
        backend_st: Dict[str, Any] = {}
        try:
            backend_st = proxy_get_status(self.backend_base_url, timeout=1.5)
        except Exception as exc:
            with self._lock:
                if self.customer_view == "READY":
                    return {
                        "ok": False,
                        "state_version": self.state_version,
                        "customer_view": "OFFLINE",
                        "error": str(exc),
                    }

        stage = str(backend_st.get("robot_stage", "IDLE")).upper()
        now = time.time()

        with self._lock:
            if self.customer_view in ("ORDER_CONFIRMED", "PREPARING"):
                elapsed = max(0.0, now - (self.started_at_ts or now))
                if stage in ("FAULT", "TASK_FAILED", "ERROR"):
                    self.customer_view = "FAILED"
                    self.error_message = str(backend_st.get("robot_message", "Execution fault"))
                    self.state_version += 1
                else:
                    if stage in ("DONE", "TASK_COMPLETED"):
                        self.backend_done = True
                    if elapsed >= 2.0 and self.customer_view == "ORDER_CONFIRMED":
                        self.customer_view = "PREPARING"
                        self.progress_label = "Preparing your coffee"
                        self.state_version += 1
                    prog = compute_presentation_progress(
                        elapsed,
                        "DONE" if self.backend_done else stage,
                        estimate_s=self.presentation_estimate_s,
                        require_min_estimate=True,
                    )
                    if prog["completed"]:
                        self.customer_view = "COMPLETED"
                        self.completed_at_ts = now
                        self.progress_label = "Enjoy your coffee!"
                        self.state_version += 1
                    return {
                        "ok": True,
                        "state_version": self.state_version,
                        "customer_view": self.customer_view,
                        "order_id": self.order_id,
                        "size": self.size,
                        "dose_ml": self.dose_ml,
                        "elapsed_s": round(elapsed, 1),
                        "presentation_estimate_s": self.presentation_estimate_s,
                        "progress_percent": prog["percent"],
                        "progress_label": backend_st.get("robot_message") or self.progress_label,
                        "backend_done": self.backend_done,
                    }

            if self.customer_view == "COMPLETED":
                if self.completed_at_ts and (now - self.completed_at_ts) >= self.completion_display_s:
                    self.customer_view = "READY"
                    self.order_id = None
                    self.size = None
                    self.dose_ml = None
                    self.started_at_ts = None
                    self.completed_at_ts = None
                    self.backend_done = False
                    self.progress_label = "Ready to order"
                    self.state_version += 1
                else:
                    elapsed = max(0.0, (self.completed_at_ts or now) - (self.started_at_ts or now))
                    return {
                        "ok": True,
                        "state_version": self.state_version,
                        "customer_view": "COMPLETED",
                        "order_id": self.order_id,
                        "size": self.size,
                        "dose_ml": self.dose_ml,
                        "elapsed_s": round(elapsed, 1),
                        "presentation_estimate_s": self.presentation_estimate_s,
                        "progress_percent": 100,
                        "progress_label": "Enjoy your coffee!",
                        "backend_done": True,
                    }

            if self.customer_view == "FAILED":
                if stage in ("READY", "IDLE") and backend_st.get("start", 0) == 0:
                    self.customer_view = "READY"
                    self.order_id = None
                    self.error_message = ""
                    self.state_version += 1
                else:
                    return {
                        "ok": False,
                        "state_version": self.state_version,
                        "customer_view": "FAILED",
                        "order_id": self.order_id,
                        "error_message": self.error_message,
                        "progress_percent": 0,
                    }

            return {
                "ok": True,
                "state_version": self.state_version,
                "customer_view": "READY",
                "order_id": None,
                "available_sizes_ml": [90, 120],
                "progress_percent": 0,
            }


def proxy_get_status(backend_base_url: str, timeout: float = 2.0) -> Dict[str, Any]:
    req = urllib.request.Request(f"{backend_base_url.rstrip('/')}/status", method="GET")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def start_backup_hmi_server(
    host: str,
    port: int,
    backend_base_url: str,
    presentation_estimate_s: float = 50.0,
    completion_display_s: float = 5.0,
) -> ThreadingHTTPServer:
    session = BackupSessionManager(
        backend_base_url=backend_base_url,
        presentation_estimate_s=presentation_estimate_s,
        completion_display_s=completion_display_s,
    )

    class _Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _send_json(self, code: int, data: Dict[str, Any]):
            body = json.dumps(data).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                body = BACKUP_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path == "/health":
                self._send_json(200, {"ok": True, "backend": backend_base_url})
                return
            if path == "/api/status":
                self._send_json(200, session.get_synchronized_status())
                return
            self.send_response(404)
            self.end_headers()

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            if path == "/api/order":
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    body = json.loads(raw.decode("utf-8"))
                except Exception:
                    body = {}
                res = session.submit_order(body.get("size", ""), body.get("request_id"))
                code = int(res.pop("status_code", 200 if res.get("ok") else 400))
                self._send_json(code, res)
                return
            self.send_response(404)
            self.end_headers()

    class _ReusableHTTP(ThreadingHTTPServer):
        allow_reuse_address = True

    srv = _ReusableHTTP((host, port), _Handler)
    srv.session_manager = session  # type: ignore[attr-defined]
    return srv


def main():
    parser = argparse.ArgumentParser(description="FIKA Standalone Backup Customer HMI (Zero-ROS2)")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8090, help="HTTP port for backup HMI (default: 8090)")
    parser.add_argument("--backend-host", default="127.0.0.1", help="Scale/RTDE backend host")
    parser.add_argument("--backend-port", type=int, default=9877, help="Scale/RTDE HTTP backend port (default: 9877)")
    parser.add_argument("--config", default=None, help="Optional JSON config file")
    args = parser.parse_args()

    backend_host = args.backend_host
    backend_port = args.backend_port
    if args.config and Path(args.config).exists():
        cfg = json.loads(Path(args.config).read_text())
        backend_host = cfg.get("backend_host", backend_host)
        backend_port = int(cfg.get("backend_port", backend_port))

    backend_url = f"http://{backend_host}:{backend_port}"
    srv = start_backup_hmi_server(args.host, args.port, backend_url)
    print(f"[BackupHMI] Serving at http://{args.host}:{args.port} (backend: {backend_url})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n[BackupHMI] Shutting down...")
    finally:
        srv.server_close()


if __name__ == "__main__":
    main()
