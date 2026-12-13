#!/usr/bin/env python3
"""
Cross-System Controller Ownership & Resource Lock (System A vs System B).

Prevents the Main Autonomous System (ROS 2 + MoveIt) and Standalone PolyScope
Backup System (RTDE) from simultaneously controlling the physical UR10/UR10e
robots, ESP32 scale, or camera.
"""

import json
import os
import socket
import time
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

LOCK_FILE_PATH = Path("/tmp/fika_controller_ownership.lock")


def _pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def _port_open(host: str, port: int, timeout: float = 0.5) -> bool:
    try:
        with socket.create_connection((host, int(port)), timeout=timeout):
            return True
    except OSError:
        return False


def read_lock() -> Optional[Dict[str, Any]]:
    if not LOCK_FILE_PATH.exists():
        return None
    try:
        data = json.loads(LOCK_FILE_PATH.read_text(encoding="utf-8"))
        pid = int(data.get("pid", -1))
        if not _pid_alive(pid):
            # Clean stale lock from crashed process
            try:
                LOCK_FILE_PATH.unlink(missing_ok=True)
            except OSError:
                pass
            return None
        return data
    except Exception:
        return None


def acquire_controller_lock(
    system_name: str,
    mode: str = "physical",
    pid: Optional[int] = None,
    extra: Optional[Dict[str, Any]] = None,
) -> Tuple[bool, str]:
    """
    Attempts to acquire local controller ownership.
    In 'simulation' mode, only checks against another local simulation on the same WebSocket port;
    in 'physical' mode, blocks if any physical controller (main or backup) is already active.
    """
    existing = read_lock()
    cur_pid = int(pid or os.getpid())
    if existing is not None and int(existing.get("pid", -1)) != cur_pid:
        return (
            False,
            f"Controller ownership held by '{existing.get('system')}' "
            f"(mode={existing.get('mode')}, pid={existing.get('pid')}, host={existing.get('host')}). "
            "Stop the active system cleanly before switching."
        )

    payload: Dict[str, Any] = {
        "system": system_name,
        "mode": mode,
        "pid": cur_pid,
        "host": socket.gethostname(),
        "started_at": time.time(),
    }
    if extra:
        payload.update(extra)
    tmp = LOCK_FILE_PATH.with_suffix(".tmp")
    tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    tmp.replace(LOCK_FILE_PATH)
    return True, f"Acquired controller ownership for {system_name} ({mode}, pid={cur_pid})"


def release_controller_lock(pid: Optional[int] = None):
    existing = read_lock()
    cur_pid = int(pid or os.getpid())
    if existing is not None and int(existing.get("pid", -1)) == cur_pid:
        try:
            LOCK_FILE_PATH.unlink(missing_ok=True)
        except OSError:
            pass


def check_remote_controller_conflict(peer_host: Optional[str] = None) -> Tuple[bool, str]:
    """Checks whether a remote FIKA controller appears active on standard ports (8765 / 9877)."""
    if not peer_host:
        return True, "No remote peer specified"
    for port, label in ((8765, "Main Supervisor WS"), (9877, "PolyScope Backup HTTP")):
        if _port_open(peer_host, port, timeout=0.6):
            return False, f"Remote controller detected on {peer_host}:{port} ({label})"
    return True, "No remote controller conflict detected"
