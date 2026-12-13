"""
Offline tests for FIKA HMI integration, controller ownership lock,
180 ml gating, command_ack, backup HMI 50s + completion gating, and launchers.
"""

import asyncio
import json
import subprocess
import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

FIKA_DIR = Path(__file__).resolve().parents[1]
if str(FIKA_DIR) not in sys.path:
    sys.path.insert(0, str(FIKA_DIR))

from fika_autonomous_core.controller_lock import (
    LOCK_FILE_PATH,
    acquire_controller_lock,
    read_lock,
    release_controller_lock,
)
from polyscope_backup_bridge.backup_hmi_server import (
    ALLOWED_SIZES,
    compute_presentation_progress,
)


def test_controller_lock_mutual_exclusion(tmp_path, monkeypatch):
    fake_lock = tmp_path / "fika_lock.json"
    monkeypatch.setattr("fika_autonomous_core.controller_lock.LOCK_FILE_PATH", fake_lock)
    monkeypatch.setattr("fika_autonomous_core.controller_lock._pid_alive", lambda pid: True)

    ok1, msg1 = acquire_controller_lock("main_autonomous", mode="simulation", pid=123456)
    assert ok1 is True
    assert "simulation" in msg1
    assert read_lock()["system"] == "main_autonomous"

    ok2, msg2 = acquire_controller_lock("polyscope_backup", mode="physical", pid=654321)
    assert ok2 is False
    assert "main_autonomous" in msg2

    release_controller_lock(pid=123456)
    assert not fake_lock.exists()


def test_backup_hmi_sizes_and_50s_completion_gating():
    assert set(ALLOWED_SIZES.keys()) == {"small", "medium"}
    assert "large" not in ALLOWED_SIZES

    # Before backend DONE, 50s timer caps at <= 95%
    p25 = compute_presentation_progress(25.0, "BUSY", estimate_s=50.0)
    assert 40 <= p25["percent"] <= 55
    assert p25["completed"] is False

    p90 = compute_presentation_progress(90.0, "RUNNING", estimate_s=50.0)
    assert p90["percent"] == 95
    assert p90["completed"] is False

    # Only backend DONE unlocks 100% completion
    done = compute_presentation_progress(48.2, "DONE", estimate_s=50.0)
    assert done["percent"] == 100
    assert done["completed"] is True

    failed = compute_presentation_progress(12.0, "TASK_FAILED", estimate_s=50.0)
    assert failed["failed"] is True
    assert failed["completed"] is False


def test_launchers_help_and_permissions():
    main_sh = FIKA_DIR / "launch_fika_main.sh"
    backup_sh = FIKA_DIR / "launch_fika_backup.sh"
    assert main_sh.exists()
    assert backup_sh.exists()

    r1 = subprocess.run([str(main_sh), "--help"], capture_output=True, text=True, check=True)
    assert "--trajectory-profile" in r1.stdout
    assert "--presentation" in r1.stdout

    r2 = subprocess.run([str(backup_sh), "--help"], capture_output=True, text=True, check=True)
    assert "--hmi-only" in r2.stdout
    assert "--backend-host" in r2.stdout


def test_supervisor_180ml_rejection_and_command_ack(tmp_path, monkeypatch):
    """Verify FikaHmiSupervisor rejects 180ml by default and persists enableLargeCoffee180ml."""
    import fika_autonomous_core.rviz_hmi_server as srv_mod
    from fika_autonomous_core.rviz_hmi_server import FikaHmiSupervisor

    fake_params = tmp_path / "params.yaml"
    monkeypatch.setattr(srv_mod, "PARAMS_FILE_PATH", fake_params)

    # Minimal mocked bridge/scene/kinematics
    bridge = MagicMock()
    bridge.dummy_scale = True
    bridge.dummy_vision = True
    bridge.is_physical_mode = False
    bridge.scale_driver.read_mass_g.return_value = 2000.0
    bridge.scale_driver.read_net_coffee_g.return_value = 738.0
    bridge.scale_driver.kettle_on_scale.return_value = True
    bridge.scale_driver.connected = False
    bridge.scale_driver.dummy_mode = True
    bridge.scale_driver.empty_kettle_g = 1262.0
    bridge.live_power_watts = 0.0
    bridge.live_energy_joules = 0.0
    bridge.last_cycle_time_s = 0.0
    bridge.q_ur10 = [0.0] * 6
    bridge.q_ur10e = [0.0] * 6
    bridge.v_ur10 = [0.0] * 6
    bridge.v_ur10e = [0.0] * 6
    bridge.process_flags = {}
    bridge.kettle_attached = False

    scene = MagicMock()
    kin = MagicMock()
    sup = FikaHmiSupervisor(bridge, scene, kin)

    sent = []

    class DummyWS:
        async def send(self, txt):
            sent.append(json.loads(txt))

    ws = DummyWS()

    async def _run():
        # 1. Large (180 ml) must be rejected by default
        await sup.handle_message(json.dumps({"type": "submit_order", "options": {"size": "large"}}), ws)
        assert sent[-1]["type"] == "command_ack"
        assert sent[-1]["ok"] is False
        assert "disabled" in sent[-1]["message"].lower()

        # 2. Admin enables 180 ml -> persisted & accepted
        await sup.handle_message(
            json.dumps({"type": "set_order_config", "orderConfig": {"enableLargeCoffee180ml": True}}),
            ws,
        )
        assert sup.params["orderConfig"]["enableLargeCoffee180ml"] is True
        assert fake_params.exists()

        # 3. Telemetry reports coordinated as pending physical validation
        tel = sup.build_system_telemetry()
        assert tel["available_profiles"]["coordinated"]["physical_validated"] is False
        assert tel["order_config"]["enableLargeCoffee180ml"] is True

    asyncio.run(_run())


def test_multi_client_global_sync_race_and_completion(tmp_path, monkeypatch):
    """Test 3 simultaneous clients: race condition, duplicate requestId, late joiner, 5s completion reset, and 180ml broadcast."""
    import fika_autonomous_core.rviz_hmi_server as srv_mod
    from fika_autonomous_core.rviz_hmi_server import FikaHmiSupervisor

    fake_params = tmp_path / "params.yaml"
    monkeypatch.setattr(srv_mod, "PARAMS_FILE_PATH", fake_params)

    bridge = MagicMock()
    bridge.dummy_scale = True
    bridge.dummy_vision = True
    bridge.is_physical_mode = False
    bridge.scale_driver.read_mass_g.return_value = 2000.0
    bridge.scale_driver.read_net_coffee_g.return_value = 738.0
    bridge.scale_driver.kettle_on_scale.return_value = True
    bridge.scale_driver.connected = False
    bridge.scale_driver.dummy_mode = True
    bridge.scale_driver.empty_kettle_g = 1262.0
    bridge.live_power_watts = 0.0
    bridge.live_energy_joules = 0.0
    bridge.last_cycle_time_s = 0.0
    bridge.q_ur10 = [0.0] * 6
    bridge.q_ur10e = [0.0] * 6
    bridge.v_ur10 = [0.0] * 6
    bridge.v_ur10e = [0.0] * 6
    bridge.process_flags = {}
    bridge.kettle_attached = False

    sup = FikaHmiSupervisor(bridge, MagicMock(), MagicMock())
    sup.completion_display_s = 0.15  # Fast test interval for completion reset

    class RecordingWS:
        def __init__(self, name):
            self.name = name
            self.msgs = []

        async def send(self, txt):
            self.msgs.append(json.loads(txt))

        def latest_system_state(self):
            states = [m for m in self.msgs if m.get("type") == "system_state" and "customer_view" in m]
            return states[-1] if states else None

    ipad = RecordingWS("ipad")
    laptop = RecordingWS("laptop")
    phone = RecordingWS("phone")

    async def _run():
        await sup.register(ipad)
        await sup.register(laptop)
        await sup.register(phone)

        # All 3 start READY
        assert ipad.latest_system_state()["customer_view"] == "READY"
        assert laptop.latest_system_state()["customer_view"] == "READY"
        assert phone.latest_system_state()["customer_view"] == "READY"

        # Simultaneous order race from iPad and Laptop
        await asyncio.gather(
            sup.handle_message(json.dumps({"type": "submit_order", "requestId": "req-ipad-1", "options": {"size": "medium"}}), ipad),
            sup.handle_message(json.dumps({"type": "submit_order", "requestId": "req-laptop-1", "options": {"size": "small"}}), laptop),
        )
        acks_ipad = [m for m in ipad.msgs if m.get("type") == "command_ack"]
        acks_laptop = [m for m in laptop.msgs if m.get("type") == "command_ack"]
        assert (acks_ipad[-1]["ok"] is True and acks_laptop[-1]["ok"] is False) or (
            acks_laptop[-1]["ok"] is True and acks_ipad[-1]["ok"] is False
        )
        assert sup.order_queue.qsize() == 1

        # All 3 devices now share the same ORDER_ACCEPTED state and order_id
        oid = ipad.latest_system_state()["active_order"]["order_id"]
        assert laptop.latest_system_state()["active_order"]["order_id"] == oid
        assert phone.latest_system_state()["active_order"]["order_id"] == oid

        # Duplicate requestId rejected
        await sup.handle_message(json.dumps({"type": "submit_order", "requestId": "req-ipad-1", "options": {"size": "medium"}}), ipad)
        assert [m for m in ipad.msgs if m.get("type") == "command_ack"][-1]["ok"] is False

        # Mid-order progress & late-joining 4th device
        await sup.set_order_stage("pour_coffee", "Pouring coffee")
        assert phone.latest_system_state()["customer_view"] == "POURING"

        late_client = RecordingWS("late_tablet")
        await sup.register(late_client)
        assert late_client.latest_system_state()["customer_view"] == "POURING"
        assert late_client.latest_system_state()["active_order"]["order_id"] == oid

        # Complete order -> all clients show COMPLETED, then auto-reset to READY after completion_display_s
        sup.is_busy = False
        await sup.set_order_stage("completed", "Order done")
        assert ipad.latest_system_state()["customer_view"] == "COMPLETED"
        assert laptop.latest_system_state()["customer_view"] == "COMPLETED"
        assert late_client.latest_system_state()["customer_view"] == "COMPLETED"

        await asyncio.sleep(0.25)
        assert ipad.latest_system_state()["customer_view"] == "READY"
        assert laptop.latest_system_state()["customer_view"] == "READY"
        assert phone.latest_system_state()["customer_view"] == "READY"

        # Enable 180 ml -> all clients receive updated available_sizes_ml
        await sup.handle_message(json.dumps({"type": "set_order_config", "orderConfig": {"enableLargeCoffee180ml": True}}), laptop)
        assert 180 in ipad.latest_system_state()["available_sizes_ml"]
        assert 180 in phone.latest_system_state()["available_sizes_ml"]

    asyncio.run(_run())


def test_backup_session_manager_50s_and_multi_client(monkeypatch):
    """Verify BackupSessionManager enforces 1 order, 50s minimum + backend DONE gating, and 5s reset."""
    from polyscope_backup_bridge.backup_hmi_server import BackupSessionManager

    fake_backend_state = {"robot_stage": "READY", "start": 0, "robot_message": "Ready"}
    monkeypatch.setattr("polyscope_backup_bridge.backup_hmi_server.proxy_get_status", lambda url, timeout=2.0: dict(fake_backend_state))

    class FakeResp:
        status = 200
        def read(self):
            return json.dumps({"ok": True}).encode("utf-8")
        def __enter__(self):
            return self
        def __exit__(self, *a):
            pass

    monkeypatch.setattr("urllib.request.urlopen", lambda req, timeout=2.5: FakeResp())

    mgr = BackupSessionManager("http://127.0.0.1:9877", presentation_estimate_s=0.15, completion_display_s=0.1)
    r1 = mgr.submit_order("medium", request_id="b-1")
    assert r1["ok"] is True
    # Second client rejected while active
    r2 = mgr.submit_order("small", request_id="b-2")
    assert r2["ok"] is False

    # Backend finishes early -> still PREPARING until 50s (0.15s) elapses
    fake_backend_state["robot_stage"] = "DONE"
    s1 = mgr.get_synchronized_status()
    assert s1["customer_view"] in ("ORDER_CONFIRMED", "PREPARING")

    import time as _t
    _t.sleep(0.18)
    s2 = mgr.get_synchronized_status()
    assert s2["customer_view"] == "COMPLETED"

    _t.sleep(0.12)
    s3 = mgr.get_synchronized_status()
    assert s3["customer_view"] == "READY"
