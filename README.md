# FIKA — Collaborative Dual-Robot Coffee Serving System

Dual-robot autonomous coffee-serving workcell developed at ASSAR (University of Skövde, Design and Development Project II — VP774A) using a **UR10e** (kettle arm), **UR10** (cup arm), **Robotiq 2F-85** grippers, an **ESP32-C6 + HX711** weighing scale, a **Logitech C922** overhead camera with YOLO Pose, and a synchronized **Nuxt 4** kiosk/admin/digital-twin HMI.

---

## Architecture Overview

The workspace maintains two mutually exclusive execution modes guarded by `ControllerOwnershipLock` (`/tmp/fika_controller_ownership.lock`):

1. **System A — Main Autonomous System (`launch_fika_main.sh`)**
   - **ROS 2 + MoveIt + PyBullet (`fika_ws/src/workcell_urdf/`, `fika_autonomous_core/`):** Unified dual-arm URDF/SRDF (zero inter-robot ACM exemptions), `>= 20.0 mm` PyBullet separation verification, 5 trajectory profiles (`baseline`, `conservative`, `balanced`, `fastest`, `coordinated`), and closed-loop `ExecutionVerifier` / `GripperVerifier`.
   - **Spout-Centered Pouring (`fika_autonomous_core/pouring.py`):** Rotates around the measured `Kettle_Tip_TCP` (`[-0.17675, 0.04026, 0.17411]` m) along `-Y` with weight-based tilt (`LOOKUP_TABLE_V2` + fill/dose compensation) and dynamic high-fill hold-time scaling.
   - **Sensors & HMI (`fika-robot-hmi-main/`):** WebSocket supervisor (`:8765`) synchronizing multi-client customer ordering (`:3000`, `90 ml` / `120 ml`, `180 ml` disabled by default), admin dashboard (`:3000/dev`), and digital twin (`:3000/twin`).

2. **System B — Standalone PolyScope Backup (`launch_fika_backup.sh`)**
   - **Zero-ROS2 Bridge (`polyscope_backup_bridge/`):** Lightweight Python RTDE runner (`local_scale_hmi_rtde.py`, `polyscope_rtde_runner.py`) + ESP32 scale + standalone backup HMI (`:8090`, HTTP `:9877`).

---

## Quick Start

### System A: Main Autonomous System
```bash
# Simulation mode (safe mock hardware, default balanced profile)
./launch_fika_main.sh --sim --trajectory-profile balanced --presentation

# Physical hardware preflight check
python3 check_real_robot_setup.py

# Physical workcell mode (UR10e @ 192.168.50.101, UR10 @ 192.168.50.102)
./launch_fika_main.sh --real --trajectory-profile coordinated --presentation
```

### System B: Standalone PolyScope Backup (Zero ROS 2)
```bash
# Dry-run / simulation
./launch_fika_backup.sh --dry-run --dummy-scale

# Physical UR10e RTDE + ESP32 scale (stop System A first or pass --takeover)
./launch_fika_backup.sh --robot-ip 192.168.50.101 --takeover
```

---

## Automated Tests

```bash
# Offline safety, kinematics, HMI sync & launcher audit (no physical robots required)
ROS_DOMAIN_ID=99 python3 -m pytest tests/test_offline_system_audit.py tests/test_hmi_and_launchers.py -v
```

---

## Repository Structure

| Path | Description |
|---|---|
| `fika_autonomous_core/` | Supervisory server (`rviz_hmi_server.py`), PyBullet `scene.py`, `pouring.py`, `execution_verifier.py`, `optimizer.py`, `scale_driver.py`, `vision_bridge.py` |
| `fika_ws/src/` | ROS 2 packages (`workcell_urdf`, `fika_workcell_panel`, `Scale_FikaRobot`, `vision_model`, UR/Robotiq drivers) |
| `fika-robot-hmi-main/` | Production Nuxt 4 Customer HMI, Admin Dashboard, and Digital Twin |
| `polyscope_backup_bridge/` | Zero-ROS2 PolyScope RTDE + Scale + Backup Customer HMI |
| `tests/` & `tools/` | Automated offline/simulation test suites, diagnostics, and trajectory optimizer CLI |
| `docs/` & `report_evidence/` | Commissioning guides, Dec 11 physical evaluation CSVs, and VP774A evidence pack |
| [`contributions/`](contributions/) | David's PolyScope and RTDE handover, Maritza's vision notebooks, and Safwan's CAD and print files |
