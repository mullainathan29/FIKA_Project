# FIKA Demonstration & Commissioning Guide

**Workspace:** `/home/mullai/fika`  
**Last Updated:** December 3, 2026

---

## 1. Two Independent Execution Systems

| System | Purpose | Tech Stack | Launcher |
|---|---|---|---|
| **System A — Main Autonomous System** | Full ROS 2 + MoveIt + Collision-aware planning + Vision + ESP32 Scale + Nuxt HMI + Admin + Digital Twin | ROS 2 Jazzy, MoveIt, `rviz_hmi_server.py`, Nuxt 4 | `./launch_fika_main.sh` |
| **System B — Standalone PolyScope Backup** | Zero-ROS2 emergency/backup RTDE pour + ESP32 Scale + Lightweight Python HMI | Pure Python stdlib + `ur_rtde` | `./launch_fika_backup.sh` |

> **Mutual Exclusion:** Both systems share `fika_autonomous_core/controller_lock.py` (`/tmp/fika_controller_ownership.lock`) so they can never simultaneously command the physical UR10/UR10e robots.

---

## 2. System A — Main Autonomous System Commands

### Simulation & Live Digital Twin Demonstration (Safe — No Physical Motion)
```bash
cd /home/mullai/fika
./launch_fika_main.sh --sim --trajectory-profile balanced --presentation
```

### Physical Robot Commissioning (Morning Testing)
Start with **Balanced** (physical default) or test **Coordinated** in **Step-by-Step Commissioning Mode** first:
```bash
cd /home/mullai/fika
./launch_fika_main.sh --real --trajectory-profile coordinated --step-mode --presentation
```

### URLs (Once Running)
- **Customer Kiosk HMI:** `http://localhost:3000/` (Small `90 ml` and Medium `120 ml` enabled by default; Large `180 ml` hidden until admin-enabled)
- **Admin & Commissioning Dashboard:** `http://localhost:3000/dev`
- **Motion & Sequence Parameters:** `http://localhost:3000/dev/tuning`
- **Live Digital Twin (16:9 Presentation):** `http://localhost:3000/twin` (press Fullscreen / `F11`)
- **Live Camera MJPEG Stream:** `http://localhost:8766/camera.mjpg` (annotated) / `http://localhost:8766/camera_raw.mjpg` (raw)

### Clean Shutdown
Press `Ctrl+C` in the terminal running `launch_fika_main.sh`. All ROS 2 nodes, `rviz_hmi_server.py`, Nuxt server, and the controller lock are cleaned up automatically.

---

## 2B. iPad Pro Kiosk, Multi-Device Sync & PWA Notes
- **Local Network Access:** `launch_fika_main.sh` prints the discovered `http://<laptop-ip>:3000` URL (and an ASCII QR code if `qrcode` is installed). Open that URL in Safari on the **iPad Pro** (landscape or portrait), laptop, or smartphone.
- **Dynamic WebSocket & Camera Resolution:** The Nuxt HMI automatically connects to `ws://<page-hostname>:8765` and streams camera feeds from `http://<page-hostname>:8766/camera.mjpg` (no hardcoded `localhost`).
- **Global Session Synchronization:** Only **one active order** is permitted across all connected customer devices. Ordering on the iPad transitions all connected customer screens together (`READY` → `ORDER_ACCEPTED` → `PREPARING` → `POURING` → `SERVING` → `COMPLETED` for 5 s → `READY`), while `/dev` and `/twin` remain independent.
- **PWA on Plain HTTP LAN:** `manifest.webmanifest` (`FIKA Café`, `standalone`) and local PNG icons (`/icons/apple-touch-icon.png`, `icon-192.png`, `icon-512.png`) are served locally. On iPadOS Safari over plain `http://` LAN, **Add to Home Screen** works as a standalone web-app bookmark, while Service Worker background caching is intentionally omitted so HTTP LAN clients never serve stale coffee menus or order state.

---

## 3. System B — Standalone PolyScope Backup Commands

### Dry-Run Offline Test (Zero Robot Connection)
```bash
cd /home/mullai/fika
./launch_fika_backup.sh --dry-run --dummy-scale
```

### Physical Backup Mode (All-in-One on Operator Laptop)
```bash
cd /home/mullai/fika
./launch_fika_backup.sh --robot-ip 192.168.50.101
```

### Remote Backup HMI Only (Pointing to Colleague's PC)
```bash
./launch_fika_backup.sh --hmi-only --backend-host <COLLEAGUE_IP> --hmi-port 8090
```
Open `http://localhost:8090` in any browser.

---

## 4. Offline Verification Test Suite

Run all offline checks safely without physical robot hardware:
```bash
cd /home/mullai/fika
ROS_DOMAIN_ID=99 python3 -m pytest \
  tests/test_offline_system_audit.py \
  tests/test_simulation_parity.py \
  tests/test_trajectory_optimization.py \
  tests/test_hmi_and_launchers.py \
  polyscope_backup_bridge/test_backup_bridge.py -v
```
