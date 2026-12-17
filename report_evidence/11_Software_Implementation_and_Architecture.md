# FIKA — Full Software Implementation, Architecture & Communication (`11_Software_Implementation_and_Architecture.md`)

**Workspace:** `/home/mullai/fika`  
**Scope:** Complete software stack for **System A (Main Autonomous ROS 2)** and **System B (Standalone PolyScope RTDE Backup)**, technology selection rationale, inter-component protocols, and multi-rate data synchronization.

---

## 1. Dual-Architecture Overview
To guarantee both **autonomous collision-aware operation** and a **zero-ROS2 competition/demo fallback**, the software is organized into two mutually exclusive systems guarded by `ControllerOwnershipLock` (`/tmp/fika_controller_ownership.lock`, `fika_autonomous_core/controller_lock.py`):

1. **System A — Main Autonomous System (`launch_fika_main.sh`):**
   - `fika_autonomous_core/rviz_hmi_server.py`: Asyncio WebSocket supervisor (`:8765`), HTTP MJPEG/JSON telemetry server (`:8766`), and ROS 2 bridge (`FikaSimBridge`).
   - `fika_autonomous_core/scene.py` & `optimizer.py`: PyBullet `UnifiedPlanningScene` (`>= 20.0 mm` clearance) and 5-profile trajectory optimizer (`baseline`, `conservative`, `balanced`, `fastest`, `coordinated`).
   - `fika_autonomous_core/pouring.py`: `Kettle_Tip_TCP` inverse kinematics (`plan_spout_tcp_pour`) + weight-based tilt/hold-time engine.
   - `fika_autonomous_core/execution_verifier.py`: Closed-loop convergence, settling, and Robotiq grasp verification.
   - `fika_autonomous_core/scale_driver.py` & `vision_bridge.py`: Thread-safe ESP32 serial driver and 3-mode (`Mode A/B/C`) YOLO Pose vision bridge.
   - `fika-robot-hmi-main/`: Nuxt 4 Customer Kiosk (`:3000`), Admin Dashboard (`:3000/dev`), and Digital Twin (`:3000/twin`).
   - `fika_ws/src/`: ROS 2 packages (`workcell_urdf`, `Universal_Robots_ROS2_Driver`, `ros2_robotiq_gripper`, `fika_workcell_panel`, `vision_model`, `Scale_FikaRobot`).
2. **System B — Standalone PolyScope Backup (`launch_fika_backup.sh`):**
   - `polyscope_backup_bridge/local_scale_hmi_rtde.py`, `scale_hmi_bridge.py`, `polyscope_rtde_runner.py`, `backup_hmi_server.py`: Zero-ROS2 Python `ur-rtde` controller + ESP32 scale + lightweight HTTP/WS backup kiosk (`:8090`, `:9877`, `:9876`).

---

## 2. Technology Choices: Why Used & Why Alternatives Were Not Chosen

| Layer | Technology Chosen | Why We Chose It | Why Alternatives Were Not Chosen |
|---|---|---|---|
| **Robot Middleware** | **ROS 2 + `ros2_control` + `Universal_Robots_ROS2_Driver`** | Native `FollowJointTrajectory` action servers for both UR10e (`192.168.50.101`) & UR10 (`192.168.50.102`), `50 Hz` `/joint_states`, hardware/mock parity (`use_mock_hardware:=true/false`), and RViz2 digital twin. | **Pure URScript/Dashboard-only** (`Collaborative-robotic-coffee-serving-system/` prototype) lacked a shared 3D dual-arm collision scene and unified RViz visualization. |
| **Collision & Kinematics** | **PyBullet (`UnifiedPlanningScene`) + SciPy IK/PCHIP** | Fast, deterministic Python collision checking (`check_collision(clearance_margin=0.020)`) and sub-millisecond `Kettle_Tip_TCP` damped-least-squares IK at `~1–5 ms` per query. | **Gazebo** adds heavy physics/rendering overhead; **MoveIt-only OMPL** is slower for deterministic 18-step spout-pivot IK and staggered dual-arm overlap validation. |
| **Backup Control** | **`ur-rtde` (`REG 42`) + PolyScope Digital I/O** | Zero ROS 2 / MoveIt / Node dependencies; runs directly on any laptop if ROS 2 or RViz fails during live demo. | **ROS 2-only** creates a single point of failure; **Dashboard-only** cannot pass dynamic pour angles (`REG_ANGLE=42`) cleanly. |
| **Web HMI** | **Nuxt 4 (Vue 3 + Pinia + Tailwind)** | Reactive multi-route SPA/SSR (`/`, `/order`, `/dev`, `/twin`), iPad Pro PWA support, clean WebSocket store sync (`state_version`). | **Desktop Qt-only** (`fika_workcell_panel`) cannot run on an iPad Pro; **plain static HTML** is harder to maintain across admin, twin, and kiosk views. |
| **Backend ↔ HMI** | **Python `asyncio` WebSocket (`:8765`) + HTTP (`:8766`)** | Bidirectional low-latency push (`system_state` snapshots, live logs, telemetry) to iPad, laptop, and digital twin simultaneously. | **HTTP polling-only** adds latency and misses instant multi-client lockouts; **gRPC** requires browser proxy overhead. |
| **Vision** | **Logitech C922 (`1080p`) + 4-pt Homography + YOLO Pose (`best.pt`)** | Detects kettle/cup keypoints and orientation (`±4.12°` SD) without sticking fiducial markers on hot kettles or disposable paper cups. | **ArUco/AprilTags** require physical markers on every cup/kettle; **RGB-D depth cameras** struggle with glossy/stainless kettle reflections and cost more. |
| **Weighing Scale** | **ESP32-C6 + HX711 (`5 kg` load cell) over USB Serial (`115200` baud)** | Direct digital gram readout (`~5 Hz`), flash-persisted tare/calibration (`t`, `c500`), and USB plug-and-play (`/dev/ttyACM*`). | **PolyScope `analog_in[0]` (0–10 V)** (early doc) requires extra industrial ADC wiring/scaling and cannot stream to both System A and System B laptops over USB. |

---

## 3. Inter-Tool Communication Matrix

| Source → Destination | Protocol / Transport | Port / Device | Payload & Direction | Why This Protocol |
|---|---|---|---|---|
| **Nuxt HMI ↔ `FikaHmiSupervisor`** | **WebSocket (JSON)** | `ws://<host>:8765` | Bidirectional: `submit_order`, `update_params`, `clear_fault` ↔ `system_state`, `telemetry`, `logs` | Instant server-authoritative broadcast to all connected clients (iPad, laptop, `/twin`). |
| **Browser `/twin` ← `FikaHmiSupervisor`** | **HTTP MJPEG & JSON** | `http://<host>:8766` (`/camera.mjpg`, `/telemetry`) | Server → Browser live annotated camera stream & JSON snapshot | Decouples high-bandwidth video frames from the `:8765` JSON control channel. |
| **`FikaSimBridge` ↔ UR10e / UR10 (`ros2_control`)** | **ROS 2 DDS Topics & Actions** | `/joint_states` (`50 Hz`), `FollowJointTrajectory` | Joint states (`rad`, `rad/s`) ↔ C2 smooth trajectory goals | Guaranteed trajectory interpolation and hardware-abstracted action feedback. |
| **UR10e / UR10 Hardware ↔ ROS 2 Driver** | **UR RTDE + External Control + Dashboard** | `192.168.50.101` / `.102` (`30004`, `50001`/`50011`, `29999`) | Real-time joint streaming, reverse-port trajectory, robot mode/safety | Official deterministic UR industrial interface. |
| **`FikaSimBridge` ↔ Robotiq 2F-85** | **URCap Socket / ROS 2 Gripper Topics** | Port `63352` / `/ur10*_gripper/*` | Position (`0.0094..0.793 rad`), `OBJ`/`POS` status | Direct knuckle position readback enables `GripperVerifier` empty-air rejection. |
| **ESP32-C6 Scale → `ScaleDriver`** | **USB CDC Serial (`8N1`)** | `/dev/ttyACM*` (`115200` baud) | `"<mass> g\n"` (`~5 Hz`) ↔ `'t\n'`, `'c500\n'`, `'r\n'` | Simple, low-overhead ASCII stream with dual-port probe (`ttyACM0` vs `ttyACM1`). |
| **Logitech C922 → `StationVisionBridge`** | **V4L2 USB Video → OpenCV → YOLO** | `/dev/video*` (`1920 × 1080`) | Raw BGR frames → homography warp + YOLO keypoints | Single-owner capture prevents `/dev/video*` device lockouts across processes. |
| **System B Backup Bridge ↔ Colleague / HMI** | **HTTP (`:9877`), TCP (`:9876`), `ur-rtde`** | `192.168.50.101:30004` (`REG 42`) | `start`, `quantity_ml`, `scale_raw_weight_g` ↔ `REG_STATUS` (`0/1/2`) | Zero-ROS2 lightweight fallback across laptops and iPad (`:8090`). |

---

## 4. Multi-Device Data-Rate Synchronization
Because the workcell combines asynchronous devices running at **different native rates** (`50 Hz` robot joints, `~5 Hz` ESP32 scale, `~30 fps` / on-demand C922 camera, variable `85%`/`100%` pendant speed, and browser UIs), synchronization is handled through **four deterministic mechanisms**:

1. **Thread-Safe Producer/Consumer Decoupling:**
   - `ScaleDriver` runs a background daemon thread reading `/dev/ttyACM*` at `~5 Hz` into shared state protected by `threading.RLock()` (`scale_driver.py` L70–75), so `rviz_hmi_server.py`'s `asyncio` loop reads the latest valid mass instantaneously without blocking on serial I/O.
   - `FikaSimBridge` publishes `/joint_states` at **`50 Hz`** (`create_timer(0.02, self.publish_state)`) while subscribing to physical `/joint_states` under `self._lock`, keeping RViz2, PyBullet FK, and `ExecutionVerifier` lock-free from the event loop.
2. **Event-Driven State + Freshness Gates (`ExecutionVerifier`):**
   - Instead of fixed open-loop `sleep()` guesses, `ExecutionVerifier` checks **feedback timestamp freshness (`age <= 0.25 s`)**, **joint/Cartesian error (`<= 0.015 rad`, `<= 0.008 m`)**, and **velocity settling (`<= 0.005 rad/s` sustained for `0.40 s`)** before advancing the state machine (`execution_verifier.py`).
   - Action-server timeouts scale dynamically (`max(duration_s * 10.0 + 10.0, 30.0)` in physical mode, `rviz_hmi_server.py` L1599) so lowering the UR teach-pendant speed slider (`50%`, `85%`, `100%`) never causes false trajectory timeouts.
3. **Physical Settling & Polling Windows:**
   - **Post-kettle-return scale read:** Waits `0.8 s` after `verify_kettle_returned()` before reading `post_mass` (`rviz_hmi_server.py` L2423) so the `5 Hz` HX711 scale reading stabilizes after placement.
   - **Kettle-return vision check:** Polls `verify_kettle_returned(timeout_s=3.5)` so arm retraction does not race with camera frame latency.
4. **Monotonic Multi-Client UI Synchronization (`state_version`):**
   - Every state change increments a monotonic `state_version` counter in `FikaHmiSupervisor` (`broadcast_system_state(bump_version=True)`), ensuring late-joining or reconnecting clients (iPad Pro, laptop, `/twin`) never overwrite newer states with stale WebSocket packets.

---

## 5. System Flow & Architecture Diagrams

### 5.1 System Architecture (System A & System B)
![System Architecture](diagrams/01_system_architecture.png)
```mermaid
flowchart TB
  subgraph Clients["Customer & Operator Clients (LAN)"]
    HMI["Nuxt 4 Customer HMI (:3000)\n/ , /order, /order/status"]
    Admin["Admin Dashboard (:3000/dev/*)"]
    Twin["Digital Twin View (:3000/twin)"]
    BackupHMI["Backup Customer HMI (:8090)\npolyscope_backup_bridge/backup_hmi_server.py"]
  end

  subgraph SystemA["System A: Main Autonomous System (ROS 2 + PyBullet + WebSocket)"]
    WS["FikaHmiSupervisor (:8765)\nfika_autonomous_core/rviz_hmi_server.py"]
    Scene["PyBullet UnifiedPlanningScene\n(scene.py, >=20mm clearance, 0 inter-robot ACM exemptions)"]
    Pour["PouringEngine (pouring.py)\nKettle_Tip_TCP pivot + LOOKUP_TABLE_V2 + hold scaling"]
    Ver["ExecutionVerifier & GripperVerifier\n(execution_verifier.py)"]
    ROS["ROS 2 Bridge (FikaSimBridge)\n/joint_states, FollowJointTrajectory, RViz2"]
    ScaleDrv["ScaleDriver (scale_driver.py)\n/dev/ttyACM* 115200 baud | Dummy fallback"]
    VisBr["StationVisionBridge (vision_bridge.py)\nMode A Sim | Mode B Recorded | Mode C /dev/video* YOLO"]
  end

  subgraph SystemB["System B: Standalone PolyScope Backup (Zero ROS 2)"]
    BBridge["local_scale_hmi_rtde.py / scale_hmi_bridge.py\nWS :8765 | HTTP :9877 | TCP :9876"]
    RTDE["ur-rtde (REG_START/ANGLE/STATUS=42)"]
  end

  subgraph Hardware["Physical Workcell Hardware (ASSAR) vs Simulation"]
    UR10e["UR10e Kettle Arm (192.168.50.101)\n+ Robotiq 2F-85 (port 63352)"]
    UR10["UR10 Cup Arm (192.168.50.102)\n+ Robotiq 2F-85 (port 63352)"]
    ESP["ESP32-C6 + HX711 5kg Scale (Malcolm)"]
    Cam["Logitech C922 USB Camera (Maritza YOLO)"]
    Sim["Mock/RViz Simulation & URSim (172.17.0.2)"]
  end

  Lock["Controller Ownership Lock\n/tmp/fika_controller_ownership.lock"]

  HMI <-->|"WS :8765 (Global Session)"| WS
  Admin <-->|"WS :8765"| WS
  Twin <-->|"WS :8765"| WS
  WS --> Scene
  WS --> Pour
  WS --> Ver
  WS <--> ROS
  WS <--> ScaleDrv
  WS <--> VisBr
  ROS <-->|"Physical Mode (--real)"| UR10e
  ROS <-->|"Physical Mode (--real)"| UR10
  ROS <-->|"Sim Mode (--sim)"| Sim
  ScaleDrv <-->|"Physical USB"| ESP
  VisBr <-->|"Mode C Physical"| Cam

  BackupHMI <-->|"HTTP :9877"| BBridge
  BBridge -->|"RTDE"| RTDE
  RTDE -->|"Physical Backup Only"| UR10e
  UR10e -.->|"PolyScope Digital I/O"| UR10
  BBridge <-->|"Physical USB"| ESP

  WS -.->|"Acquires exclusive lock"| Lock
  BBridge -.->|"Acquires exclusive lock"| Lock
```

### 5.2 End-to-End Order Execution Sequence
![Order Execution Sequence](diagrams/02_order_execution_sequence.png)
```mermaid
sequenceDiagram
  autonumber
  actor Customer as Customer (iPad/Browser)
  participant HMI as Nuxt HMI (:3000)
  participant Sup as FikaHmiSupervisor (:8765)
  participant Scale as ScaleDriver (ESP32 / Dummy)
  participant Vis as StationVisionBridge (Mode A/B/C)
  participant PyB as PyBullet Scene + PouringEngine
  participant Ctrl as ROS2 Trajectory / Sim + Verifier

  Customer->>HMI: Select size (90 ml / 120 ml) & Confirm
  HMI->>Sup: submit_order {size, request_id}
  Sup->>Sup: Validate idle, size!=180ml (unless admin enabled), single-order lock
  Sup-->>HMI: order_accepted + system_state (all clients -> PREPARING)

  Sup->>Scale: check_kettle_has_coffee(dose_ml) & read_net_coffee_g()
  Sup->>PyB: compute_pouring_angle_from_weight(pre_net, dose_ml)
  Sup->>Vis: verify_kettle_ready() & verify_cup_ready(cup_id) & check serving clear
  Note over Sup,Vis: If any check fails -> TASK_FAILED (wait_for_fault_recovery)

  Sup->>Ctrl: Move UR10 to safe_pose + UR10e approach kettle (0.389 rad open)
  Sup->>Ctrl: Close UR10e gripper (0.6055 rad) -> GripperVerifier contact check
  Note over Sup,PyB: Coordinated profile overlaps P3 (kettle lift) || P4 (cup approach)
  Sup->>Ctrl: UR10 picks cup (0.1757 rad) -> GripperVerifier -> move to cup_pour
  Sup->>PyB: check_collision(clearance_margin=0.020 m)
  Sup->>Vis: verify_objects_absent_for_pour(cup_id)

  Sup->>PyB: plan_spout_tcp_pour(wp_kettle_pour, pour_angle_rad, hold_time=pour_sec)
  Sup->>Ctrl: Execute fwd_path (Spout_Tip_TCP -Y tilt), sleep(pour_sec), rev_path
  Note over Sup,Ctrl: Coordinated profile overlaps rev_path || P7 (cup serve) & P8 || P9
  Sup->>Ctrl: Open UR10 gripper (0.0094 rad), retreat P8
  Sup->>Vis: verify_cup_returned(cup_id)
  Sup->>Ctrl: Return kettle to scale, open UR10e (0.389 rad), home P10a/P10b
  Sup->>Vis: verify_kettle_returned()
  Sup->>Scale: read_mass_g() -> post_mass, dispensed_g = pre_mass - post_mass
  Sup-->>HMI: TASK_COMPLETED (COMPLETED -> 5s backend timer -> READY)
```

### 5.3 Supervisory State Machine & Closed-Loop Verification
![Supervisory State Machine](diagrams/03_state_machine_and_faults.png)
```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> PLANNING: submit_order accepted
  PLANNING --> TASK_FAILED: Scale insufficient / Vision missing / Serving occupied
  PLANNING --> GRIPPING: Pre-checks & gripper open verified

  GRIPPING --> VERIFYING_GRASP: Gripper command sent
  VERIFYING_GRASP --> TASK_FAILED: Empty-air grasp (>0.75 rad) or jam
  VERIFYING_GRASP --> EXECUTING: GripperVerifier contact confirmed

  EXECUTING --> VERIFYING_TARGET: Trajectory Action / Sim stream done
  EXECUTING --> TASK_FAILED: Collision (<20mm) / Controller timeout / Error
  VERIFYING_TARGET --> TASK_FAILED: Joint (>0.015 rad) or Cartesian (>0.008 m) error
  VERIFYING_TARGET --> VERIFYING_SETTLING: Target converged
  VERIFYING_SETTLING --> EXECUTING: Settled (<0.005 rad/s for 0.40s)

  EXECUTING --> POURING: Ready at pour pose & pre-pour vision clear
  POURING --> SERVING: Pour complete & rev_path started
  SERVING --> TASK_COMPLETED: Cup & kettle return verified + P10 home

  EXECUTING --> STEP_PAUSED: step_by_step_mode enabled (step_gate)
  STEP_PAUSED --> EXECUTING: step_proceed received

  TASK_FAILED --> PLANNING: clear_fault verified resolved (wait_for_fault_recovery)
  TASK_FAILED --> IDLE: reset_simulation / cancel_order
  TASK_COMPLETED --> IDLE: 5s completion interval elapsed (acceptingOrders=true)
```

### 5.4 Kettle Pouring Calibration & Pivot Flow
![Kettle Pouring Calibration Flow](diagrams/04_kettle_pouring_calibration.png)

### 5.5 Vision & Scale Fault-Handling Flow
![Vision and Scale Fault-Handling State Machine](diagrams/05_vision_and_scale_fault_state_machine.png)
