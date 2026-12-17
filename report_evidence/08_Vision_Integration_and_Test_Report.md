# FIKA Vision Integration, Verification & Test Report (`08_Vision_Integration_and_Test_Report.md`)

**Prepared for:** Vision & Integration Team (Maritza, Mullainathan, David, Safwan, Malcom)  
**Workspace:** `/home/mullai/fika`  
**Related Diagram:** [`diagrams/05_vision_and_scale_fault_state_machine.png`](diagrams/05_vision_and_scale_fault_state_machine.png)  
**Calibration Reference:** [`figures/vision_coordinate_verification.png`](figures/vision_coordinate_verification.png)

---

## 1. Camera, Calibration & Model Configuration
- **Camera Hardware:** Logitech C922 Pro Stream Webcam (`1920 × 1080` native resolution).
- **Planar Homography (`fika_ws/src/vision_model/vision_models/calibration_new_board/calibration_config.json`, `homography.npy`):**
  - Maps `1920 × 1080` camera pixels onto a `410 × 310 mm` calibration board at `2 px/mm` (`820 × 620` warped output).
- **YOLO Pose Model (`fika_ws/src/vision_model/vision_models/yoloPose/best.pt`):**
  - Detection confidence threshold: **`>= 80%`** (`CONFIDENCE_THRESHOLD = 0.80`).
  - Kettle reference pose: `(320.0, 165.0) mm`, `-12.0°` orientation, tolerances **`±25.0 mm` XY** and **`±15.0°` orientation** (`fika_autonomous_core/vision_bridge.py`).

---

## 2. Integration into the Autonomous System (`vision_bridge.py` & `rviz_hmi_server.py`)
`StationVisionBridge` wraps Maritza's `CoffeeVision` class into three operating modes with identical downstream gating:
- **Mode A (`mode_a_simulated`):** Synthesizes live detections from the simulated workcell state (`SimulatedObjectManager`).
- **Mode B (`mode_b_recorded`):** Runs offline YOLO Pose + homography inference on `coordinate_verification.png` without live USB hardware.
- **Mode C (`mode_c_physical`):** Streams live frames from the physical C922 (`/dev/video*`) during `--real` execution (synthetic vision is blocked in physical mode).

### Mandatory Execution Gates
1. **Pre-Motion (`PLANNING`):** `verify_kettle_ready()`, `verify_cup_ready(cup_id)`, `verify_serving_clear()`.
2. **Pre-Pour (`1.5 s` timeout):** `verify_objects_absent_for_pour(cup_id)` confirms both kettle and cup are lifted clear of rest stations before pouring.
3. **Post-Serve (after `P8` retreat):** `verify_cup_returned(cup_id)` confirms Cup 1 is placed at the serving zone.
4. **Post-Kettle-Return (`3.5 s` polling):** `verify_kettle_returned()` confirms the kettle is back on the ESP32 scale before taking the post-pour mass reading.
5. **Fault Recovery (`clear_fault`):** Re-verifies `camera_ok` and object presence before clearing `TASK_FAILED`.

---

## 3. Vision Test Results & Justification Matrix

| Stage / Test | Why (Engineering Justification) | Setup / Mode | Configured Target / Threshold | Observed Results & Errors | Status & Source |
|---|---|---|---|---|---|
| **Homography Calibration** | Converts pixel detections to metric table coordinates `(mm)`. | C922 (`1920 × 1080`) + `homography.npy` | `410 × 310 mm` @ `2 px/mm` | Visual board alignment verified; standalone RMS mm error **not logged in JSON** | Verified ([calibration_config.json](file:///home/mullai/fika/fika_ws/src/vision_model/vision_models/calibration_new_board/calibration_config.json)) |
| **USB Camera Detection** | Ensures preflight opens the external C922 rather than laptop webcam. | Physical `/dev/video5` | `[ONLINE]`, `(1080, 1920, 3)` | `Camera Index 5 (/dev/video5): [ONLINE] Frame shape=(1080, 1920, 3)`; earlier `/dev/video0` `[OFFLINE]` & `NameError` fixed | **PASS** ([check_real_robot_setup.py](file:///home/mullai/fika/check_real_robot_setup.py)) |
| **Offline & Sim Vision Tests** | Validates gating & failure rejection without risking physical robots. | Offline / Mode A / Mode B | `test_vision_bridge_gating`, `test_vision_modes_and_failure_injection`, `missing_kettle`, `missing_cup`, `stale_vision` | All passed (`test_vision_bridge_gating` re-run Dec 11 `13/13`; parity/opt suites passed `32/32` Dec 2–3) | **PASS** (`tests/`) |
| **Pre-Motion Kettle Gate** | Confirms kettle is seated & oriented before `ur10e` approach. | Physical Mode C (Dec 3 & Dec 11) | `conf >= 80%`, `XY <= 25 mm`, `orient <= 15°` | `92.7%–93.9%` conf (`343.54°` / `347.46°`); `34/34` Dec 11 runs passed (exact mm residual not logged in CSV) | **PASS** ([autonomous_evaluation_log.csv](file:///home/mullai/fika/autonomous_evaluation_log.csv)) |
| **Pre-Motion Cup 1 Gate** | Confirms Cup 1 is ready in dispenser slot 1 before `ur10` approach. | Physical Mode C (Dec 3 & Dec 11) | `conf >= 80%`, Cup 1 present | `86.2%–94.2%` conf (`[84.28, 50.03]` / `[92.98, 46.88] mm`); **1 real fault caught:** `Cup 1 missing` (`0.87 s`, Dec 11 `17:36:47`) | **PASS / Fault Gated** ([autonomous_evaluation_log.csv](file:///home/mullai/fika/autonomous_evaluation_log.csv)) |
| **Pre-Pour Absence Gate** | Confirms kettle & cup lifted clear before tilting hot coffee. | Physical Mode C (`1.5 s` timeout) | Both absent from rest stations | `32/33` runs reaching pour passed; **1 real fault caught:** `Camera communication failure` (`64.78 s`, Dec 11 `17:39:43`) | **PASS / Fault Gated** ([autonomous_evaluation_log.csv](file:///home/mullai/fika/autonomous_evaluation_log.csv)) |
| **Post-Serve Cup Return** | Confirms Cup 1 placed safely after `P8` arm retreat clears camera view. | Physical Mode C (Dec 11) | Cup 1 detected (`conf >= 80%`) | `94.1%` conf; `32/32` Dec 11 completed runs passed (Dec 3 gripper-occlusion false fault resolved) | **PASS** ([autonomous_evaluation_log.csv](file:///home/mullai/fika/autonomous_evaluation_log.csv)) |
| **Post-Pour Kettle Return** | Ensures kettle is seated on scale before post-pour mass measurement. | Physical Mode C (`3.5 s` polling) | Kettle detected (`conf >= 80%`) | `92.7%` conf; `32/32` Dec 11 completed runs passed | **PASS** ([autonomous_evaluation_log.csv](file:///home/mullai/fika/autonomous_evaluation_log.csv)) |

---

## 4. Vision Problems Encountered & Implemented Fixes
1. **False Cup-Return Failure from Gripper Occlusion (Dec 3):** `verify_cup_returned` originally ran while the `ur10` gripper hovered above Cup 1, blocking the overhead camera. Reordering `P8` arm retreat *before* `verify_cup_returned()` eliminated the false fault across `test_full_autonomous_order_cycle` and all 32 Dec 11 runs.
2. **Kettle-Return Timing Race:** Added `3.5 s` polling in `verify_kettle_returned(timeout_s=3.5)` and `wait_for_fault_recovery()` so brief retraction occlusion or frame lag does not abort a valid cycle.
3. **Wrong Camera Index (`/dev/video0` vs `/dev/video5`):** Fixed `check_real_robot_setup.py` to auto-detect `usb-046d_C922_Pro_Stream_Webcam*` via `/dev/v4l/by-id/` (fixing a `NameError: v4l_devs` bug).
4. **Multi-Process `/dev/video*` Lockout:** Centralized camera ownership inside `StationVisionBridge` so RViz/HMI/supervisor never open `/dev/video*` concurrently.

---

## 5. Recommendations for Vision Team & Handover
1. **Exposure & Focus Lock (`v4l2-ctl`):** Lock C922 exposure, white balance, and autofocus at startup to reduce stainless kettle specular glare.
2. **Quantitative Pose-Error Benchmark:** Run a short static benchmark placing the kettle and cups at known grid points under varied lighting to log mean/max XY (`mm`) and orientation (`deg`) errors directly.
3. **Multi-Cup Slots (`Cup 2`, `Cup 3`) & Hand-Eye Gripping:** Validate physical detections for slots 2–3 and transform YOLO homography coordinates into robot base frames for adaptive gripping.
