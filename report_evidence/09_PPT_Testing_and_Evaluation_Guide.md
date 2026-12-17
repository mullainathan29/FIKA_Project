# FIKA Final Presentation — Testing & Evaluation Slide Guide (`09_PPT_Testing_and_Evaluation_Guide.md`)

**Scope:** Complete slide content, tables, embedded figures, and Mermaid source code for **Slides 4–7** (*Testing and Evaluation: Methodology, Vision, Pouring, End-to-End*) covering both **System A (Main Autonomous ROS 2)** and **System B (Standalone PolyScope RTDE Backup)**.

---

## Slide 4 — Testing and Evaluation: Methodology

### Slide Bullets
- **3-Tier Verification Strategy across Both Architectures:**
  1. **Offline & Simulation Audit (`34` automated tests):** `0` inter-robot SRDF ACM exemptions, `< 1 mm` spout-tip invariance, `>= 20 mm` PyBullet clearance, closed-loop `ExecutionVerifier` & `GripperVerifier`, multi-client WS sync, and `ControllerOwnershipLock`.
  2. **5-Profile Trajectory Benchmark (PyBullet):** `Baseline` (30 recorded waypoints) → `Conservative` → `Balanced` → `Fastest` → `Coordinated` (all preserving 13 fixed target poses).
  3. **Physical ASSAR Cell Validation (System A + System B RTDE):**
     - **System A (`coordinated`, `60%` SW speed):** `34` physical trials (`90 ml` & `120 ml`, `170.5–1024.0 g` net, `85%` & `100%` pendant speeds).
     - **System B (`ur-rtde` REG 42 + Digital I/O):** `10` physical `90 ml` trials (`5` @ `85%`, `5` @ `100%`) + `120 ml` offset calibration runs.

### Slide Table (Methodology Overview)
| Area | Method | Success Criterion |
|---|---|---|
| **Offline Safety & HMI** | `pytest` (`34` tests across 5 suites) | `0` ACM exemptions, `< 1 mm` TCP drift, `>= 20 mm` clearance |
| **Vision & Object Handling** | C922 + YOLO Pose (`Mode A/B/C`) + `4` gates | `>= 80%` conf, `±25 mm` XY, `±15°` orient, safe fault halt |
| **Pouring Accuracy** | Empty full kettle (`170–1024 g` net, `90` & `120 ml`) | Consistent target delivery across fill bands |
| **End-to-End (Sys A & Sys B)** | HMI order → Serve → Home (`85%` & `100%` speed) | Zero collisions, cycle time & dispensed mass logged |

---

## Slide 5 — Testing and Evaluation: Vision

### Slide Bullets
- **What:** Logitech C922 (`1920 × 1080`) + 4-point planar homography (`410 × 310 mm`, `2 px/mm`) + YOLO Pose (`best.pt`, `>= 80%` conf, `±25 mm` XY, `±15°` orient).
- **How:** Integrated via `StationVisionBridge` (`Mode A` Sim, `Mode B` Recorded, `Mode C` Physical `/dev/video5`) into **4 mandatory gates**: `Pre-Motion`, `Pre-Pour Absence`, `Post-Serve Cup Return` (after `P8` retreat), and `Post-Kettle Return` (`3.5 s` polling), plus `clear_fault` re-verification.
- **Results:**
  - **Offline/Sim (`PASS`):** `test_vision_bridge_gating` (Dec 11 `13/13`), `test_vision_modes_and_failure_injection`, `missing_kettle`, `missing_cup`, `stale_vision` (`32/32` Dec 2–3 run).
  - **Physical (Dec 11):** **`32/32` completed cycles** passed all 4 vision gates (`86.2%–94.2%` cup conf; `92.7%–93.9%` kettle conf).
  - **Real Fault Protection:** Safely halted **`2` faults before pouring** (`Cup 1 missing` in `0.87 s`; `Camera communication failure` in `64.78 s`).

### Embedded Figure — Camera Homography Verification
![Camera Homography Verification](figures/vision_coordinate_verification.png)

### Embedded Figure — Vision & Scale Fault-Handling State Machine
![Vision and Scale Fault-Handling State Machine](diagrams/05_vision_and_scale_fault_state_machine.png)

### Embedded Mermaid Source — Vision & Scale Fault-Handling State Machine
```mermaid
flowchart TD
  Start(["Order Accepted (IDLE -> PLANNING)"]) --> ScaleCheck

  subgraph ScaleGate["Scale Checks (scale_driver.py)"]
    ScaleCheck["check_kettle_has_coffee(dose_ml)\nESP32 USB (/dev/ttyACM* 115200 baud) or Dummy Sim"]
    ScaleCheck -->|"fail_comm / fail_invalid / fail_unstable\nor pre_net < dose_ml + 50g"| ScaleFault["TASK_FAILED (Order Rejected)"]
    ScaleCheck -->|"OK: pre_net >= dose_ml + 50g"| AngleCalc["compute_pouring_angle_from_weight(pre_net, dose_ml)\nClamped 30..115 deg"]
    AngleCalc -->|"ValueError (out of range)"| ScaleFault
  end

  AngleCalc -->|"OK"| VisPre

  subgraph VisionPre["Pre-Motion Vision Gate (vision_bridge.py: Mode A / B / C)"]
    VisPre["verify_kettle_ready() + verify_cup_ready(cup_id) + verify_serving_clear()\nChecks: camera_ok, fresh ts, conf>=80%, XY<=25mm, orient<=15deg"]
    VisPre -->|"Missing kettle/cup, stale ts, low conf,\nbad pose, camera fail, serving occupied"| VisPreFault["TASK_FAILED (Pre-Motion Vision Fault)"]
  end

  VisPre -->|"All Verified"| ArmPick["GRIPPING -> VERIFYING_GRASP -> EXECUTING\nPick Kettle & Cup, Move to Pour Pose"]

  subgraph PourGate["Pre-Pour Vision & Pour Execution"]
    ArmPick --> VisAbsent["verify_objects_absent_for_pour(cup_id, 1.5s)\nConfirm kettle & cup lifted off stations"]
    VisAbsent -->|"Still detected at rest or camera fail"| PourFault["TASK_FAILED (Pre-Pour Vision Fault)"]
    VisAbsent -->|"Both Absent"| PourExec["POURING -> SERVING\nTilt around Kettle_Tip_TCP + P7 Serve + P8 Retreat"]
  end

  subgraph ReturnVerify["Post-Serve & Post-Kettle Return Verification"]
    PourExec --> VisCupRet["verify_cup_returned(cup_id)\n(Runs after P8 UR10 retreat clears camera view)"]
    VisCupRet -->|"Not detected / camera fail"| RecovWait["TASK_FAILED (Recoverable Pause)\nwait_for_fault_recovery()"]
    VisCupRet -->|"Cup Verified"| ReturnKettle["Return Kettle to Scale & Open UR10e (0.389 rad)"]
    ReturnKettle --> VisKettleRet["verify_kettle_returned(timeout=3.5s polling)"]
    VisKettleRet -->|"Not detected / camera fail"| RecovWait
    VisKettleRet -->|"Kettle Verified"| PostScale["0.8s settle -> scale.read_mass_g()\ndispensed_g = pre_mass - post_mass\nerror_g = dispensed_g - dose_ml"]
  end

  PostScale --> Done(["P10 Home -> TASK_COMPLETED -> 5s -> IDLE"])

  subgraph FaultRecovery["Operator Fault Recovery (clear_fault)"]
    ScaleFault --> ClearCmd["Operator clicks Clear Fault (clear_fault)"]
    VisPreFault --> ClearCmd
    PourFault --> ClearCmd
    RecovWait --> ClearCmd
    ClearCmd --> ReVerify["Re-verify: ROS2 controllers ready +\nScale connected & >= minRequiredCoffeeG +\nCamera OK & missing kettle/cup resolved"]
    ReVerify -->|"Unresolved"| StayFault["Reject clear_fault (Stay in TASK_FAILED)"]
    ReVerify -->|"Resolved (from wait_for_fault_recovery)"| ResumeOrder["Resume Paused Order Step"]
    ReVerify -->|"Resolved (from aborted order)"| ResetIdle["Return to IDLE (READY)"]
  end
```

---

## Slide 6 — Testing and Evaluation: Pouring (System A & System B RTDE)

### Slide Bullets
- **What:** Weight-compensated `90 ml` & `120 ml` pouring across the full conical kettle (`170–1024 g` net; `620 g` empty tare in System A, `629 g` in System B).
- **How:** ESP32-C6 scale (`115200` baud) computes `LOOKUP_TABLE_V2` tilt + fill/dose corrections + high-fill hold-time scaling (`1.50–2.83 s` above `900 g` vs `6.00 s` mid-fill), pivoting around `Kettle_Tip_TCP` (`< 1 mm` drift offline). Cup weighed after serving (`~6–7 g` empty cup included in `cup_raw_weight_g`).
- **System A Results (Dec 11 Physical):**
  - **`90 ml` validated (`386–983 g` net):** `86.6–99.5 g` cup raw (`91.8–106.1 g` scale dispensed).
  - **`120 ml` validated (`511–983 g` net):** `120.0–130.6 g` cup raw (`125.7–136.3 g` scale dispensed); `746 g` repeatability within **`0.7 g` scale / `1.0 g` cup**.
  - **Low-fill (`170.5 g`, `289.4 g`):** `78.7 g` / `113.3 g` cup → raised to `110.39°` / `101.04°` (pending re-test); `180 ml` kept disabled.
- **System B RTDE Results (Dec 3 & Dec 7 Physical):**
  - **`120 ml` (`534.6 g` net, `-1.8°` offset):** **`125.0 g` cup gross** (vs `94.5 g` un-offset).
  - **Dec 7 `90 ml` RTDE sweep (`514–999 g` net):** `70.6–179.2 g` scale dispensed (high-fill surge motivated System A hold-time scaling).

### Slide Table — Validated Physical Pouring Bands (System A, Dec 11)
| Net Fill | Order | Pour Angle | Hold Time | Scale Dispensed | Cup Raw Weight |
|---:|---|---:|---:|---:|---:|
| `982.8 g` | `120 ml` | `53.76°` | `2.83 s` | `127.2 g` (`+7.2 g`) | `120.5 g` |
| `982.9 g` | `90 ml` | `52.15°` | `2.12 s` | `106.1 g` (`+16.1 g`) | `99.5 g` |
| `876.7 g` | `120 ml` | `60.42°` | `3.60 s` | `130.1 g` (`+10.1 g`) | `124.0 g` |
| `876.7 g` | `90 ml` | `57.63°` | `6.00 s` | `97.6 g` (`+7.6 g`) | `90.9 g` |
| `746.4 g` | `120 ml` | `67.10°` | `6.00 s` | `136.3 g` (`+16.3 g`) | `130.6 g` |
| `610.0 g` | `90 ml` | `73.41°` | `4.21 s` | `98.5 g` (`+8.5 g`) | `92.8 g` |
| `511.7 g` | `120 ml` | `82.35°` | `6.00 s` | `125.7 g` (`+5.7 g`) | `120.0 g` |
| `386.3 g` | `90 ml` | `89.54°` | `6.00 s` | `96.9 g` (`+6.9 g`) | `90.9 g` |

### Slide Table — System B RTDE Physical Sweep (Dec 7, `90 ml`, `629 g` Empty Tare)
*(Source: `Dec07_RTDE_Backup_Evaluation.csv` — `4` dry-run checks + `1` dry-cycle `112.37 s` (`0 g`) + `10` physical pours: `85%` (`n=5`, mean `104.10 s`, `113.9 g`) and `100%` (`n=5`, mean `90.94 s`, `107.2 g`).)*

| Timestamp | Mode | Dose | Pre Net | Angle | Dispensed (Scale) | Cycle Time | Speed |
|---|---|---:|---:|---:|---:|---:|---:|
| `17:05:39` | `physical` | `90 ml` | `998.8 g` | `-53.47°` | `179.2 g` | `96.85 s` | `85%` |
| `17:11:15` | `physical` | `90 ml` | `820.1 g` | `-62.12°` | `124.0 g` | `101.16 s` | `85%` |
| `17:14:29` | `physical` | `90 ml` | `696.0 g` | `-69.13°` | `75.2 g` | `104.81 s` | `85%` |
| `17:17:21` | `physical` | `90 ml` | `620.8 g` | `-73.86°` | `107.0 g` | `107.20 s` | `85%` |
| `17:20:38` | `physical` | `90 ml` | `513.9 g` | `-80.29°` | `84.1 g` | `110.47 s` | `85%` |
| `17:28:19` | `physical` | `90 ml` | `977.2 g` | `-54.88°` | `165.8 g` | `85.23 s` | `100%` |
| `17:31:04` | `physical` | `90 ml` | `811.5 g` | `-62.67°` | `108.6 g` | `88.72 s` | `100%` |
| `17:33:07` | `physical` | `90 ml` | `702.8 g` | `-68.70°` | `70.6 g` | `91.32 s` | `100%` |
| `17:35:26` | `physical` | `90 ml` | `632.3 g` | `-73.16°` | `102.6 g` | `93.44 s` | `100%` |
| `17:37:35` | `physical` | `90 ml` | `529.1 g` | `-79.37°` | `88.5 g` | `95.97 s` | `100%` |

### Embedded Figure — Kettle Pouring Calibration Flow
![Kettle Pouring Calibration Flow](diagrams/04_kettle_pouring_calibration.png)

### Embedded Mermaid Source — Kettle Pouring Calibration Flow
```mermaid
flowchart LR
  Scale["ESP32 Scale Gross Mass (g)\n/dev/ttyACM* or Dummy"] -->|"Subtract EMPTY_KETTLE_MASS_G = 620.0 g\n(629.0 g in Backup RTDE)"| Net["Net Coffee Mass (ml ~= g)\npre_net"]
  Net -->|"Check pre_net >= dose_ml + 50.0 ml"| Guard{"Sufficient\nLiquid?"}
  Guard -->|"No"| Reject["Reject Order (TASK_FAILED)"]
  Guard -->|"Yes"| Rem["remaining_ml = clip(pre_net - dose_ml, 50, 1000)"]

  Rem -->|"Linear interp"| Base["LOOKUP_TABLE_V2 (26.11.2026)\n50..1000 ml -> 104.16..44.68 deg"]
  Rem -->|"Piecewise anchors"| Mid["mid_fill_corr\n(180..-5.10 to 800..0.00 deg)"]
  Net -->|"Piecewise anchors"| Fill["fill_offset_deg\n(170..4.00 to 1000..-2.30 deg)"]
  Net -->|"120ml / 90ml dose bands"| Dose["dose_corr\n(+1.82 deg @875g 120ml | -0.85 deg @610g 90ml)"]

  Base --> Sum["angle_deg = clip(base - mid_fill + fill_off + dose_corr, 30, 115)"]
  Mid --> Sum
  Fill --> Sum
  Dose --> Sum

  Net -->|"compute_pour_hold_time_s(pre_net, base_hold_s=6.0, dose_ml)"| Hold["Effective Hold Time (s)\n6.0s mid-fill | 1.50-2.83s >900g | 3.60s @875g 120ml"]

  Sum --> Pivot["plan_spout_tcp_pour()\nPivot around Kettle_Tip_TCP [-0.17675, 0.04026, 0.17411] m\nPure -Y rotation -> 18-step IK"]
  Hold --> Pivot
```

---

## Slide 7 — Testing and Evaluation: End-to-End (System A vs System B RTDE)

### Slide Bullets
- **What:** Full order lifecycle from HMI (`:3000` / `:8090`) → Scale & Vision gates → Dual-arm pick, pour, serve & home.
- **Simulation Optimization (System A):** `Baseline` (`87.58 s`, `25` stops, `9.20 m`) → `Coordinated` (`55.38 s`, `-36.8%`, `19` stops, `8.17 m`, `23.9 mm` min clearance).
- **Physical End-to-End Results:**
  - **System A (`coordinated`, Dec 11):** **`32` completed cycles**, **`0` collisions** (`25.7 mm` min PyBullet clearance), `2` pre-pour vision faults safely halted.
  - **System B (PolyScope RTDE, Dec 7):** **`10/10` completed cycles** (`5` @ `85%`, `5` @ `100%` speed); `ControllerOwnershipLock` (`--takeover`) prevents dual-system conflict.

### Slide Table — System A vs System B End-to-End Comparison
| Metric | System A (Main Autonomous — Dec 11) | System B (PolyScope RTDE — Dec 7) |
|---|---|---|
| **Control Stack** | ROS 2 + MoveIt + PyBullet + `:8765` WS | Zero-ROS2 Python `ur-rtde` + Digital I/O |
| **Completed Physical Runs** | **`32`** (`90 ml` & `120 ml`, `coordinated`) | **`10`** (`90 ml` sweep, `5` @ `85%` + `5` @ `100%`) |
| **Cycle Time (`85%` speed)** | **`89.67 – 97.76 s`** (`n = 11`, mean `95.25 s`) | **`96.85 – 110.47 s`** (`n = 5`, mean `104.10 s`) |
| **Cycle Time (`100%` speed)** | **`84.80 – 91.46 s`** (`n = 17`, mean `87.61 s`) | **`85.23 – 95.97 s`** (`n = 5`, mean `90.94 s`) |
| **Safety / Fault Gating** | `25.7 mm` PyBullet clearance + Vision + Grasp checks | `ControllerOwnershipLock` (`--takeover`) + `50 s + DONE` gate |

### Embedded Figures — Optimization & 3D Cartesian Paths
![Cycle Time Across Optimization Iterations and Profiles](figures/cycle_time_and_iterations.png)

![3D Tool0 Cartesian Paths: Baseline vs Fastest](figures/cartesian_paths_3d_baseline_vs_fastest.png)
