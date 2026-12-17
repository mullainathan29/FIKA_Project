# Group Final Project Report – Design and Development Project II (VP774A)

**Project Title:** Collaborative Coffee Robots (FIKA)  
**Course:** Design and Development Project II (VP774A) – University of Skövde  
**Facility:** ASSAR Industrial Innovation Arena, Skövde  
**Project Group:** David Kraehmer, Malcom Paul, Maritza Alban, Mullainathan, Safwan  
**Date:** December 2026

---

## 1. Introduction and Project Objectives

### 1.1 Engineering Problem and Background

Collaborative industrial robots are increasingly deployed in shared human–robot environments, yet coordinating two multi-axis manipulators inside a compact, overlapping workspace remains a challenging mechatronic and software integration problem. Unlike isolated single-arm pick-and-place cells, dual-arm liquid handling introduces tight geometric clearances, coupled timing constraints, variable payload dynamics, and strict safety requirements when interacting with visitors in an open demonstration space.

The **FIKA** (*Collaborative Coffee Robots*) project at the **ASSAR Industrial Innovation Arena** addresses this challenge by transforming a dual-robot benchtop workcell—comprising a **UR10e** (*Kanna-bot*) and a **UR10** (*Koppi-bot*)—into an autonomous coffee-serving demonstration platform. The station receives drink orders from a visitor-facing web interface, verifies workspace readiness using overhead computer vision and a custom load-cell weighing scale, pours hot or room-temperature coffee from a kettle into a cup without collisions, and signals the visitor for safe pickup.

### 1.2 Purpose and Overall Objectives

The primary purpose of the project was to design, implement, integrate, and evaluate a reliable, safe, and visually engaging dual-arm robotic coffee system suitable for public demonstrations at ASSAR and continued development by future student cohorts. Specifically, the group aimed to achieve:

1. **Coordinated Dual-Arm Execution:** Synchronize the UR10e (kettle manipulation and pouring) and UR10 (cup handling and serving) within a shared workspace without self-collision, table collision, or wrist singularities.
2. **Closed-Loop Perception and Weighing:** Replace blind waypoint execution with overhead camera verification of cup and kettle poses and real-time kettle mass measurement to adjust pouring parameters dynamically.
3. **Intuitive Human–Machine Interaction (HMI):** Provide a multilingual, mobile-accessible web ordering interface with live order progress tracking, operator fault recovery, and technician diagnostics.
4. **Quantitative Engineering Validation:** Benchmark cycle time, pouring mass accuracy, vision localization error, and modeled collision clearances against predefined acceptance criteria.

### 1.3 Project Scope, Limitations, and Main Requirements

At project initiation, ten core requirements (**R1–R10**) were defined in the *Project Plan*:

| ID | Requirement Summary | Target / Acceptance Criterion | Final Scope Status |
| :--- | :--- | :--- | :--- |
| **R1** | Order-driven HMI | Accept coffee orders & display live progress | **Achieved** (Nuxt 4 SPA, 5 languages) |
| **R2** | Dual-arm coordination | Zero collisions across 20 dry test cycles | **Achieved** (Approaches 1 & 2) |
| **R3** | Vision localization | ≥ 90% cup/kettle detection & pose check | **Achieved** (YOLO26n-Pose + Homography) |
| **R4** | Kettle weighing & pouring | Accurate dosing for 90 ml & 120 ml orders | **Achieved for 90/120 ml** (180 ml disabled) |
| **R5** | Cup handling & serving | Reliable pick, pour-position hold, & serve | **Achieved** (paper cups; mugs dropped) |
| **R6** | Safety & protective stops | Collaborative speed/force limits & E-stop | **Achieved** (100 N limit, speed scaling) |
| **R7** | Fault detection & recovery | Graceful halt on missing object/low coffee | **Achieved** (HMI fault states & clear) |
| **R8** | Cycle time performance | Competitive public-demo serving speed | **Achieved** (87.6–97.5 s physical mean) |
| **R9** | Modularity & handover | Documented code, CAD, & reproducible setup | **Achieved** (Git repo, URDF, manuals) |
| **R10** | Extended drink options | Milk pouring, ceramic mugs, *Stylish Pour* | **Deferred** (out of final demo scope) |

**Scope Boundaries and Practical Limitations:**  
To prioritize reliability for the public ASSAR demonstration within the semester timeline, several stretch features from the initial concept—specifically **milk dispensing**, **ceramic mugs** (which introduced higher weight and handle-orientation sensitivity), a **conveyor feed**, and the theatrical **Stylish Pour** mid-air dual-arm pour—were excluded from the final production configuration. Final physical validation focused on **black coffee** dispensed into standard disposable paper cups for **90 ml (Small)** and **120 ml (Medium)** orders, while **180 ml (Large)** remained disabled in the HMI pending additional high-angle pour calibration.

---

## 2. Technical Approach and Solution

### 2.1 Developed System and Prototype Overview

The physical FIKA workcell (Figure 1) is mounted on an extruded aluminum T-slot table at ASSAR. A **UR10e** (*Kanna-bot*, CB5/PolyScope 5.21) equipped with a **Robotiq 2F-85** parallel gripper is dedicated to kettle handling and pouring. Opposite it, a **UR10** (*Koppi-bot*, CB3/PolyScope 3.15) with a second **Robotiq 2F-85** gripper handles cup pickup, presentation at the pour zone, and delivery to the customer serving area. An overhead **Logitech C922** 1080p webcam mounted on an aluminum gantry monitors the **410 × 310 mm** cup and kettle staging board, while a custom **ESP32-C6 + HX711** load-cell scale beneath a 3D-printed centering plate measures kettle mass in real time.

![Full physical FIKA dual-arm workcell at ASSAR](figures/group_report/fig01_assar_full_cell.jpg)
*Figure 1: Complete physical FIKA workcell at ASSAR Industrial Innovation Arena, showing the UR10e (left) and UR10 (right), overhead camera gantry, kettle on the scale plate, cup staging zone, iPad ordering HMI, and dual status displays.*

Before physical deployment, the cell geometry—including robot base mounts, table extrusion profile, camera gantry, and staging board—was modeled in **SolidWorks** (Figure 2) and exported to URDF/SRDF for kinematic reachability and collision-clearance studies.

![SolidWorks top-down CAD assembly](figures/group_report/fig02_solidworks_top_cad.png)
*Figure 2: SolidWorks top-down CAD assembly of the dual-arm aluminum table, robot mounting plates, and overhead camera gantry.*

### 2.2 Dual Control Approaches: PolyScope/RTDE vs. ROS 2 External Control

A defining technical aspect of the project is that the group developed and validated **two complementary control architectures** to mitigate integration risk and balance simplicity against advanced autonomy:

1. **Approach 1 – PolyScope + RTDE + Digital I/O (Baseline Production Path):**  
   Each robot executes native **UR PolyScope** programs locally on its teach pendant. A lightweight Python script (`Polyscope_rtde_runner.py`) communicates with the UR10e over **RTDE** (Real-Time Data Exchange, `REG 42`) to pass order start triggers and calculated pour angles, while inter-robot synchronization between the UR10e and UR10 relies on **7 hard-wired 24 V Digital I/O signals** (`DO0–DO6` ↔ `DI0–DI3`). This approach directly fulfills the original Project Plan's non-ROS architecture and provides deterministic local motion.
2. **Approach 2 – ROS 2 Jazzy Supervisory Controller + PyBullet Digital Twin (Full Autonomous Path):**  
   Both robots run in **External Control** mode (`ur_robot_driver` via `ros2_control`) supervised by a central Python/ROS 2 orchestrator (`fika_autonomous_core`). A live **PyBullet** planning scene (`UnifiedPlanningScene`) enforces **20 mm** minimum link-to-link and link-to-table clearances using exact CAD meshes, computes **Kettle_Tip_TCP** spout-centered pouring trajectories, gates execution on live **YOLO26n-Pose** vision and **ESP32 scale** telemetry, and synchronizes state over **WebSocket (`:8765`)** to the Nuxt 4 HMI and RViz2 digital twin (Figure 3).

![RViz2 digital twin and Nuxt 4 HMI](figures/group_report/fig03_rviz_hmi_digital_twin.png)
*Figure 3: Approach 2 supervisory execution pairing the RViz2 dual-arm digital twin (right) with the live Nuxt 4 customer order-tracking HMI (left).*

### 2.3 Subsystem Architectures and Interfaces

#### 2.3.1 Hardware, Mechanical Adaptation, and Spout Kinematics
- **Shared Workpiece Frame:** Both robots were calibrated to a common 4-point physical origin on the staging board (`X`, `Y`, `Z` aligned to the table corner) so vision coordinates and planned poses map consistently across both manipulators.
- **3D-Printed Scale Centering Plate:** Because the bare load cell lacked repeatable kettle placement, a **Ø140 mm × 2.2 mm** PLA plate with three **3.00 mm** high self-centering wedges spaced at **0° / 120° / 240°** was designed and printed on a **Bambu Lab H2S** (`40.3 g` PLA, `54 min` print time, `50 mm` radial capture zone) (Figure 6).
- **Kettle and Gripper Fixes:** Cable ties were added to lock the kettle lid closed during steep tilts and to reinforce Robotiq 2F-85 finger pad retention.
- **Kettle_Tip_TCP Pivot:** Rotating the kettle around the robot flange shifted the spout by **37.6 mm**, risking cup misses. Both approaches shifted the active Tool Center Point (`Kettle_Tip_TCP`) to the physical spout tip (`pose_trans` in PolyScope; URDF kinematic offset in ROS 2) so tilt rotations keep the spout stationary above the cup.

#### 2.3.2 Vision and Perception (WP2)
- **Camera & Homography:** Overhead Logitech C922 frames (`1920 × 1080`) are rectified using a 4-point perspective transform (`cv2.getPerspectiveTransform` / `cv2.warpPerspective`) mapped to a **410 × 310 mm** metric board frame.
- **YOLO26n-Pose Model:** A custom pose-estimation model (`best.pt`) was trained on **686** CVAT-annotated images (**580** train / **65** validation / **41** test) to detect circular cups (`c_cup_pose`) and kettle keypoints (center, spout, handle) simultaneously, outputting 2D position, orientation angle, and confidence score.

#### 2.3.3 Weighing Scale and Pouring Model (WP3 / WP4)
- **ESP32-C6 + HX711 Scale:** An HX711 24-bit ADC (`GPIO 18` DT, `GPIO 19` SCK) wired to a strain-gauge load cell streams filtered **5 Hz** (5-sample mean) mass readings over USB serial (`115200 baud`, commands `t` tare, `c<g>` calibrate, `r` raw ADC).
- **Pouring Lookup & Interpolation:** Using a **36-experiment** empirical dataset (`pouring_math.py`) spanning fill levels and target volumes, the controller interpolates the tilt angle θ from net remaining coffee mass (*M*<sub>gross</sub> − *M*<sub>tare</sub>) and scales the hold duration dynamically around a trapezoidal flow-rate profile (Figure 11).

#### 2.3.4 Customer HMI and Communications (WP3)
- **Nuxt 4 / Vue SPA:** Built with Pinia state stores and Tailwind CSS, offering **5 languages** (English, Swedish, Tamil, Arabic, Spanish), mobile QR ordering, live step-by-step progress, pickup confirmation, and a **PIN-protected technician mode** for manual tare/calibration, fault clearing, and live telemetry.
- **Communication Evolution:** Early integration (`test` branch) used HTTP polling (`GET /api/state`, `POST /api/orders`) via Nitro server routes. The final ROS 2 architecture upgraded this to a persistent **WebSocket (`ws://localhost:8765`)** bridge for sub-second telemetry synchronization across the kiosk, digital twin, and mobile clients.

### 2.4 Design Justifications and Changes from Original Project Plan

| Area | Original Project Plan | Final Implemented Solution | Engineering Justification |
| :--- | :--- | :--- | :--- |
| **Robot Control** | PolyScope only; ROS 2 marked *Out of Scope* | Dual paths: PolyScope/RTDE (Approach 1) + ROS 2/PyBullet (Approach 2) | Approach 1 guaranteed baseline reliability; Approach 2 enabled 20 mm PyBullet collision checking, coordinated speedups, and live sensor fusion. |
| **Vision** | OpenCV edge/color or basic YOLO bounding box | **YOLO26n-Pose** (`best.pt`) + 4-pt homography | Keypoint skeleton directly yields spout orientation and center robustness under varying ASSAR lighting. |
| **Scale Interface** | Analog **0–10 V** signal into UR10e analog input | **ESP32-C6 + HX711** over USB Serial (`115200 baud`) | Eliminated analog noise/voltage-divider drift; enabled software tare, calibration, and direct Python/ROS 2 ingestion. |
| **Web Stack** | Plain HTML/CSS/JS + FastAPI | **Nuxt 4** (Vue/Pinia) + WebSocket `:8765` | Provided reactive state management, multi-language support, and mobile QR responsiveness. |
| **Drink Scope** | Black coffee + milk, 90/120/180 ml, *Stylish Pour* | Black coffee, **90 ml & 120 ml** paper cups | Focused calibration effort on repeatable single-beverage accuracy; 180 ml & milk deferred for safety. |

---

## 3. Implementation and Development

### 3.1 Development and Integration Workflow

Implementation was structured across five work packages (**WP1–WP5**):
- **WP1 (Robot Programming & Cell Coordination – David & Safwan):** Established the shared workpiece frame on both teach pendants, programmed native PolyScope pick/pour/serve routines, implemented the 7-signal Digital I/O handshake (`DO0–DO6` ↔ `DI0–DI3`), and built the Python RTDE runner (`REG 42`: `1=READY`, `0=RUNNING`, `2=DONE`; timeouts `60 s` ready, `5 s` ack, `180 s` cycle) (Figures 4 and 5).
- **WP2 (Vision & Perception – Maritza):** Built the overhead camera calibration pipeline, curated and labeled 686 images in CVAT, trained `best.pt`, and packaged `CoffeeVision` for integration into `VisionBridge` (`vision_bridge.py`).
- **WP3 (Supervisory Control, Scale & HMI – Mullainathan & Malcom):** Developed the `Scale_FikaRobot` ESP32-C6 firmware, Nuxt 4 HMI (`SupervisorBackend` abstraction supporting HTTP and WebSocket), and the ROS 2 + PyBullet supervisory stack (`UnifiedPlanningScene`, `Kettle_Tip_TCP` IK solver, `ExecutionVerifier`, `GripperVerifier`, `ControllerOwnershipLock`).
- **WP4 (Mechanical Setup – Safwan, Malcom & David):** Designed and 3D-printed the `Ø140 mm` scale centering plate, mounted the load cell and HX711 breakout board, and secured the kettle lid and cable routing (Figures 6 and 7).
- **WP5 (System Integration & Evaluation – All Members):** Conducted URSim simulation, Dec 3 ASSAR public demo, Dec 7 RTDE physical trials, and Dec 11 ROS 2 External Control evaluation.

![Approach 1 RTDE and Digital I/O sequence](figures/group_report/fig04_rtde_sequence_diagram.png)
*Figure 4: Approach 1 communication sequence linking Scale/HMI, Python RTDE runner (`REG 42`), UR10e (Kanna-bot), and UR10 (Koppi-bot) via Digital I/O.*

![Approach 1 PolyScope and RTDE development environment](figures/group_report/fig05_rtde_pendant_setup.png)
*Figure 5: Approach 1 development environment showing URSim/PolyScope programming alongside the Python RTDE runner and physical UR teach pendant.*

![3D-printed scale centering plate](figures/group_report/fig06_scale_plate_cad_print.png)
*Figure 6: WP4 3D-printed PLA scale centering plate (Ø140 mm, three 3.00 mm wedges at 0°/120°/240°, 50 mm capture zone) mounted onto the load cell.*

![Scale electronics and kettle lid retention](figures/group_report/fig07_scale_kettle_assembly.jpeg)
*Figure 7: WP3/WP4 physical assembly of the HX711 ADC (left), ESP32-C6 wiring on the staging board (center), and cable-tie kettle lid retention on the centering plate (right).*

![Nuxt 4 customer HMI screens](figures/group_report/fig08_hmi_screens_flow.png)
*Figure 8: Nuxt 4 customer HMI flow showing drink customization (left), live order progress steps (center), and pickup confirmation (right).*

![Homography calibration and rectified board](figures/group_report/fig09_homography_calibration.png)
*Figure 9: Overhead camera 4-point homography selection (left) and rectified 410 × 310 mm workspace image (right).*

![YOLO26n-Pose live verification](figures/group_report/fig10_yolo_pose_verification.jpeg)
*Figure 10: Live YOLO26n-Pose verification showing cup center tolerance (yellow circle) and kettle center/orientation verification (magenta circle and vector).*

### 3.2 Key Technical Challenges and Engineering Solutions

1. **Self-Collision & Sim-to-Real Clearance Mismatch:**  
   Early URDF setups contained **18** overly permissive SRDF Allowed Collision Matrix (ACM) exemptions, masking potential near-misses during dual-arm crossover. Removing those 18 exemptions in PyBullet `UnifiedPlanningScene` and enforcing a strict **20 mm** clearance margin eliminated hidden collisions, yielding a verified **25.7 mm** minimum physical-run modeled clearance.
2. **Premature Execution & Stale Digital I/O:**  
   In early multi-robot tests, Koppi-bot or Kanna-bot occasionally advanced before gripper closure completed or reacted to latched outputs from an aborted cycle. In Approach 1, Safwan added explicit startup `DO` reset initialization; in Approach 2, `ExecutionVerifier` (`<= 0.25 s` timestamp, `<= 0.015 rad` joint error, `<= 8 mm` TCP error) and `GripperVerifier` enforced closed-loop confirmation before state transitions.
3. **Kettle Spout Drift (`37.6 mm` Shift) & Trajectory Optimization:**  
   Rotating around the wrist flange caused the spout to sweep laterally by **37.6 mm**. Switching to `Kettle_Tip_TCP` reduced modeled spout drift to **< 1 mm**. Furthermore, profiling **5** trajectory strategies in PyBullet (`baseline`, `balanced`, `optimized`, `fast`, `coordinated`) cut simulated cycle time from **87.58 s** down to **55.38 s (-36.8%)** by overlapping safe non-conflicting robot motions while maintaining **>= 23.8 mm** clearance (Figure 14).
4. **Post-Serve Camera Occlusion (`P8` Retreat):**  
   After Koppi-bot placed the filled cup at the serving zone, its arm occluded the overhead camera's view of the cup, causing false `TASK_FAILED` vision faults. Adding an intermediate **`P8` retreat waypoint** cleared the camera line-of-sight prior to running `verify_cup_returned()`.
5. **Controller Ownership Conflicts:**  
   Concurrent scripts attempting to command the UR controllers caused socket/RTDE contention. A file-backed `ControllerOwnershipLock` (`/tmp/fika_controller_ownership.lock`) was implemented to guarantee mutually exclusive robot control.
6. **Pouring Angle & Hold Time Calibration:**  
   Fixed-angle pouring under- or over-filled cups as kettle fill level dropped. By combining the 36-point empirical lookup table with trapezoidal flow-rate hold scaling (Figure 11) and live scale pre-weighing, pouring error was reduced by more than half between Dec 7 and Dec 11.

![Trapezoidal flow-rate pouring profile](figures/group_report/fig11_pouring_trapezoid_model.png)
*Figure 11: Trapezoidal flow-rate pouring model illustrating tilt-in (Phase I), steady-angle hold (Phase II), and tilt-back (Phase III).*

---

## 4. Testing and Evaluation

### 4.1 Evaluation Methodology

Because the FIKA cell integrates vision, weighing, kinematics, and dual-robot synchronization, testing progressed from **subsystem bench verification** to **digital-twin simulation** and **full-cell physical trials**:

1. **Vision Calibration & Pose Accuracy (WP2):** A 48-point physical coordinate grid (`50 mm` spacing) measured homography reprojection error; static and lighting-varied trials evaluated `YOLO26n-Pose` localization against known board markers (Figure 13).
2. **Scale Accuracy & Firmware Diagnostics (WP3):** The ESP32-C6 + HX711 scale was benchmarked against a commercial digital reference scale using three known masses (cup, kettle, 1 L bottle) via `tools/check_scale.py` (Figure 12).
3. **Simulation & Trajectory Profiling (WP3):** PyBullet and RViz2 simulated all 5 trajectory profiles (`baseline` through `coordinated`) and fault recovery paths before physical execution.
4. **Physical End-to-End Integration Trials (WP5):**
   - **Dec 3 Public Demo (ASSAR):** Full visitor-facing test with iPad HMI, live dual-arm serving, and scale/vision checks.
   - **Dec 7 Approach 1 Evaluation (PolyScope/RTDE):** **10** consecutive `90 ml` physical pours at `85%` (`n=5`) and `100%` (`n=5`) pendant speeds.
   - **Dec 11 Approach 2 Evaluation (ROS 2 External Control):** **34** physical trials (`32` completed) spanning `90 ml` and `120 ml` orders at `85%` (`n=11`) and `100%` (`n=17`) speeds, plus `2` retest-flagged `180 ml`/outlier runs.

![Scale verification against reference kitchen scale](figures/group_report/fig12_scale_verification_test.jpeg)
*Figure 12: Weighing scale bench verification comparing the reference digital scale (left: 273 g cup, 617 g kettle) against the ESP32-C6 + HX711 diagnostic output (right: 274.0 g and 620.6 g).*

![48-point camera calibration grid](figures/group_report/fig13_yolo_48pt_grid.png)
*Figure 13: 48-point rectified workspace grid verification used to quantify overhead camera homography accuracy.*

### 4.2 Quantitative Test Results

#### 4.2.1 Vision and Scale Subsystem Performance

| Subsystem & Metric | Sample / Condition | Measured Result | Assessment |
| :--- | :--- | :--- | :--- |
| **Camera Homography MAE** | 48-point board grid | **X: 0.46 mm, Y: 1.23 mm** (max 2.00 / 2.50 mm) | Exceeds precision needed for 2F-85 grasp |
| **YOLO26n-Pose (Cup)** | 3 cup positions | **X: 1.37 ± 1.71 mm, Y: 1.61 ± 2.39 mm** | Well within ±25 mm position gate |
| **YOLO26n-Pose (Kettle)** | 4 pos/rot poses | **X: -3.71 ± 7.30 mm, Y: -4.82 ± 5.35 mm** | Accurate center & spout localization |
| **YOLO26n-Pose (Orientation)** | Normal vs. harsh lighting | **-0.21 ± 4.12°** (normal) / **-1.85 ± 8.58°** (lighting) | Within ±15° gate; sensitive to shadows |
| **ESP32 Scale vs. Reference** | Cup (273 g) / Kettle (617 g) / 1 L (~1000 g) | **274.0 g (+0.4%) / 620.6 g (+0.6%) / 996.8 g (-0.3%)** | < 0.6% static error across range |
| **Scale Drift (Dec 11 Live)** | Mid-session empty kettle check | **0.7 g delta** (at 746.9 / 746.4 g gross) | Negligible thermal/creep drift |

#### 4.2.2 Trajectory Optimization (PyBullet Digital Twin)

Running the `UnifiedPlanningScene` across 5 optimization profiles demonstrated a **36.8%** reduction in simulated cycle time while preserving collision safety (Figure 14):

| Trajectory Profile | Simulated Cycle Time (s) | Speedup vs. Baseline | Min. Modeled Clearance (mm) |
| :--- | :---: | :---: | :---: |
| `baseline` | 87.58 | — | ≥ 20.0 |
| `coordinated` (fastest) | **55.38** | **-36.8%** | **≥ 23.8** |

![Cycle time and trajectory optimization comparison](figures/cycle_time_and_iterations.png)
*Figure 14: Simulated cycle-time reduction across trajectory optimization iterations in PyBullet.*

![3D Cartesian paths baseline vs fastest](figures/cartesian_paths_3d_baseline_vs_fastest.png)
*Figure 15: 3D Cartesian path comparison between baseline sequential motion and the fastest coordinated dual-arm profile.*

#### 4.2.3 Physical End-to-End Pouring & Cycle-Time Comparison (Dec 7 vs. Dec 11)

| Metric | Approach 1: PolyScope / RTDE (Dec 7) | Approach 2: ROS 2 External Control (Dec 11) |
| :--- | :--- | :--- |
| **Completed / Attempted Trials** | **10 / 10** (100% completion) | **32 / 34** (94.1% completion; 2 outlier retests) |
| **Orders Tested** | 90 ml only | **90 ml** (`n=15` est.) & **120 ml** (`n=17` est.) |
| **Cycle Time @ 85% Speed** | Mean **104.1 s** (`n=5`) | Mean **95.25 s** (89.67–97.76 s, `n=11`) |
| **Cycle Time @ 100% Speed** | Mean **90.9 s** (`n=5`) | Mean **87.61 s** (84.80–91.46 s, `n=17`) |
| **Overall Mean Cycle Time** | **97.5 s** | **89.1 s** (90 ml) / **92.6 s** (120 ml) |
| **Mean Abs. Mass Error** | **28.9 g** (fixed 10 s hold) | **13.5 g** (90 ml) / **17.3 g** (120 ml) |
| **Modeled Physical Clearance** | Not live-monitored | **25.7 mm** minimum (verified via joint feedback) |

*Note on Sample Sizes & Accuracy:* Approach 1 was tested in **10** controlled `90 ml` runs to establish a hardware baseline, where its fixed `10 s` hold time produced an average `28.9 g` error. Approach 2 ran **34** trials across both `90 ml` and `120 ml` orders using interpolated tilt angles and dynamic hold scaling, cutting mean mass error by **53%** (`13.5 g` on `90 ml`) and reducing `100%`-speed cycle time to **87.61 s**.

### 4.3 Comparison Against Original Success Criteria & Test Limitations

- **Original Test Criteria:** The Project Plan targeted **≥ 18/20** successful black-coffee cycles, **≥ 90%** vision localization reliability, and **20** collision-free dry cycles. Both physical campaigns exceeded the **20-cycle** collision-free threshold cumulatively (**10 + 32 = 42** collision-free physical runs) and met vision reliability targets.
- **Identified Measurement Uncertainties & Gaps:**
  1. **Tare Mass Discrepancy (`620 g` vs. `629 g`):** System A (HMI/scale config) used `620 g` as empty kettle tare while System B (`pouring_math.py`) used `629 g`, introducing a systematic **9 g** offset in net-coffee estimates across runs.
  2. **Gross vs. Net Cup Mass:** During Dec 11 rapid trials, cup weights were recorded as **gross** mass (paper cup + liquid) without subtracting the **~6–7 g** empty paper cup tare in every raw note, requiring explicit tare adjustment during analysis.
  3. **Disabled `180 ml` & Retest Outliers:** Two steep-angle trials yielded **289.4 g** and **170.5 g** dispensed mass; consequently, `180 ml` orders were disabled in the HMI.
  4. **Physical Energy Monitoring Gap:** `EnergyEffortMonitor` computed energy in PyBullet simulation, but physical UR10e/UR10 joint-current telemetry was not logged (`0.0 J` on hardware).
  5. **Dec 3 Demo Freeze:** During the Dec 3 ASSAR public showcase, all subsystems functioned end-to-end until a `ur10e` home-return freeze interrupted one cycle, motivating stronger timeout and ownership-lock handling.

---

## 5. Discussion and Critical Reflection

### 5.1 Achievement of Objectives and Approach Trade-Offs

The group successfully delivered a working, publicly demonstrated dual-arm robotic coffee station that satisfies **9 of 10** core requirements (`R1–R9`) and establishes a strong foundation for `R10`. Developing **both** Approach 1 (PolyScope/RTDE) and Approach 2 (ROS 2 + PyBullet) proved invaluable: Approach 1 de-risked early hardware validation at ASSAR, while Approach 2 unlocked true sensor-driven autonomy (vision verification gates, scale-adaptive pouring, `20 mm` CAD collision checking, and real-time WebSocket HMI sync).

### 5.2 What Worked Well vs. What Did Not Work as Expected

- **Worked Well:** Modular work-package ownership; `Kettle_Tip_TCP` spout-centered IK; the 3D-printed `Ø140 mm` self-centering scale plate; `P8` retreat waypoint for unobstructed vision; and the Nuxt 4 HMI with technician fault recovery.
- **Did Not Work as Expected:** Relying on open-loop timed holds (even with lookup-table interpolation) still left **13.5–17.3 g** average pouring error due to fluid slosh, spout lip surface tension, and kettle fill-level sensitivity. Additionally, overhead camera orientation accuracy degraded from **±4.12°** to **±8.58°** under harsh directional ASSAR hall lighting.

### 5.3 Safety, Reliability, Sustainability, and Ethics

- **Safety & Reliability:** Physical safety is enforced through UR collaborative **100 N** protective stop limits, physical E-stop accessibility, speed scaling (`85%` / `100%`), `20 mm` PyBullet clearance margins, and cable-tie kettle lid retention to prevent hot-liquid spills. Remaining risks include lack of real-time **closed-loop scale cutoff** during pouring (the kettle is lifted off the scale before pouring) and potential USB `/dev/ttyACM*` serial disconnects.
- **Sustainability & Ethics:** Using a **QR-code web app** on visitors' own smartphones eliminated disposable paper tickets and avoided storing any personal user data (privacy-by-design). Rapid prototyping with **40.3 g** of PLA for the centering plate minimized material waste, though physical robot power consumption remains unmeasured (`EnergyEffortMonitor` physical gap).

---

## 6. Future Work and Project Handover

### 6.1 Current Status Summary

| Category | Status | Details |
| :--- | :--- | :--- |
| **Implemented & Physically Tested** | **Complete** | Dual-arm 90/120 ml black coffee service (Approaches 1 & 2), YOLO26n-Pose vision gates, ESP32-C6 scale, Nuxt 4 HMI (5 languages + technician mode), 3D-printed centering plate. |
| **Partially Completed** | **Needs Tuning** | 180 ml large-cup pouring (disabled due to over-pour outliers); physical `EnergyEffortMonitor` joint-current logging. |
| **Not Implemented (Deferred)** | **Future Scope** | Milk pouring, ceramic mugs, *Stylish Pour* mid-air dual-arm pour, automated cup dispenser/conveyor. |

### 6.2 Known Issues and Limitations for Next Cohort

1. **Unify Kettle Tare (`620 g` vs. `629 g`):** Standardize a single shared tare constant across `scale_driver.py`, `pouring_math.py`, and the HMI.
2. **Lighting Sensitivity:** Overhead ASSAR spotlights cast shadows across the white staging board; adding a diffused ring light or polarized filter will stabilize `YOLO26n-Pose` orientation accuracy.
3. **URCap Mode Switching:** Operators must ensure the UR teach pendants have the **External Control** URCap active when running Approach 2, and local PolyScope programs active for Approach 1.
4. **Serial Port Permissions:** Ensure `udev` rules or `dialout` group permissions map the ESP32-C6 consistently (e.g., `/dev/fika_scale`) rather than relying on dynamic `/dev/ttyACM0/1`.

### 6.3 Prioritized Next Steps

1. **Priority 1 – Closed-Loop Pouring or Cup-Side Scale:** Place a compact load cell at the *cup pouring zone* (or use real-time flow estimation) so pouring terminates on target cup mass rather than open-loop hold time—eliminating the `13.5–17.3 g` error and enabling safe **180 ml** service.
2. **Priority 2 – Diffused Overhead Lighting & Cup Dispenser:** Stabilize camera illumination and add a simple mechanical cup stack/dispenser to reduce manual restocking during public demos.
3. **Priority 3 – Enable `EnergyEffortMonitor` Hardware Telemetry:** Read `actual_current` and `actual_voltage` from `ur_robot_driver` / RTDE to quantify energy per cup.
4. **Priority 4 – Extend to Milk / Ceramic Mugs / *Stylish Pour*:** Once closed-loop dosing is verified, re-enable multi-beverage options (`R10`).

---

## Appendices

### Appendix A: Technical Architecture & State Machine Diagrams

![System Architecture](diagrams/01_system_architecture.png)
*Figure A1: End-to-end FIKA software and hardware architecture (Approach 2 ROS 2 Supervisory stack).*

![State Machine and Fault Recovery](diagrams/03_state_machine_and_faults.png)
*Figure A2: Supervisory state machine, vision/scale gates, and operator fault recovery paths.*

![Kettle Pouring Calibration Flow](diagrams/04_kettle_pouring_calibration.png)
*Figure A3: Kettle pre-weighing, lookup-table interpolation, and Kettle_Tip_TCP pouring flow.*

### Appendix B: Work Package Attribution & Repository Structure

| Work Package | Lead & Contributors | Primary Deliverables |
| :--- | :--- | :--- |
| **WP1: Robot Programming & Coordination** | David (Lead, UR10e/RTDE/Coordinator), Safwan (UR10/Digital I/O) | PolyScope programs, `Polyscope_rtde_runner.py`, shared workpiece frame, Digital I/O map |
| **WP2: Vision & Perception** | Maritza (Lead) | Homography calibration, 686-image CVAT dataset, `YOLO26n-Pose` `best.pt`, `CoffeeVision` |
| **WP3: Supervisory Control, Scale & HMI** | Mullainathan (Lead, ROS 2/PyBullet), Malcom (HMI/ESP32 Scale) | `fika_autonomous_core`, `UnifiedPlanningScene`, `Kettle_Tip_TCP`, Nuxt 4 HMI, `Scale_FikaRobot` |
| **WP4: Mechanical Setup** | Safwan (Lead), Malcom, David | 3D-printed `Ø140 mm` centering plate, HX711 mount, cable/lid retention |
| **WP5: Integration & Evaluation** | All 5 Members | URSim verification, Dec 3 demo, Dec 7 RTDE trials, Dec 11 ROS 2 trials |

### Appendix C: Approach 1 Digital I/O & RTDE Interface Summary

- **RTDE Register (`REG 42`):** `1` = `READY`, `0` = `RUNNING`, `2` = `DONE`; Float register passes target pour angle θ `[rad]`.
- **UR10e (`DO`) → UR10 (`DI`):** `DO[3]→DI[3]` (Start cup sequence), `DO[0]→DI[0]` (Kettle at pour pose), `DO[1]→DI[1]` (Pouring complete), `DO[2]→DI[2]` (Kettle returned).
- **UR10 (`DO`) → UR10e (`DI`):** `DO[5]→DI[1]` (Cup robot at safe position), `DO[4]→DI[0]` (Cup positioned under spout).
