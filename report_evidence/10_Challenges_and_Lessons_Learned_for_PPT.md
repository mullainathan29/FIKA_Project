# FIKA Project — Complete Challenges & Lessons Learned (`10_Challenges_and_Lessons_Learned_for_PPT.md`)

**Prepared for:** Team Slide Authors (Safwan, Malcom, Maritza, David, Mullainathan) — **Slides 8–13** (*Challenges and Lessons Learned*)

---

## 1. Overview List (For Slide 8 — Names Only)
1. **Conical Kettle Pouring Dynamics & High-Fill Surge**
2. **Kettle Spout TCP Mismatch (`37.6 mm` Shift) & Pivot Invariance**
3. **Dual-Arm Collision Safety & SRDF Exemption Removal (`18` Exemptions)**
4. **Premature Task Transitions & Unverified Grasps**
5. **Vision Occlusion (`P8` Retreat), Glare & Camera Device Auto-Detection**
6. **Simulation-to-Reality Gap (Cycle Time, Speed Layers & Gripper Clearance)**
7. **System A vs System B Controller & Serial Port Contention**
8. **Cross-Team Integration Mismatches (Tare Weights, Frames & Multi-Client HMI Sync)**
9. **Mechanical & Hardware Limitations (Dispenser Slots 2–3, Camera Mount, Singularity Avoidance)**

---

## 2. Detailed Breakdown by Challenge Area (Slides 10–13)

### Challenge 1 — Kettle Pouring: Spout TCP Drift, Conical Geometry & Flow-Knee Sensitivity *(Slide 10)*
- **1.1 `37.6 mm` Spout TCP Mismatch:**
  - *Problem:* Early CAD/docs (`docs/POURING_SEQUENCE_IMPLEMENTATION.md`) estimated the spout TCP at `[-161.04, +70.44, +190.18]` mm in `tool0`. On the real UR10e, pivoting around that CAD point caused the spout tip to drift away from the cup center during tilting.
  - *Fix:* Measured the physical `Kettle_Tip_TCP` on the UR10e teach pendant (`[-176.75, +40.26, +174.11]` mm, `rotvec = [-1.2163, -1.1851, 1.3631]` rad — a `37.6 mm` shift) and implemented 18-step damped-least-squares IK (`plan_spout_tcp_pour` in `pouring.py`) rotating purely around `-Y`, achieving `< 1 mm` beak drift offline.
- **1.2 High-Fill Surge & Conical Nonlinearity:**
  - *Problem:* Using the 36-point `pot_calibration.py` table or `LOOKUP_TABLE_V2` with a fixed `5.0–6.0 s` hold time caused massive over-pouring when the kettle was nearly full (`162.9–196.3 g` dispensed at `964–1024 g` net in System A; `165.8–179.2 g` at `977–999 g` net in System B RTDE) because the liquid sits right at the spout neck.
  - *Fix:* Added fill-dependent `fill_offset_deg` / `mid_fill_corr` anchors plus `compute_pour_hold_time_s()`, tapering hold duration down to `1.50–2.83 s` above `900 g` net (e.g., `982.8 g` `120 ml` → `127.2 g` dispensed / `120.5 g` cup gross).
- **1.3 Spout-Lip Flow-Knee Variance (`~876 g` & `~747 g`):**
  - *Problem:* At `876 g` net (`120 ml`), six runs between `58.66°` and `59.17°` spanned `98.4–153.4 g` because the angle sat directly on the spout-lip threshold where `±1°` kettle placement/grip variance flipped flow on/off.
  - *Fix:* Pushed `120 ml` @ `876 g` past the knee to `60.42°` with a shorter `3.60 s` hold (`130.1 g` dispensed / `124.0 g` cup gross).
- **Lesson Learned:** With a conical kettle, static angle lookup alone is insufficient—both tilt angle **and** hold duration must adapt to fill level, and operating slightly past the onset knee with a shorter hold is far more repeatable than hovering at the threshold.

---

### Challenge 2 — Supervisory Control & Safety: Collisions, Premature Transitions & Lockout *(Slide 11)*
- **2.1 Dangerous SRDF Collision Exemptions:**
  - *Problem:* Early `workcell_urdf.srdf` contained **18 inter-robot ACM exemptions** between `ur10_*` and `ur10e_*`, hiding potential arm-to-arm collisions from the planner.
  - *Fix:* Removed all 18 inter-robot exemptions (`fika_ws/src/workcell_urdf/config/workcell_urdf.srdf`, audited by `test_srdf_acm_zero_inter_robot_exemptions`) and enforced a `>= 20.0 mm` PyBullet clearance check (`25.7 mm` min in `coordinated` physical runs).
- **2.2 Open-Loop Timing & Unverified Grasps:**
  - *Problem:* Early execution relied on open-loop delays, risking robot motion before settling or virtual object attachment when Robotiq fingers closed in empty air (`0.793 rad`). Also, `ur10e` kettle approach needed `0.389 rad` (`GRIPPER_RELEASE_KETTLE`) instead of full open/approach to clear the kettle body.
  - *Fix:* Implemented `ExecutionVerifier` (freshness `<= 0.25 s`, joint `<= 0.015 rad`, Cartesian `<= 0.008 m`, orient `<= 0.030 rad`, velocity `<= 0.005 rad/s` for `0.40 s`) and `GripperVerifier` (`< 0.75 rad` contact check).
- **2.3 System A vs System B Contention & RTDE Timeouts:**
  - *Problem:* Launching System B (`launch_fika_backup.sh`) while System A held `/dev/ttyACM1` or robot connections failed, and one RTDE backup run hit `120 s` `CYCLE_TIMEOUT` waiting for `DONE`.
  - *Fix:* Implemented `ControllerOwnershipLock` (`/tmp/fika_controller_ownership.lock`) with `--takeover` cleanup, plus `wait_for_fault_recovery()` and `clear_fault` hardware/sensor re-verification in System A.
- **Lesson Learned:** Never trust open-loop sleeps or unverified attachments on physical robots; enforce closed-loop convergence/contact gates and exclusive hardware ownership locks.

---

### Challenge 3 — Vision: Occlusion, Glare, Homography & Device Indexing *(Slide 12)*
- **3.1 Gripper Occlusion During `verify_cup_returned`:**
  - *Problem:* Early Dec 3 physical runs threw `Cup 1 not detected on table after serving` even though the cup was safely placed, because the `ur10` gripper remained directly over the cup in the overhead C922 view.
  - *Fix:* Reordered `P8` arm retreat *before* `verify_cup_returned()`, eliminating false failures across all 32 Dec 11 completed runs (`94.1%` conf).
- **3.2 Kettle-Return Timing & Camera Index Mismatch:**
  - *Problem:* Checking the scale immediately after opening `ur10e` could miss the kettle during retraction; `check_real_robot_setup.py` probed `/dev/video0` (laptop webcam → `[OFFLINE]`) instead of the C922 (`/dev/video5`) and hit a `NameError`.
  - *Fix:* Added `3.5 s` polling in `verify_kettle_returned()`, fixed `/dev/v4l/by-id/` C922 auto-detection (`(1080, 1920, 3)` `[ONLINE]`), and centralized `/dev/video*` ownership in `StationVisionBridge`.
- **3.3 Planar Calibration, Glare & Orientation (Maritza's Pipeline):**
  - *Problem:* Perspective distortion, missing kettle class in pretrained YOLO, lighting glare on stainless steel, and kettle orientation ambiguity.
  - *Fix:* 4-point planar homography (`410 × 310 mm` @ `2 px/mm`), custom YOLO Pose (`best.pt`) with data augmentation + base/handle/spout keypoints (`>= 80%` conf, `±25 mm` XY, `±15°` orient). *(Open handover item: lock C922 exposure/autofocus via `v4l2-ctl` at startup.)*
- **Lesson Learned:** Vision verification must be synchronized with robot kinematics (wait for arm/gripper clearance and retraction) and protected against USB index shifts and specular glare.

---

### Challenge 4 — Integration & Sim-to-Real Differences *(Slide 13)*
- **4.1 Cross-Subsystem Unit & Tare Mismatches:**
  - *Problem:* Early docs assumed `~850 g` empty kettle tare and `0–10 V` analog scale; System A used `620.0 g` (`config.py`), while System B used `629.0 g` (`polyscope_rtde_runner.py`). Waypoints were taught in `tool0` while TCP checks used `+145 mm` `Z` offset.
  - *Fix:* Standardized `config.py`, `task_frames.yaml`, and `test_tool0_vs_tcp_offset_and_task_frames` (`04_Quantitative_Results.csv`).
- **4.2 Simulation vs Physical Speed & Cycle Time Gap:**
  - *Problem:* Simulated `coordinated` cycle time (`55.38 s` at `100%` speed) differed from physical runs (`84.80–91.46 s` at `100%` pendant / `89.67–97.76 s` at `85%` pendant) due to the `0.65` software speed cap (`speedPct = 60%`), physical settling, live vision/scale checks, and the `5 s` pickup dwell.
  - *Note on `100%` Software Speed:* Raising `speedPct` from `60%` to `100%` caps transit passes at `0.65` (`+18%`), but scales pour passes (`0.22 → 0.37`) by `1.67×`, which would invalidate pour calibration—so pendant speed (`100%`) was raised instead.
- **4.3 Multi-Client HMI Synchronization & `180 ml` Safety:**
  - *Problem:* Independent browser sessions could submit duplicate orders or display stale `180 ml` options on an uncalibrated dose.
  - *Fix:* Made `:8765` single-order authoritative (`state_version` broadcasts across iPad/laptop/phone) and disabled `180 ml` by default at both UI and backend (`test_supervisor_180ml_rejection_and_command_ack`).
- **4.4 Version Control & Minor Robot Challenges:**
  - *Problem:* Subsystems lived across separate folders/repos (`hmi-reference/`, `Collaborative-robotic-coffee-serving-system/`, unversioned `fika_autonomous_core/`, `fika_ws/`). Wrist singularities/gimbal lock and cup slots 2–3 teaching constraints were handled via joint-space waypoints (`30` taught poses, `13` fixed targets) and single-cup (`Cup 1`) physical commissioning.
- **Lesson Learned:** Agree on shared coordinate frames, tare constants, and WebSocket/serial contracts on Day 1, and maintain **one unified Git repository** for all code from the start.
