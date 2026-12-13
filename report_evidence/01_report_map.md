# Individual Report Map (`01_report_map.md`)

Target length: **4–6 pages** (excluding appendices). Below is the exact mapping from the five required VP774A individual report sections to verified evidence in this pack, plus what to keep in the main text vs move to an appendix.

---

## Section 1: Your Role and Responsibilities (~0.6–0.8 pages)
- **Main Text (keep concise):**
  - System integration lead and autonomous software architect for **System A** (ROS 2 + PyBullet + WebSocket supervisor) and co-architect of **System B** (standalone PolyScope RTDE bridge).
  - Evolution of role: started with CAD/URDF workcell modelling (`workcell_urdf/`) and initial Python supervisor/URSim integration (`Collaborative-robotic-coffee-serving-system/`), then expanded into collision-aware dual-arm planning (`fika_autonomous_core/`), closed-loop execution verification, spout-TCP pouring calibration, and full HMI/sensor integration (`fika-robot-hmi-main/`).
  - Clear teammate boundaries (verified in `02_timeline_and_contributions.md`): Malcolm (initial Nuxt HMI `hmi-reference/` + ESP32-C6 scale firmware `Scale_FikaRobot/`), Maritza (YOLO Pose + homography `vision_model/`), David & Safwan (30 physical waypoints, PolyScope programs, initial RTDE register mapping, and 36-point pot dataset `UR10e_Coffee_Pot_Measurements.pdf`).
- **Appendix:** Full file-by-file ownership & attribution table (`02_timeline_and_contributions.md` §1).

## Section 2: Your Technical Contributions (~1.8–2.2 pages)
Focus on **three deep technical contributions** rather than listing every file:
1. **Dual-Robot Architecture, ACM Safety Audit & Closed-Loop Verification**
   - Cite `fika_ws/src/workcell_urdf/config/workcell_urdf.srdf` (18 inter-robot exemptions removed), `fika_autonomous_core/scene.py` (`>= 20.0 mm` PyBullet clearance), `execution_verifier.py` (`ExecutionVerifier`, `GripperVerifier`), and `controller_lock.py` (System A vs System B mutual exclusion).
   - Include **Diagram 1** (`01_system_architecture.mmd`) or **Diagram 3** (`03_state_machine_and_faults.mmd`).
2. **Spout-Tip TCP Kinematics & Full-Range Pouring Calibration**
   - Explain the `37.6 mm` CAD-to-pendant TCP correction (`KETTLE_SPOUT_TIP_IN_TOOL0`), pure `-Y` rotation IK (`plan_spout_tcp_pour`), and how `LOOKUP_TABLE_V2` + piecewise fill/dose/hold-time scaling (`compute_pour_hold_time_s`) solved high-fill surge (`> 900 g`) and spout-lip threshold variance (`~876 g`).
   - Include **Diagram 4** (`04_kettle_pouring_calibration.mmd`).
3. **Multi-Profile Trajectory Optimization & End-to-End Integration**
   - Summarize `optimizer.py` (5 profiles, preserving 13 fixed targets and `>= 23.8 mm` clearance) and `execute_dual_trajectory_smooth` (4 staggered dual-arm overlap windows), plus integration of ESP32 scale (`scale_driver.py`), YOLO vision (`vision_bridge.py`), and synchronized Nuxt HMI (`:3000` ↔ `:8765`).
- **Appendix:** Pseudocode (`03_system_and_algorithms.md`), full 30-waypoint classification (`waypoint_analysis.json`), and doc-vs-code divergence notes.

## Section 3: Testing, Evaluation and Engineering Judgment (~1.0–1.3 pages)
- **Main Text:**
  - Summarize the **34-test automated offline/simulation suite** (`tests/` + `polyscope_backup_bridge/test_backup_bridge.py`), the **5-profile simulation benchmark** (`87.58 s` baseline → `55.38 s` `coordinated`), and the **Dec 11 physical evaluation** (32 completed `coordinated` runs at `85%` and `100%` pendant speeds, `84.80–97.76 s`, `25.7 mm` min simulated clearance, zero collisions).
  - Show a compact summary table of validated `90 ml` and `120 ml` pours across `386–983 g` net, explicitly noting gross vs net cup weights and `180 ml` remaining disabled pending physical calibration.
  - Discuss safety/reliability judgment: why `clear_fault` re-verifies hardware/vision/scale before resuming, why `0.65` software speed cap is retained, and why `EnergyEffortMonitor` physical values are `0.0 J` (not physically metered).
  - Include `figures/cycle_time_and_iterations.png` (or `cartesian_paths_3d.png`).
- **Appendix:** Full 34-row Dec 11 log (`Dec11_Autonomous_Physical_Evaluation.csv`) and complete `test_matrix.csv`.

## Section 4: Challenges, Problem-Solving and Learning (~0.8–1.0 pages)
- **Main Text:** Pick **3 concrete engineering problems** with `symptom → root cause → fix → verification`:
  1. *Physical collision risk / SRDF ACM exemptions & premature gripper/state transitions* (`18` inter-robot exemptions + unverified grasps → eliminated exemptions, added `ExecutionVerifier` & `GripperVerifier`, `GRIPPER_RELEASE_KETTLE = 0.389 rad`).
  2. *37.6 mm Kettle Spout TCP mismatch & high-fill/knee pouring variance* (CAD estimate vs UR10e pendant TCP + `5.0–6.0 s` fixed hold causing `162.9–196.3 g` high-fill surge and `±25 g` spread at `59.1°` → pendant TCP + fill-dependent hold scaling + pushing `120 ml` @ `876 g` past knee to `60.42° / 3.60 s`).
  3. *False cup-return vision failures (`P8` retreat ordering) & System A/B serial/controller contention* (arm occluding cup in camera frame → reordered `P8` retreat before `verify_cup_returned`; `/dev/ttyACM1` & robot IP contention → `ControllerOwnershipLock` + `--takeover`).
- **Personal Reflection Flag:** Write in your own words what each failure taught you about simulation-to-reality gaps and closed-loop verification.

## Section 5: Reflection on Teamwork and Own Contribution (~0.4–0.6 pages)
- **Main Text (evidence-grounded):**
  - How interfaces decoupled team work: WebSocket JSON (`:8765`), USB serial scale protocol (`<mass> g\n`), YOLO JSON/Python API (`CoffeeVision`), and `polyscope_backup_bridge/` TCP/HTTP/RTDE bridge allowed parallel progress and a safe fallback.
- **Personal Reflection Prompts (you must write these yourself — do not copy generic text):**
  - What worked well when integrating Malcolm's, Maritza's, David's, and Safwan's subsystems?
  - Where did interface mismatches occur (e.g., `620 g` vs `629 g` vs `850 g` empty kettle tare, `tool0` vs `145 mm` TCP, camera `/dev/video0` vs `/dev/video5`) and how would you prevent them earlier?
  - What would you change in version control (e.g., keeping one unified Git repo from Day 1 instead of unversioned folders)?
