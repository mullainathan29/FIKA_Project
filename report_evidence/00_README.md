# FIKA Evidence Pack — Executive Summary (`00_README.md`)

**Course:** Design and Development Project II (VP774A) — Collaborative Coffee Robots (FIKA) at ASSAR  
**Student:** Mullainathan Venkatachalapathy Hemamalini  
**Workspace Audited:** `/home/mullai/fika` (audit date: `2026-12-13`, read-only snapshot; no project code modified)

---

## 1. Repository & Workspace Overview
- **Git Repositories Found Inside `/home/mullai/fika`:**
  - `Collaborative-robotic-coffee-serving-system/` (branch `main`, 2 commits by Mullainathan: `a8b9019`, `fe2f340`, plus uncommitted URSim demo, coordinator, pouring model, and test files).
  - `hmi-reference/` (branches `main` @ `f28af3a`, `origin/test` @ `d434fb2`; 5 commits by `Malkithefreshdon` / Malcolm).
  - Vendor/ROS 2 repos: `fika_ws/src/ros2_robotiq_gripper/`, `fika_ws/src/Universal_Robots_ROS2_Description/`, `fika_ws/src/ur_msgs/`.
  - `fika_ws/src/Scale_FikaRobot/Scale_FikaRobot/` contains a `.git` metadata directory (ESP32-C6 firmware).
- **Non-Git Workspace Directories (no top-level `.git`):**
  - `fika_autonomous_core/`, `fika_ws/src/workcell_urdf/`, `fika_ws/src/fika_workcell_panel/`, `fika-robot-hmi-main/`, `polyscope_backup_bridge/`, `tests/`, `tools/`, `docs/`. Because there is no top-level Git history for these directories, authorship beyond the two Git repos relies on file headers, docstrings, `docs/final_report_preparation/` confirmations, and timestamps.

---

## 2. Strongest Three Individual Contributions (Evidence-Backed)

1. **Dual-Robot Autonomous Supervisor, Collision-Safe Motion & Closed-Loop Verification (`fika_autonomous_core/`)**
   - Designed and implemented the ROS 2 + PyBullet supervisory backend (`rviz_hmi_server.py`), `UnifiedPlanningScene` (`scene.py`), `ExecutionVerifier` & `GripperVerifier` (`execution_verifier.py`), and `ControllerOwnershipLock` (`controller_lock.py`).
   - Eliminated 18 inter-robot SRDF Allowed Collision Matrix (ACM) exemptions (`fika_ws/src/workcell_urdf/config/workcell_urdf.srdf`, verified by `test_srdf_acm_zero_inter_robot_exemptions`), enforced a `>= 20.0 mm` separation margin (`25.7 mm` measured across Dec 11 physical trials), and gated every trajectory/gripper transition on joint convergence (`< 0.015 rad`), Cartesian error (`< 0.008 m`), velocity settling (`< 0.005 rad/s` for `0.40 s`), freshness (`< 0.25 s`), and grasp contact (`< 0.75 rad` empty-air rejection).
2. **Spout-Tip TCP Pouring Kinematics & Full-Range Weight-Based Calibration (`fika_autonomous_core/pouring.py`, `config.py`)**
   - Replaced the earlier CAD-derived spout estimate (`[-0.16104, +0.07044, +0.19018]` m in `docs/POURING_SEQUENCE_IMPLEMENTATION.md`) with the UR10e teach-pendant `Kettle_Tip_TCP` (`[-0.17675, 0.04026, 0.17411]` m — a `37.6 mm` shift) and implemented pure `-Y` rotation IK (`plan_spout_tcp_pour`, 18 tilt steps, `< 1 mm` beak drift verified offline).
   - Built `compute_pouring_angle_from_weight`, `compute_pour_hold_time_s`, and `compute_90ml_pour_params` / `compute_120ml_pour_params` combining `LOOKUP_TABLE_V2` with piecewise fill/dose/hold-time compensation, validated across `32` completed physical runs on Dec 11 (`170.5 g` to `1024.0 g` net).
3. **End-to-End Integration: Nuxt HMI ↔ WebSocket Supervisor ↔ Scale/Vision ↔ Backup RTDE Bridge**
   - Extended Malcolm's Nuxt 4 HMI (`hmi-reference/` → `fika-robot-hmi-main/`) into a multi-client synchronized kiosk (`/`, `/order`, `/order/status`), admin dashboard (`/dev/*`), and live digital twin (`/twin`) over WebSocket `:8765`, plus unified launchers (`launch_fika_main.sh`, `launch_fika_backup.sh`).
   - Integrated Malcolm's ESP32-C6 USB scale (`scale_driver.py`), Maritza's YOLO Pose + homography vision (`vision_bridge.py` with Modes A/B/C), and David/Safwan's PolyScope RTDE workflow (`polyscope_backup_bridge/`).

---

## 3. Best Figures & Quantitative Test Results

- **Best Existing Figures (copied to `figures/`):**
  - `figures/cycle_time_and_iterations.png` & `figures/cartesian_paths_3d.png` & `figures/joint_kinematics_and_pouring.png` (Dec 2 optimizer benchmark across 5 profiles: `87.58 s` baseline → `55.38 s` simulated `coordinated`, `-36.8%`).
  - `figures/vision_coordinate_verification.png` (Nov 30 camera calibration/homography verification).
  - `figures/ursim_robotA_moving.png`, `figures/ursim_robotB_moving.png`, `figures/hmi_default_ready.png` (Oct 12–19 URSim & HMI validation).
- **Best Physical Test Results (Dec 11, 2026, `autonomous_evaluation_log.csv` + `Dec11_Autonomous_Physical_Evaluation.csv`):**
  - **32 completed physical `coordinated` cycles** (`min_clearance_mm = 25.7 mm`, zero collisions):
    - At `85%` pendant speed (`n=11`, 18:04–19:25): `89.67 – 97.76 s` (mean `95.25 s`).
    - At `100%` pendant speed (`n=17`, 19:30–20:31): `84.80 – 91.46 s` (mean `87.61 s`).
  - **Calibrated Physical Pours (scale dispensed / cup raw weight, empty cup ~`6–7 g`):**
    - `982.8 g` net (`120 ml`): `127.2 g` dispensed / `120.5 g` cup gross (`53.76°`, `2.83 s`).
    - `876.7 g` net (`120 ml`): `130.1 g` dispensed / `124.0 g` cup gross (`60.42°`, `3.60 s`); (`90 ml`): `97.6 g` / `90.9 g` cup (`57.63°`, `6.00 s`).
    - `746.9 g` & `746.4 g` net (`120 ml` repeat): `135.6 g` / `129.6 g` cup and `136.3 g` / `130.6 g` cup (`67.12°` / `67.10°`).
    - `610.0 g` net (`90 ml`): `98.5 g` / `92.8 g` cup (`73.41°`, `4.21 s`); `511.7 g` (`120 ml`): `125.7 g` / `120.0 g` cup (`82.35°`).

---

## 4. Top 5 Questions for Mullainathan (See `06_gaps.md` for full list)
1. **Exact empty cup tare mass:** Was every cup on Dec 11 weighed with the same ~`6–7 g` paper cup (`8.6 g` was derived on Dec 8), or did cup batches vary?
2. **Physical photos & RViz screenshots:** No physical ASSAR cell photos or live `/twin` screenshots exist in `/home/mullai/fika` — can you supply 2–3 lab photos and an RViz/Digital Twin screenshot?
3. **Origin of `LOOKUP_TABLE_V2` (26.11.2026) and `fika_ws/src/updated_urdf_model/`:** Confirm who measured the 39-point `LOOKUP_TABLE_V2` (`50–1000 ml`) and who exported `updated_urdf_model/` vs `workcell_urdf/`.
4. **Physical `180 ml` & post-adjustment low-fill (`170.5 g`, `289.4 g`) trials:** Confirm that `180 ml` remains intentionally uncalibrated/disabled and whether `101.04°` / `110.39°` low-fill tweaks were re-tested.
5. **Physical iPad Pro & Energy Meter:** Confirm whether physical iPad Pro multi-device kiosk testing occurred (and note that `EnergyEffortMonitor` only computes torque-velocity estimates in simulation; physical energy read `0.0 J` on Dec 3).
