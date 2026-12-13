# Timeline, Stages, Decisions & Attribution (`02_timeline_and_contributions.md`)

---

## 1. Repository & Ownership Inventory

### A. Verified Attribution Categories
| Component / Path | Category | Evidence Source | Notes |
|---|---|---|---|
| `Collaborative-robotic-coffee-serving-system/` (`a8b9019`, `fe2f340` + uncommitted URSim/supervisor) | **Mullainathan designed & implemented** | Git `shortlog` (`Mullainathan Venkatachalapathy Hemamalini`), `ReadME.md`, `supervisor/` | 2 committed + uncommitted URSim/orchestrator extensions |
| `fika_ws/src/workcell_urdf/` (URDF/Xacro/SRDF/MoveIt/launch) | **Mullainathan designed & implemented** (with `updated_urdf_model/` needing confirmation) | `docs/final_report_preparation/` confirmation #5, `srdf/workcell_urdf.srdf`, `launch/` | Zero inter-robot ACM exemptions audited in `tests/test_offline_system_audit.py` |
| `fika_autonomous_core/` (`rviz_hmi_server.py`, `scene.py`, `pouring.py`, `execution_verifier.py`, `optimizer.py`, `controller_lock.py`, `energy.py`, etc.) | **Mullainathan designed & implemented** | Module docstrings, `docs/FIKA_PROGRESS_AND_REMAINING_WORK.md`, `tests/` | Core autonomous ROS 2 + PyBullet stack |
| `fika_ws/src/fika_workcell_panel/` (RViz2 Qt C++ panel) | **Mullainathan designed & implemented** (confirm if shared) | `include/fika_workcell_panel/fika_workcell_panel.hpp` | Subscribes to `/fika/process_state`, `/fika/scale_weight` |
| `hmi-reference/` (`f28af3a`, `d434fb2`) | **Teammate's work (Malcolm)** | Git `shortlog` (`Malkithefreshdon`, 5 commits) | Initial Nuxt 4 HMI scaffold + dual scenarios |
| `fika-robot-hmi-main/` | **Integrated & extended by Mullainathan** (based on Malcolm's `hmi-reference/`) | `Collaborative-robotic-coffee-serving-system/ReadME.md` L86–89, `app/pages/twin.vue`, `app/pages/dev/` | Added `/twin`, admin controls, 180 ml gating, global sync |
| `fika_ws/src/Scale_FikaRobot/` | **Teammate's work (Malcolm)** | `docs/final_report_preparation/` confirmation #4, `Scale_FikaRobot/README.md` | ESP32-C6 + HX711 5 kg load cell firmware (`115200` baud) |
| `fika_autonomous_core/scale_driver.py` | **Mullainathan integrated** (ESP32 serial + dummy sim fallback) | `scale_driver.py` L1–40 | Auto-detects `/dev/ttyACM*`, dual-port probe, failure injection |
| `fika_ws/src/vision_model/` | **Teammate's work (Maritza)** | `main_vision_test.py`, `devices/coffee_vision.py`, `best.pt`, `homography.npy` | YOLO Pose + planar homography on C922 |
| `fika_autonomous_core/vision_bridge.py` | **Mullainathan integrated** | `vision_bridge.py` L1–100 | Wraps `CoffeeVision` into Modes A (sim), B (recorded), C (physical) |
| `fika_recorded_waypoints.{csv,json}` (30 poses) | **Teammate's work (David & Safwan)**; audited by Mullainathan | `docs/final_report_preparation/` confirmation #2, `optimization_results/waypoint_analysis.json` | Physically taught Dec 1; classified into 13 fixed + 17 adjustable/redundant |
| `UR10e_Coffee_Pot_Measurements.pdf` & 36-point table | **Teammate's work (Maritza / David & Safwan — see Gap #3)** | `pot_calibration.py` L18–57, `docs/final_report_preparation/` confirmation #3 | Initial 36-point `[RX, RY, RZ]` vs poured mass dataset |
| `polyscope_backup_bridge/` | **Shared / Mullainathan integrated** with David & Safwan's PolyScope/RTDE mapping | `polyscope_rtde_runner.py`, `local_scale_hmi_rtde.py`, `backup_hmi_server.py`, `README.md` | David/Safwan PolyScope + RTDE reg 42; Mullainathan bridge, HMI & launcher |
| `Universal_Robots_ROS2_Driver*`, `ros2_robotiq_gripper/`, `ur_msgs/` | **Third-party** | Upstream ROS 2 packages | Unmodified / standard driver dependencies |

---

## 2. Chronological Engineering Timeline & Problem-Solving Log

### Stage 1: Project Plan & Initial Prototype Supervisor (Sep–Oct 2026)
- **Artifacts:** `Project Plan – Design & Development Project II.pdf` (Sep 21), `hmi-reference/` commits (Oct 12–19), `Collaborative-robotic-coffee-serving-system/` (`a8b9019`, `fe2f340`).
- **Status:** Implemented & tested in mock + URSim (`runtime/ursim-demo/validation/robotA-moving.png`, `robotB-moving.png`).
- **Alternative Discarded:** Direct URScript/Dashboard-only orchestration in `Collaborative-robotic-coffee-serving-system/` lacked a shared 3D dual-arm collision scene and MoveIt/RViz digital twin, motivating the move to ROS 2 + PyBullet (`fika_autonomous_core/`).

### Stage 2: Workcell URDF/SRDF, MoveIt & Hardware Driver Setup (Nov 23–26, 2026)
- **Objective:** Model the dual-arm ASSAR cell (UR10e @ `192.168.50.101`, UR10 @ `192.168.50.102`, Robotiq 2F-85 grippers, table, scale, cup dispenser) and connect `ros2_control`.
- **Symptom & Evidence:** Early SRDF contained **18 inter-robot collision exemptions** (`test_offline_system_audit.py` L55) and CAD-estimated `tool0`→`Kettle_Spout_TCP` differed from the physical kettle.
- **Change:** Removed all 18 inter-robot exemptions (`fika_ws/src/workcell_urdf/config/workcell_urdf.srdf`), standardized `TOOL0_TO_GRIPPER_TCP = [0, 0, 0.145]` m (`config.py` L76), and built `UnifiedPlanningScene` (`scene.py`) with `>= 20.0 mm` clearance checking.

### Stage 3: Integration Concept, Waypoint Recording & Closed-Loop Verification (Nov 26–Dec 1, 2026)
- **Objective:** Replace open-loop trajectory sleeps with closed-loop verification and physical waypoints.
- **Problem A — Execution advancing before confirmed pickup / empty-air grasps:**
  - *Symptom:* In early development, virtual objects could attach and tasks could advance even if physical fingers closed in empty air or before the arm settled.
  - *Root Cause:* Open-loop timing without feedback freshness, joint/Cartesian convergence, or Robotiq knuckle-position gating.
  - *Implementation:* `ExecutionVerifier` & `GripperVerifier` (`execution_verifier.py` L53–120): rejects stale feedback (`> 0.25 s`), joint error `> 0.015 rad`, Cartesian error `> 0.008 m`, orientation error `> 0.030 rad`, requires velocity `< 0.005 rad/s` for `0.40 s`, and rejects empty-air grasps (`> 0.75 rad`). Set `GRIPPER_RELEASE_KETTLE = 0.3890 rad` (`config.py`) so `ur10e` fingers clear the kettle body on approach/release.
  - *Status:* **Fixed & validated** in offline audit (`test_offline_system_audit.py`), simulation parity (`test_simulation_parity.py`), and Dec 11 physical runs (where `Cup 1 missing` and `Camera communication failure` cleanly halted execution into `TASK_FAILED`).
- **Problem B — Simulation-to-real clearance & vision occlusion:**
  - *Symptom (1):* `ur10` mug arm and `ur10e` kettle arm share workspace; simulated clearance checks alone do not account for physical robot settling or teaching tolerances, and early `verify_cup_returned` ran while `ur10` gripper still occluded the cup in the C922 camera view (`Cup 1 not detected on table after serving`).
  - *Implementation:* Kept `20.0 mm` PyBullet clearance margin (worst observed across all 30 poses = `23.8–25.7 mm` internal proximity, `waypoint_analysis.json`), reordered `P8` retreat **before** `verify_cup_returned` (`test_full_autonomous_order_cycle`), and added `3.5 s` polling in `verify_kettle_returned`.
  - *Status:* **Mitigated & physically observed clear** in all 32 completed Dec 11 `coordinated` runs (`25.7 mm` min simulated clearance, zero physical collisions). Note: physical inter-arm distance is not directly measured by an external sensor; clearance is verified via PyBullet FK on joint states.

### Stage 4: Spout-Centered Pouring & Calibration (Nov 26–Dec 11, 2026)
- **Objective:** Achieve accurate `90 ml` and `120 ml` pours across the full kettle fill range (`~170–1024 g` net) without dripping or spilling.
- **Problem A — `37.6 mm` Spout Shift:**
  - *Symptom & Evidence:* CAD-derived `TCP_spout = [-161.04, +70.44, +190.18]` mm (`docs/POURING_SEQUENCE_IMPLEMENTATION.md` L41) differed from the physical UR10e teach-pendant `Kettle_Tip_TCP = [-176.75, +40.26, +174.11]` mm (`config.py` L92) — an exact Euclidean shift of `37.6 mm` (`sqrt(15.71^2 + 30.18^2 + 16.07^2) = 37.63 mm`).
  - *Implementation:* Updated `KETTLE_SPOUT_TIP_IN_TOOL0` & `KETTLE_SPOUT_TIP_ROTVEC` in `config.py` L92–93 and `plan_spout_tcp_pour` (`pouring.py` L245–310) to keep the beak stationary (`< 1 mm` drift offline in `test_spout_tip_tcp_invariance_during_pouring`).
- **Problem B — 36-point PCHIP table vs Conical Kettle Fill & Hold-Time Surge:**
  - *Discarded Approach:* Relying solely on the 36-point `COFFEE_POT_CALIBRATION_TABLE` (`pot_calibration.py`) or fixed `6.0 s` hold time caused massive over-pouring at high fill (`162.9–196.3 g` dispensed at `~964–1024 g` net) and under-pouring at mid/low fill.
  - *Implementation (`pouring.py` L35–156):* Switched active runtime to `LOOKUP_TABLE_V2` (`50..1000 ml -> 104.16..44.68°`) + piecewise `mid_fill_corr` + `fill_offset_deg` + `dose_corr` + `compute_pour_hold_time_s` (tapering hold time down to `1.50–2.83 s` above `900 g` net, and pushing `120 ml` @ `875 g` past the spout-lip flow knee to `60.42° / 3.60 s`).
  - *Observed Result & Remaining Uncertainty:* Validated across `386–983 g` net on Dec 11 (`04_testing_and_evaluation.md`); low-fill adjustments at `289.4 g` (`101.04°`) and `170.5 g` (`110.39°`) were implemented after the last two runs and **remain pending physical re-test**. `180 ml` remains disabled by default.

### Stage 5: Trajectory Optimization, Global HMI Sync & Unified Launchers (Dec 2–11, 2026)
- **Objective:** Reduce cycle time safely, synchronize multi-device customer HMIs (iPad Pro + browsers), and prevent System A / System B conflicts.
- **Implementation:** `optimizer.py` generated 5 profiles (`baseline` `87.58 s` → `balanced` `67.79 s` → `fastest` `58.37 s` → `coordinated` `55.38 s` simulated); `rviz_hmi_server.py` added `execute_dual_trajectory_smooth` (4 staggered overlap windows), single-order backend enforcement, `180 ml` admin toggle persistence, `wait_for_fault_recovery`, and `autonomous_evaluation_log.csv` logging; `controller_lock.py` + `launch_fika_main.sh` / `launch_fika_backup.sh` enforce mutual exclusion.
