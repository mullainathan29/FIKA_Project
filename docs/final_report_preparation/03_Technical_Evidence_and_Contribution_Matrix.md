# Technical Evidence and Contribution Matrix — FIKA Robotic Café

**Workspace:** `/home/mullai/fika`  
**Team Members:** Mullainathan V H, David, Safwan, Maritza Elizabeth, Malcom  
**Evidence Date:** December 6, 2026

---

## A. Individual Contribution Matrix

| Engineering task | My contribution | Other members' contribution | Technical significance | Evidence source | Ownership confirmed? |
|---|---|---|---|---|---|
| CAD assembly & URDF/Xacro workcell model | Developed original CAD assembly and `workcell_urdf` URDF/Xacro/SRDF model; audited SRDF for zero inter-robot ACM exemptions | Safwan (WP4 physical mechanical setup & fixtures) | Establishes unified dual-robot coordinate frames and collision geometry | `fika_ws/src/workcell_urdf/urdf/workcell_urdf.urdf.xacro`, `workcell_urdf.srdf` | Yes |
| Supervisory controller & autonomous architecture (WP3) | Designed and implemented `FikaHmiSupervisor`, lifecycle state machine, single-order session sync | Safwan (WP3 support per Project Plan) | Centralizes dual-arm orchestration and drives all HMIs from one source of truth | `Collaborative-robotic-coffee-serving-system/` (`fe2f340`), `fika_autonomous_core/rviz_hmi_server.py` | Yes |
| Physical waypoint teaching & PolyScope/RTDE routines (WP1) | Integrated taught waypoints into autonomous planner and added `controller_lock.py` + `backup_hmi_server.py` | **David & Safwan** physically taught all 30 waypoints and developed PolyScope programs + initial RTDE mapping (`REG_*=42`) | Provides physical reference targets and standalone zero-ROS2 backup execution | `fika_recorded_waypoints.json`, `polyscope_backup_bridge/polyscope_rtde_runner.py` | Yes |
| PyBullet digital workcell & collision-aware planning | Built `UnifiedPlanningScene`, `KinematicsEngine`, `HybridMotionPlanner` (`>= 20 mm` clearance) | — | Eliminates early development collisions through strict dual-arm and attached-object checking | `fika_autonomous_core/scene.py`, `kinematics.py`, `planner.py` | Yes |
| Closed-loop execution & grasp verification | Implemented `ExecutionVerifier`, `GripperVerifier`, `SimulatedRobotiqGripper`, `wait_for_fault_recovery` | — | Prevents premature motion transitions, empty-air grasps, and unsafe new orders during faults | `fika_autonomous_core/execution_verifier.py`, `simulated_devices.py`, `rviz_hmi_server.py` | Yes |
| Trajectory optimization & dual-arm coordination | Implemented `optimizer.py`, `optimize_trajectories.py`, `execute_dual_trajectory_smooth` | David & Safwan (30 baseline waypoints) | Cuts simulated cycle time by 22.6% (`balanced`) to 36.8% (`coordinated`) while preserving 13 fixed targets | `fika_autonomous_core/optimizer.py`, `fika_optimized_trajectories.json` | Yes |
| Kettle pouring dataset & Spout-Tip TCP algorithm | Implemented `PouringEngine` (`Kettle_Tip_TCP` `-Y` pivot), `37.6 mm` TCP fix, and fill-level anchors | **Maritza** collected the original 36-point kettle pouring calibration dataset | Keeps spout stationary above cup rim and adapts tilt angle to remaining coffee mass | `fika_autonomous_core/pouring.py`, `config.py`, `UR10e_Coffee_Pot_Measurements.pdf` | Yes |
| Vision system & ESP32 scale firmware/integration | Integrated `StationVisionBridge`, MJPEG streaming (`:8766`), `ScaleDriver`, and pre/post verification gates | **Maritza** (WP2 C922 + YOLO Pose `best.pt`); **Malcom** developed & calibrated ESP32 scale firmware (`Scale_FikaRobot/`) | Gates robot motion on verified object presence/orientation and live coffee mass | `fika_autonomous_core/vision_bridge.py`, `scale_driver.py`, `fika_ws/src/vision_model/`, `Scale_FikaRobot/` | Yes |
| Nuxt HMI, Admin, Digital Twin & iPad sync | Wired live WS/telemetry, `/dev` admin controls, `/twin` 2D SVG+MJPEG, iPad PWA, global session sync | **Malcom** (`Malkithefreshdon`) developed the initial Nuxt 4 HMI scaffold (`hmi-reference`) | Transforms initial UI scaffold into multi-device synchronized kiosk, admin console, and live twin | `hmi-reference/`, `fika-robot-hmi-main/`, `rviz_hmi_server.py`, `nuxt.config.ts` | Yes |
| Automated offline verification & launchers | Authored 34 offline `pytest` tests (`ROS_DOMAIN_ID=99`) and unified launchers (`launch_fika_*.sh`) | — | Verifies collision clearance, simulation parity, profile feasibility, and multi-client WS sync | `tests/test_*.py`, `polyscope_backup_bridge/test_backup_bridge.py`, `launch_fika_*.sh` | Yes |

---

## B. System Implementation Status

| Subsystem | Functionality | Implementation status | Simulation validation | Physical validation | Remaining limitations |
|---|---|---|---|---|---|
| Dual-arm manipulation | UR10e kettle + UR10 cup sequence (`cup_1`) | Implemented and physically tested | `balanced`, `fastest`, `coordinated` pass | `fastest` & `coordinated` completed end-to-end | Multi-cup (`cup_2`, `cup_3`) not physically validated |
| Collision checking | PyBullet `>= 20 mm` separation + zero SRDF ACM exemptions | Implemented and physically tested | `>= 23.8 mm` across all profiles | Zero physical collisions in `fastest` & `coordinated` after early SRDF/ACM fixes | Relies on static station & attached-object approximations |
| Precision pouring | `Kettle_Tip_TCP` pivot + fill-level angle table (`90 ml`, `120 ml`) | Implemented and physically tested | Spout TCP invariance test passed | Earlier `88.8 g` (`90 ml`), `117.3 g` (`120 ml`) gross; 2026-12-03 recalibrated for high fill | Post-recalibration repeatability & `180 ml` physical runs pending confirmation |
| Vision verification | YOLO Pose + homography on C922 (`/dev/video0`) | Implemented and physically tested | `test_vision_bridge_gating` passed | Verified kettle orient, cup presence, cup return after `P8` retreat | Sensitive to ambient glare unless exposure locked |
| ESP32 weighing scale | USB serial gross/net mass & pour angle calculation | Implemented and physically tested | Progressive pour curve tested | Live readings (`1583.6 g` -> `1524 g` gross) verified | Serial port `/dev/ttyACM*` requires single-process ownership |
| Customer HMI & iPad sync | Nuxt 4 kiosk (`/`), PWA, global `state_version` sync | Implemented and simulation tested | 3-client WS race, late-joiner, 5 s reset tested | Physical iPad Pro field testing pending confirmation | HTTP LAN omits Service Worker offline caching |
| Admin & Digital Twin | `/dev` controls, `/twin` live 2D SVG + MJPEG + telemetry | Implemented and physically tested | Verified via `npm run build` & `pytest` | Live telemetry, vision error, and fault recovery used in runs | `0.0 J` on real hardware reflects unavailable torque feedback, not zero energy |
| PolyScope RTDE backup | Zero-ROS2 `local_scale_hmi_rtde.py` + `backup_hmi_server.py` | Implemented and physically tested | `BackupSessionManager` & bridge tests passed | Poured `125.0 g` gross (`120 ml`, `-1.8°`) & `80.8 g` gross (`90 ml`, high fill) | `wait_for_status(2)` `1->0->1` fix pending physical re-test |
| Milk pouring & conveyor | `R9` (milk), `R10` (conveyor) | Proposed or planned | Removed/hidden from customer UI | Not tested | Out of scope for black-coffee baseline |

---

## C. Quantitative Results

- **Simulated Trajectory Benchmarks (`fika_optimized_trajectories.json`, 2026-12-02):** `baseline` (`87.581 s`), `conservative` (`78.528 s`, `-10.3%`), `balanced` (`67.788 s`, `-22.6%`), `fastest` (`58.366 s`, `-33.4%`), `coordinated` (`55.375 s`, `-36.8%`). *(Earlier report `fika_trajectory_optimization_report.md` recorded `84.07 s` / `64.27 s` / `57.93 s` prior to the final `P10a_ur10e_home` / `P10b_ur10_home` split.)*
- **Physically Measured Cycle Times:** `126.81 s` (`120 ml`, `coordinated`, `50%` speed, `2026-12-03` telemetry); `105.2 s` (`90 ml`, `coordinated`, faulted at `verify_cup_returned` before `P8` reorder); `261.36 s` (`90 ml`, `coordinated`, included manual vision pause).
- **Automated Test Count Verification:** Current suite totals **34 tests** (`test_offline_system_audit.py`: 7, `test_simulation_parity.py`: 7, `test_trajectory_optimization.py`: 13, `test_hmi_and_launchers.py`: 6, `test_backup_bridge.py`: 1). The earlier `32/32` run predated the 2 multi-client synchronization tests added to `test_hmi_and_launchers.py`.

---

## D. Engineering Decision Log

| Engineering problem | Alternatives | Selected approach | Justification | Outcome | Remaining limitation |
|---|---|---|---|---|---|
| Primary control architecture | PolyScope + Digital I/O only vs. ROS 2 + MoveIt + PyBullet | ROS 2 + MoveIt primary; PolyScope RTDE backup | Dynamic collision checking, closed-loop verification, and trajectory optimization require joint-level planning | Both stacks operational with `controller_lock.py` mutual exclusion | Higher software complexity than pure PolyScope |
| SRDF collision matrix | Auto-generated MoveIt ACM vs. zero inter-robot exemptions | Zero inter-robot ACM exemptions + `>= 20 mm` margin | Eliminates blind spots that caused early development collisions | Zero collisions in subsequent sim and physical trials | Conservative margin limits tighter overlap |
| Pouring kinematics | `tool0` rotation vs. `Kettle_Tip_TCP` pivot | `Kettle_Tip_TCP` (`-Y` axis pivot) + fill lookup table | Keeps spout stationary above cup rim across tilt angles | Clean spout alignment verified physically | High-fill (`>900 ml`) sensitivity (`~45 g/deg`) |
| Multi-device HMI sync | Client-side local state vs. server-authoritative WS state | Single `state_version` session in `rviz_hmi_server.py` | Prevents double orders and keeps iPad/laptop/phone in sync | 3-client race & late-joiner tests passed | Single active order only (no queue) |
| Post-serve cup check | Check immediately on release vs. check after `P8` retreat | Check after `P8_ur10_retreat_safe` | Eliminates UR10 gripper occlusion of Cup 1 in C922 view | `test_full_autonomous_order_cycle` passed | Adds ~2 s before `ready` stage |

---

## E. Requirements Traceability (from `Project Plan – Design & Development Project II.pdf`)

| Original requirement | Implemented solution | Validation method | Result | Achievement status |
|---|---|---|---|---|
| `R1` Both robots complete coffee sequence | `FikaHmiSupervisor` + ROS 2 controllers | Sim & physical runs | `fastest` & `coordinated` completed end-to-end | Achieved (`cup_1`) |
| `R2` HMI accepts order & displays status | Nuxt 4 HMI (Malcom scaffold + Mullainathan sync/admin) | `test_hmi_and_launchers.py` + live runs | Multi-device sync & status verified | Achieved |
| `R3` Detect & pick predefined cup (`>=18/20`) | Maritza's YOLO + `StationVisionBridge` + `GripperVerifier` | Sim parity + physical runs | Verified per cycle; formal 20-trial repeatability pending | Partially verified |
| `R4` Vision verifies cup, objects & pour area (`>=90%`) | Maritza's YOLO Pose + homography + pre/post gates | `test_vision_bridge_gating` + physical | Functional; formal 20-trial % pending | Partially verified |
| `R5` Safe coordination (`20` dry cycles collision-free) | PyBullet `>=20 mm` + zero ACM exemptions | `test_offline_system_audit.py` + `pytest` | Zero collisions after early fixes; 20 consecutive dry count pending | Substantially achieved |
| `R6` Deliver black coffee (`>=18/20`) | `PouringEngine` + Malcom's ESP32 scale + `P7` serve | Physical weighing (gross & net) | Earlier `88.8 g`/`117.3 g` gross; high-fill recalibrated 2026-12-03 | Pending post-recalibration trials |
| `R7` Supervisor manages commands, timeouts, faults | `FikaHmiSupervisor` + `wait_for_fault_recovery` | `test_simulation_parity.py` + `pytest` | Fault injection, mid-cycle pause/resume verified | Achieved |
| `R8` Native robot safety functions active | Native UR limits + non-safety web HMI | Architecture & safety review | No bypass of UR safety-rated stops | Achieved |
| `R9` Milk pouring & mug handling (Could) | Deferred | — | `milk` & `stylish` removed from customer UI | Deferred |
| `R10` Conveyor feasibility (Could) | Deferred | — | Fixed cup dispenser used | Deferred |
