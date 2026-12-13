# Evidence Index & Figure Catalogue (`05_evidence_index.md`)

---

## 1. Claim-to-Source Index

| Claim | Exact Source (Relative Path, Symbol / Lines / Commit / Date) |
|---|---|
| `Collaborative-robotic-coffee-serving-system/` initial commits by Mullainathan | Git `main`: `a8b9019`, `fe2f340` (author `Mullainathan Venkatachalapathy Hemamalini`) |
| `hmi-reference/` original Nuxt 4 HMI by Malcolm | Git `main` (`f28af3a`), `origin/test` (`d434fb2`), 5 commits by `Malkithefreshdon` |
| 18 inter-robot SRDF ACM exemptions removed | `fika_ws/src/workcell_urdf/config/workcell_urdf.srdf`; audited in `tests/test_offline_system_audit.py` L54–84 |
| `tool0` → Gripper TCP `145 mm` +Z offset | `fika_autonomous_core/config.py` L76 (`TOOL0_TO_GRIPPER_TCP`); `tests/test_offline_system_audit.py` L90–95 |
| `37.6 mm` kettle spout TCP shift (CAD vs UR10e pendant) | `docs/POURING_SEQUENCE_IMPLEMENTATION.md` L41 (`[-161.04, +70.44, +190.18]` mm) vs `fika_autonomous_core/config.py` L92–93 (`[-0.17675, 0.04026, 0.17411]` m) |
| Stationary spout-tip pivot IK (`< 1 mm` drift offline) | `fika_autonomous_core/pouring.py` L245–330 (`plan_spout_tcp_pour`); `tests/test_offline_system_audit.py` (`test_spout_tip_tcp_invariance_during_pouring`) |
| 36-point coffee pot table & PCHIP interpolator | `fika_autonomous_core/pot_calibration.py` L19–99 (`COFFEE_POT_CALIBRATION_TABLE`, `UR10e_Coffee_Pot_Measurements.pdf`) |
| Active pouring lookup (`LOOKUP_TABLE_V2`) + hold-time scaling | `fika_autonomous_core/pouring.py` L35–228 (`compute_pouring_angle_from_weight`, `compute_pour_hold_time_s`, `compute_90ml_pour_params`, `compute_120ml_pour_params`) |
| Closed-loop convergence, settling & empty-air grasp rejection | `fika_autonomous_core/execution_verifier.py` L47–120 (`ExecutionVerifier`, `GripperVerifier`) |
| `>= 20 mm` PyBullet clearance & 5-profile optimization (`87.58 s` → `55.38 s`) | `fika_autonomous_core/scene.py`, `optimizer.py`, `fika_optimized_trajectories.json`, `optimization_results/waypoint_analysis.json` (Dec 2, 2026) |
| Multi-client global session, `180 ml` rejection, fault recovery | `fika_autonomous_core/rviz_hmi_server.py` L1296–1336, L1854–2475, L2840–2980; `tests/test_hmi_and_launchers.py` |
| System A vs System B exclusive controller lock | `fika_autonomous_core/controller_lock.py`, `launch_fika_main.sh`, `launch_fika_backup.sh` |
| ESP32-C6 + HX711 scale firmware & serial driver | `fika_ws/src/Scale_FikaRobot/Scale_FikaRobot/README.md`, `fika_autonomous_core/scale_driver.py` L1–40 |
| YOLO Pose + homography vision & Mode A/B/C bridge | `fika_ws/src/vision_model/main_vision_test.py`, `fika_autonomous_core/vision_bridge.py` L1–100 |
| 34 physical Dec 11 `coordinated` trials & cup raw weights | `autonomous_evaluation_log.csv`, `docs/final_report_preparation/Dec11_Autonomous_Physical_Evaluation.csv` |

---

## 2. Copied Figures (`report_evidence/figures/`)

| Figure File | Original Path & Date | Caption & What It Proves | Limitations |
|---|---|---|---|
| `figures/cycle_time_and_iterations.png` | `optimization_results/cycle_time_and_iterations.png` (Dec 2, 2026) | Simulated cycle-time breakdown and optimization iterations across `baseline` (`87.58 s`) through `coordinated` (`55.38 s`). | Simulation-only timing (100% speed, no sensor/dwell delays). |
| `figures/cartesian_paths_3d.png` | `optimization_results/cartesian_paths_3d.png` (Dec 2, 2026) | 3D Cartesian Tool0 paths of UR10 and UR10e showing preserved 13 fixed targets and simplified transit approaches. | Simulated trajectories; does not show physical camera/cell. |
| `figures/joint_kinematics_and_pouring.png` | `optimization_results/joint_kinematics_and_pouring.png` (Dec 2, 2026) | Joint velocity/acceleration profiles and kettle pouring kinematics across profiles. | Simulated kinematics; pre-Dec 11 hold-time scaling. |
| `figures/vision_coordinate_verification.png` | `fika_ws/src/vision_model/vision_models/calibration_new_board/coordinate_verification.png` (Nov 30, 2026) | Maritza's checkerboard/homography coordinate verification image used by Mode B recorded vision inference. | Calibration frame only; not live pouring detection. |
| `figures/hmi_default_ready.png` | `Collaborative-robotic-coffee-serving-system/runtime/hmi-validation/default-ready.png` (Oct 12, 2026) | Early Nuxt HMI ready state from Malcolm's `hmi-reference/` validation. | Predates Dec 3 `fika-robot-hmi-main/` kiosk, `/twin`, and 180 ml removal. |
| `figures/hmi_stylish_ready.png` | `Collaborative-robotic-coffee-serving-system/runtime/hmi-validation/stylish-ready.png` (Oct 12, 2026) | Early Nuxt HMI "Stylish Pour" scenario ready screen. | Legacy scenario later simplified out of `fika-robot-hmi-main/`. |
| `figures/ursim_hmi_ready.png` | `Collaborative-robotic-coffee-serving-system/runtime/ursim-demo/validation/hmi-ready.png` (Oct 19, 2026) | URSim validation HMI ready screen connected to prototype Python supervisor. | Early URSim prototype, not ROS 2 `rviz_hmi_server.py`. |
| `figures/ursim_robotA_moving.png` | `Collaborative-robotic-coffee-serving-system/runtime/ursim-demo/validation/robotA-moving.png` (Oct 19, 2026) | URSim polyscope view of UR10e (Robot A) executing test motion. | URSim virtual pendant from Oct 19 stage. |
| `figures/ursim_robotB_moving.png` | `Collaborative-robotic-coffee-serving-system/runtime/ursim-demo/validation/robotB-moving.png` (Oct 19, 2026) | URSim polyscope view of UR10 (Robot B) executing test motion. | URSim virtual pendant from Oct 19 stage. |
| `figures/ursim_pendant.png` | `Collaborative-robotic-coffee-serving-system/runtime/ursim-pendant.png` (Oct 12, 2026) | Early URSim teach-pendant connection snapshot. | Oct 12 initial URSim setup only. |

---

## 3. Capture List for Missing Figures (Recommended for Report)
1. **Physical ASSAR Dual-Robot Cell Photo:** Wide shot showing UR10e + kettle on ESP32 scale, UR10 + cup dispenser slots 1–3, overhead C922 camera, and serving hatch (no photo exists in `/home/mullai/fika`).
2. **RViz2 / Digital Twin Screenshot (`/twin` or `fika_workcell_panel`):** Offline/live screenshot of the dual-arm URDF with planned trajectory markers, YOLO overlay, and telemetry bar (`launch_fika_main.sh --sim --presentation`).
3. **Current Customer HMI & Admin Telemetry Screenshot (`:3000` & `:3000/dev`):** Showing only `90 ml` / `120 ml` enabled and live ESP32 Scale & Pouring Telemetry.
4. **Before/After Kettle Pivot Illustration:** Side-by-side diagram contrasting `tool0` / CAD `[-161.04, +70.44, +190.18]` mm vs `Kettle_Tip_TCP` `[-176.75, +40.26, +174.11]` mm (`37.6 mm` shift) — label clearly as an *illustration*.
