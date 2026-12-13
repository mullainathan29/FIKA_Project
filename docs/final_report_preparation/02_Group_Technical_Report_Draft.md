# Group Technical Report Draft — Collaborative Robotic Coffee Serving System (FIKA Robotic Café)

**Course:** Design and Development Project II (VP774A) — University of Skövde  
**Team Members:** Mullainathan V H, David, Safwan, Maritza Elizabeth, Malcom  
**Target Length:** ~1,900–2,300 words (preliminary technical draft for collaborative integration)

---

## 1. Introduction and Project Objectives

Automated beverage serving in shared human-robot spaces requires coordinating multiple manipulators, perception, fluid dispensing, and customer interfaces reliably. The **FIKA Robotic Café** project addresses this engineering challenge by designing and integrating a dual-robot black-coffee serving prototype using one **UR10** and one **UR10e** collaborative robot.

Per the Project Plan (`Project Plan – Design & Development Project II.pdf`), the primary goal was to develop and evaluate a functional robotic system that receives a customer order via a web HMI, verifies workspace objects using vision, coordinates two robots without collision, pours coffee into a cup, and delivers it to a serving position. Core requirements (`R1–R8`, Must) specified dual-robot sequence completion, HMI order/status handling, `>= 18/20` cup pickup and coffee delivery success, `>= 90%` vision verification accuracy, `20` collision-free dry cycles, fault/timeout supervision, and preservation of native UR safety functions. Optional extensions (`R9–R10`, Could) covered milk pouring, mug handling, and conveyor feasibility.

The implemented system is an **engineering prototype** operating with predefined stations, calibrated disposable cups, and a single-kettle black-coffee workflow. Potential future commercial barista features (milk steaming, multi-beverage menus, payment processing, or food-service certification) remain out of scope.

---

## 2. Technical Approach and Solution

The final architecture comprises **two mutually exclusive execution systems** sharing physical hardware via a controller ownership lock (`fika_autonomous_core/controller_lock.py`, `/tmp/fika_controller_ownership.lock`):

1. **System A — Main Autonomous System (ROS 2 Jazzy + MoveIt + Python Supervisor):**
   - **Workcell & Mechanical Setup:** Mullainathan developed the original CAD assembly and `workcell_urdf` URDF/Xacro/SRDF model (`fika_ws/src/workcell_urdf/`), while Safwan led physical mechanical setup, cup dispenser fixtures, and hardware adaptations.
   - **Robots & Grippers:** UR10e (`192.168.50.101`) handles kettle pickup, weighing, and pouring; UR10 (`192.168.50.102`) handles cup pickup, pour-station alignment, and serving, both equipped with Robotiq 2F-85 grippers (`ros2_robotiq_gripper`, `Universal_Robots_ROS2_Driver`). David and Safwan physically taught the 30 canonical waypoints (`fika_recorded_waypoints.json`).
   - **Perception & Weighing:** Maritza led camera configuration (Logitech C922, `/dev/video0`), YOLO Pose model training (`best.pt`), and homography calibration (`vision_model/`). Malcom developed and calibrated the ESP32 load-cell weighing-scale firmware (`Scale_FikaRobot/`). Mullainathan integrated both into `StationVisionBridge` (`vision_bridge.py`) and `ScaleDriver` (`scale_driver.py`).
   - **Motion Planning, Verification & Pouring:** Mullainathan implemented PyBullet `UnifiedPlanningScene` (`scene.py`, `>= 20.0 mm` separation, zero SRDF inter-robot ACM exemptions), `HybridMotionPlanner` (`planner.py`), `ExecutionVerifier`/`GripperVerifier` (`execution_verifier.py`), `optimizer.py`, and `PouringEngine` (`pouring.py`) using Maritza's 36-point pouring dataset (`UR10e_Coffee_Pot_Measurements.pdf`) and `Kettle_Tip_TCP` kinematics.
   - **HMI, Digital Twin & Synchronization:** Malcom developed the initial Nuxt 4 HMI (`hmi-reference` / `Malkithefreshdon`). Mullainathan implemented `FikaHmiSupervisor` (`rviz_hmi_server.py`), wired all live WebSocket (`:8765`) and MJPEG/telemetry (`:8766`) endpoints, built the `/twin` 16:9 digital twin, and added multi-device global session synchronization (`state_version`, atomic single-order lock, iPad Pro PWA).

2. **System B — Standalone PolyScope Backup (`polyscope_backup_bridge/`):**
   - David and Safwan developed the PolyScope robot programs and initial RTDE register mapping (`REG_START=42`, `REG_ANGLE=42`, `REG_STATUS=42`). Mullainathan integrated `ScaleDriver`, `controller_lock.py`, and the synchronized zero-ROS2 customer HMI (`backup_hmi_server.py` on `:8090`).

**Key Deviations from Original Plan:** The original plan proposed PolyScope-only routines with digital I/O (`ROS 2` listed out of scope). During integration, fixed PolyScope routines proved inflexible for dynamic tilt compensation, multi-arm collision verification, and closed-loop fault recovery. The team therefore adopted ROS 2 + MoveIt + PyBullet as the primary autonomous architecture while retaining PolyScope + RTDE as an independent backup. Milk pouring (`R9`) and conveyor integration (`R10`) were deferred to prioritize black-coffee reliability.

---

## 3. Implementation and Development

Development progressed across ten engineering stages:
1. **Workcell Design & CAD/URDF Modelling:** Defined dual-robot task allocation, network topology (`.101`/`.102`), CAD/URDF geometry, and subsystem contracts (`Integration Concept 22.11.2026.pdf`).
2. **Manual Programming & Waypoint Acquisition:** David and Safwan taught PolyScope routines and recorded 30 dual-arm waypoints (`fika_recorded_waypoints.json`).
3. **Digital Workcell & Collision Modelling:** Audited `workcell_urdf.srdf` (zero inter-robot ACM exemptions) and built the PyBullet collision environment with attached kettle/cup geometry.
4. **Autonomous Motion Planning:** Implemented `HybridMotionPlanner` and minimum-jerk `TrajectoryGenerator` with five selectable profiles.
5. **Physical Execution & Verification:** Added `ExecutionVerifier` and `GripperVerifier` to eliminate premature transitions and empty-air grasps.
6. **Collision Troubleshooting:** Early development collisions were resolved by removing permissive SRDF exemptions, enforcing `>= 20 mm` PyBullet clearance, and setting kettle approach/release gripper opening to `0.3890 rad`.
7. **Precision Pouring Calibration:** Maritza collected the 36-point kettle dataset; Mullainathan implemented `Kettle_Tip_TCP` pivot pouring (`37.6 mm` tool0 offset correction) and calibrated fill-level anchors for `90 ml` and `120 ml`.
8. **Sensor & HMI Integration:** Integrated Maritza's YOLO vision gates, Malcom's ESP32 scale firmware, Malcom's Nuxt HMI scaffold, `/dev` admin controls, `/twin` digital twin, and iPad Pro multi-client session synchronization.
9. **Trajectory Optimization:** Simplified redundant waypoints, raised safe speed scaling (`0.65`), and added four staggered dual-arm overlap windows (`coordinated` profile).
10. **Demonstration Preparation:** Created unified launchers (`launch_fika_main.sh`, `launch_fika_backup.sh`) with LAN IP discovery, QR codes, and cross-system locking.

---

## 4. Testing and Evaluation

Evaluation combined automated offline simulation (`pytest` under `ROS_DOMAIN_ID=99`) and physical commissioning runs.

| Profile (Simulated) | Cycle Time | vs. Baseline | UR10 / UR10e Cart | Total Joint | Full Stops | Min Clearance |
|---|---:|---:|---:|---:|---:|---:|
| `baseline` | 87.581 s | — | 4.998 / 4.202 m | 26.933 rad | 25 | 23.8 mm |
| `conservative` | 78.528 s | -10.3% | 4.585 / 3.864 m | 24.462 rad | 19 | 23.8 mm |
| `balanced` (Default) | 67.788 s | -22.6% | 4.417 / 3.751 m | 23.631 rad | 19 | 23.9 mm |
| `fastest` | 58.366 s | -33.4% | 4.417 / 3.751 m | 23.631 rad | 19 | 23.9 mm |
| `coordinated` | 55.375 s | -36.8% | 4.417 / 3.751 m | 23.631 rad | 19 | 23.9 mm |

*Note: Table values are simulated (`fika_optimized_trajectories.json`); physically measured cycle times are longer due to controller settling, scale/vision checks, and customer pickup dwell (e.g., `126.81 s` measured for `120 ml` `coordinated` at `50%` speed).*

**Automated Offline Suite (`pytest`):** Across all 5 test files, the repository now contains **34 tests** (`test_offline_system_audit.py`: 7, `test_simulation_parity.py`: 7, `test_trajectory_optimization.py`: 13, `test_hmi_and_launchers.py`: 6, `test_backup_bridge.py`: 1). An earlier 32-test full run passed `32/32` prior to adding 2 multi-client synchronization tests; subsequent targeted runs after the final `pouring.py` edit passed `7/7` (`test_offline_system_audit.py`), and `6/6` (`test_hmi_and_launchers.py`).

**Physical Observations:** Following early collision fixes, both `fastest` and `coordinated` completed end-to-end physical coffee-serving cycles with zero collisions. Earlier physical pouring calibration achieved `88.8 g` (`90 ml`) and `117.3 g` (`120 ml`) gross cup weight. On 2026-12-03, physical PolyScope backup tests achieved `125.0 g` gross (`120 ml`, `-1.8°` offset) and `80.8 g` gross (`90 ml`, `955.6 g` net), while physical ROS 2 high-fill runs (`~963.6 g` net) showed steep sensitivity (`0.0 g` net dispensed at `52.16°`, `60.0 g` net dispensed / `67.0 g` gross at `56.0°`, `196.3 g` gross at `58.84°`), leading to recalibrated `high_fill_backoff` anchors (`55.77°` for `90 ml`, `57.25°` for `120 ml`). Post-recalibration physical repeatability (`R3`, `R5`, `R6` `>= 18/20`) and physical iPad Pro field testing remain pending confirmation.

---

## 5. Discussion and Critical Reflection

The prototype satisfies its core architectural objective: collision-checked dual-robot coffee serving with live vision verification, scale-driven pouring, and synchronized multi-device HMI control. Migrating primary control to ROS 2 + PyBullet enabled `-33.4%` to `-36.8%` simulated cycle-time reduction while preserving native UR safety limits.

Key **simulation-to-reality gaps** included UR10 gripper occlusion during post-serve camera checks (resolved by checking after `P8_ur10_retreat_safe`), high-fill liquid sensitivity (`~45 g/deg` near `960 ml`), and physical controller settling overhead. **Limitations:** Physical validation is limited to single-cup (`cup_1`) operation, `180 ml` remains disabled by default pending physical calibration, physical energy consumption is unmeasured (`0.0 J` in physical logs reflects unavailable joint-torque telemetry rather than zero energy use), and the web HMI provides operational control rather than safety-rated E-Stop functionality.

---

## 6. Future Work and Project Handover

- **Implemented & Physically Tested:** Single-cup (`cup_1`) serving (`90 ml` / `120 ml`), `balanced`/`fastest`/`coordinated` execution, `Kettle_Tip_TCP` pouring, Malcom's ESP32 scale driver, Maritza's YOLO vision gates, Nuxt HMI/Admin/Twin, David & Safwan's PolyScope RTDE backup, unified launchers.
- **Partially Tested / Pending Confirmation:** Post-recalibration high-fill `90 ml`/`120 ml` pours, `180 ml` calibration, formal 20-trial repeatability runs (`R3`/`R5`/`R6`), physical iPad Pro demonstration testing, multi-cup (`cup_2`, `cup_3`) physical validation.
- **Priority Tasks for Next Group:**
  1. Complete 20-cycle physical reliability & net-mass pouring-accuracy trials (`pre_pour - post_pour`).
  2. Lock C922 camera exposure/focus at startup (`v4l2-ctl`) to stabilize metallic kettle detection under ambient light.
  3. Validate `cup_2`/`cup_3` trajectories and `180 ml` pouring curve, then re-evaluate `R9` (milk) and `R10` (conveyor).
- **Startup & Testing:** See [DEMONSTRATION_AND_COMMISSIONING_GUIDE.md](file:///home/mullai/fika/DEMONSTRATION_AND_COMMISSIONING_GUIDE.md) for `./launch_fika_main.sh`, `./launch_fika_backup.sh`, and `ROS_DOMAIN_ID=99 pytest` commands.
