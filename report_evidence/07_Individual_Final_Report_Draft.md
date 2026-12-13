# Individual Final Report — Design and Development Project II (VP774A)

**Project:** Collaborative Coffee Robots (FIKA) at ASSAR  
**Student:** Mullainathan Venkatachalapathy Hemamalini  
**Target Length:** ~4–6 pages (excluding appendices)  
**Note on Placeholders:** Brackets marked `[PERSONAL REFLECTION — WRITE IN YOUR OWN WORDS]` indicate sections where you should add your own personal judgement and reflections before submission.

---

## 1. Your Role and Responsibilities

My primary role in the FIKA project was **system integration lead and autonomous control software architect** for the dual-robot coffee-serving workcell at ASSAR. Specifically, I took personal responsibility for:

1. **Digital Workcell Modelling & Safety Architecture (`fika_ws/src/workcell_urdf/`, `fika_autonomous_core/scene.py`):** Building the unified URDF/Xacro/SRDF description of the UR10e (kettle arm), UR10 (cup arm), Robotiq 2F-85 grippers, table, scale, and cup dispenser, and enforcing collision-free dual-arm planning in PyBullet.
2. **Supervisory Control & Verification (`fika_autonomous_core/rviz_hmi_server.py`, `execution_verifier.py`):** Designing the WebSocket supervisory backend (`:8765`), closed-loop trajectory and gripper verification gates, multi-client session synchronization, and mutual-exclusion locking (`controller_lock.py`).
3. **Spout-Centered Pouring & Calibration Software (`fika_autonomous_core/pouring.py`, `config.py`):** Implementing `Kettle_Tip_TCP` inverse kinematics (`plan_spout_tcp_pour`) and weight-based pouring angle and hold-time compensation.
4. **Trajectory Optimization & Hardware Integration (`optimizer.py`, `scale_driver.py`, `vision_bridge.py`, `fika-robot-hmi-main/`):** Integrating teammates' subsystems into a single launchable stack (`launch_fika_main.sh`) and building the zero-ROS2 backup bridge (`polyscope_backup_bridge/`, `launch_fika_backup.sh`).

My responsibilities evolved significantly over the semester. Early in the project (Sep–Oct 2026), I focused on CAD/URDF modelling and a standalone Python/URSim prototype (`Collaborative-robotic-coffee-serving-system/`). When we transitioned to the physical ASSAR dual-arm cell in November, it became clear that open-loop scripts could not safely coordinate two arms sharing workspace or compensate for kettle geometry and sensor delays. I therefore took ownership of the ROS 2 + PyBullet autonomous core (`fika_autonomous_core/`), closed-loop execution verification, and physical commissioning.

To maintain clear boundaries with my teammates: **Malcolm** developed the initial Nuxt 4 HMI (`hmi-reference/`) and the ESP32-C6 + HX711 weighing scale firmware (`Scale_FikaRobot/`); **Maritza** developed the YOLO Pose + homography vision model (`vision_model/`); and **David and Safwan** physically taught the 30 robot waypoints (`fika_recorded_waypoints.json`), developed the PolyScope programs and initial RTDE register mapping, and contributed to the empirical pot measurement dataset (`UR10e_Coffee_Pot_Measurements.pdf`). My work integrated these subsystems into a verified autonomous workflow.

---

## 2. Your Technical Contributions

### 2.1 Dual-Robot Architecture, ACM Safety Audit & Closed-Loop Verification
* **Problem & Approach:** Early SRDF configuration files contained **18 inter-robot Allowed Collision Matrix (ACM) exemptions** between `ur10_*` and `ur10e_*` links, meaning a planner could ignore real physical proximity between the two arms. Furthermore, early open-loop execution allowed state transitions to proceed before the robot physically settled or confirmed a grasp.
* **Implementation:** I audited and removed all 18 inter-robot exemptions in `fika_ws/src/workcell_urdf/config/workcell_urdf.srdf` and enforced a strict `>= 20.0 mm` separation check in `UnifiedPlanningScene` (`scene.py`) before every motion. I implemented `ExecutionVerifier` and `GripperVerifier` (`execution_verifier.py`) to gate every step on feedback freshness (`<= 0.25 s`), joint error (`<= 0.015 rad`), Cartesian error (`<= 0.008 m`), orientation error (`<= 0.030 rad`), velocity settling (`<= 0.005 rad/s` for `0.40 s`), and Robotiq finger contact (`< 0.75 rad`, rejecting empty-air grasps). I also implemented `ControllerOwnershipLock` (`/tmp/fika_controller_ownership.lock`) so the main ROS 2 system (System A) and standalone PolyScope RTDE backup (System B) can never command the physical robots simultaneously.
* **Result:** Verified zero inter-robot ACM exemptions in automated tests (`test_offline_system_audit.py`) and zero collisions across 32 completed physical `coordinated` runs on Dec 11 (`25.7 mm` minimum simulated separation).

![System Architecture](diagrams/01_system_architecture.png)
*Figure 1: System A (Main Autonomous ROS 2 + PyBullet) and System B (Zero-ROS2 PolyScope Backup) architecture with exclusive controller lock.*

![Implemented State Machine and Fault Recovery](diagrams/03_state_machine_and_faults.png)
*Figure 2: Deterministic supervisory state machine (`rviz_hmi_server.py`) showing pre-motion checks, closed-loop verification states, and `TASK_FAILED` recovery.*

### 2.2 Spout-Tip TCP Pouring Kinematics & Weight-Based Calibration
* **Problem & Approach:** Earlier documentation (`docs/POURING_SEQUENCE_IMPLEMENTATION.md`) used a CAD-estimated spout TCP `[-161.04, +70.44, +190.18]` mm, which caused the kettle beak to drift away from the cup center during tilting. In addition, the conical kettle's flow rate varies nonlinearly with fill level: a fixed `6.0 s` hold time caused severe over-pouring when full (`162.9–196.3 g` at `~964–1024 g` net) and sensitivity around the spout-lip onset knee (`~876 g`).
* **Implementation:** I replaced the CAD estimate with the physically measured UR10e teach-pendant `Kettle_Tip_TCP` (`[-176.75, +40.26, +174.11]` mm — a `37.6 mm` shift in `config.py`) and implemented `plan_spout_tcp_pour()` (`pouring.py`), which computes an 18-step damped-least-squares IK trajectory rotating purely around the local `-Y` axis of the spout tip so the beak remains stationary above the cup. For dosing, I built `compute_pouring_angle_from_weight()` and `compute_pour_hold_time_s()` (`pouring.py`), combining `LOOKUP_TABLE_V2` (`50–1000 ml -> 104.16–44.68°`) with piecewise fill/dose corrections and dynamic high-fill hold scaling (`1.50–2.83 s` above `900 g` net vs `6.00 s` at mid-fill).
* **Result:** Offline audit confirmed `< 1 mm` spout-tip drift during rotation (`test_spout_tip_tcp_invariance_during_pouring`), and Dec 11 physical trials achieved accurate `90 ml` and `120 ml` pours from `386 g` up to `983 g` net.

![Kettle Pouring Calibration Flow](diagrams/04_kettle_pouring_calibration.png)
*Figure 3: Weight-based pouring angle, hold-time scaling, and `Kettle_Tip_TCP` pivot IK flow.*

### 2.3 Multi-Profile Trajectory Optimization & End-to-End Integration
* **Problem & Approach:** Sequential execution of all 30 taught waypoints took `87.58 s` in baseline simulation. I wanted to reduce cycle time without altering the 13 fixed functional target poses (pickup, pour, serving, home) or violating the `20.0 mm` safety margin.
* **Implementation:** Using `optimizer.py`, I generated 5 collision-checked trajectory profiles (`baseline`, `conservative`, `balanced`, `fastest`, `coordinated`) and implemented `execute_dual_trajectory_smooth()` (`rviz_hmi_server.py`) with 4 staggered dual-arm overlap windows (`P3 || P4`, `rev_path || P7`, `P8 || P9`, `P10a_final || P10b`). I also integrated Malcolm's ESP32-C6 scale (`scale_driver.py`), Maritza's YOLO Pose vision (`vision_bridge.py` Modes A/B/C), and extended the Nuxt 4 HMI (`fika-robot-hmi-main/`) with single-order backend enforcement, `180 ml` admin gating, and multi-client WebSocket synchronization (`:8765`).
* **Result:** Simulated cycle time dropped by `36.8%` (`87.58 s -> 55.38 s` in `coordinated` mode), and physical `coordinated` execution ran safely at `84.80–91.46 s` (`100%` pendant speed).

---

## 3. Testing, Evaluation and Engineering Judgement

I designed and executed tests at three levels:
1. **Offline & Simulation Regression (`tests/`):** 34 automated tests across 5 suites verify SRDF ACM rules, TCP offsets, `ExecutionVerifier`/`GripperVerifier`, `< 1 mm` spout invariance, `>= 20 mm` clearance, multi-client WebSocket sync, `180 ml` rejection, and `ControllerOwnershipLock`. The 13 core audit and HMI/launcher tests (`test_offline_system_audit.py` + `test_hmi_and_launchers.py`) were re-run after the final Dec 11 `pouring.py` edits and passed `13/13` in `3.89 s`; the remaining 21 simulation-parity/optimization/backup tests last passed `32/32` on Dec 2–3.
2. **5-Profile Simulation Benchmark (`fika_optimized_trajectories.json`):** Compared `baseline` (`87.58 s`), `conservative` (`78.53 s`), `balanced` (`67.79 s`), `fastest` (`58.37 s`), and `coordinated` (`55.38 s`), all maintaining `>= 23.8 mm` PyBullet clearance.
3. **Physical Commissioning & Pouring Evaluation (Dec 11, 2026, `Dec11_Autonomous_Physical_Evaluation.csv`):** Logged 34 physical `coordinated` trials (`32` completed, `2` pre-pour vision/cup faults safely halted before motion) with `60%` software speed (`0.65` cap).

| Metric / Trial Band | Setup / Sample Size | Measured Result | Interpretation & Limitations |
|---|---|---|---|
| **Cycle Time (`85%` pendant)** | Physical `coordinated`, `n = 11` | `89.67 – 97.76 s` (mean `95.25 s`) | Safe physical motion; slower than `55.38 s` sim due to `60%` SW cap, settling, vision/scale checks & `5 s` pickup dwell. |
| **Cycle Time (`100%` pendant)** | Physical `coordinated`, `n = 17` | `84.80 – 91.46 s` (mean `87.61 s`) | `100%` pendant saves `~7.6 s` mean cycle time with zero collisions (`25.7 mm` min sim clearance). |
| **High-Fill (`982.8–982.9 g` net)** | Physical, `120 ml` & `90 ml` | `127.2 g` (`120.5 g` cup) / `106.1 g` (`99.5 g` cup) | Dynamic hold scaling (`2.83 s` / `2.12 s`) eliminated earlier `162.9–196.3 g` high-fill surge. |
| **Mid-High (`876.7 g` net)** | Physical, `90 ml` & `120 ml` | `97.6 g` (`90.9 g` cup) / `130.1 g` (`124.0 g` cup) | Pushing `120 ml` past `59.1°` knee to `60.42° / 3.60 s` removed `98.4–153.4 g` spread. |
| **Mid (`746.4–746.9 g` net)** | Physical, `120 ml` (`n = 2`), `90 ml` | `135.6 g` (`129.6 g` cup), `136.3 g` (`130.6 g` cup); `90 ml`: `91.8 g` (`86.6 g` cup) | `120 ml` repeatable within `0.7 g` scale / `1.0 g` cup; `90 ml` cup gross `~80 g` net (`~10 g` shy). |
| **Mid-Low (`386–610 g` net)** | Physical, `610 g`, `511.7 g`, `386.3 g` | `129.2 g` (`120 ml`), `92.8 g` (`90 ml`), `120.0 g` (`120 ml`), `90.9 g` (`90 ml`) | Accurate delivery across mid-low band (note: `cup_raw_weight_g` includes `~6–7 g` untared paper cup). |
| **Low-Fill (`289.4 g`, `170.5 g` net)** | Physical pre-adjustment | `119.2 g` (`113.3 g` cup) / `84.8 g` (`78.7 g` cup) | Slightly under-poured in cup; raised to `101.04°` / `110.39°` in `pouring.py` (pending physical re-test). |

**Safety, Reliability & Sustainability Judgement:** Retaining the physical UR emergency stop as the safety-rated stop, enforcing `>= 20 mm` clearance, keeping `180 ml` disabled until calibrated, and requiring `clear_fault` re-verification before resuming are essential engineering safeguards. Physical electrical energy was not metered (`EnergyEffortMonitor` only estimates torque-velocity work in simulation and logs `0.0 J` on real hardware), so energy claims in this report are restricted to simulation.

![Simulated Cycle Time Comparison](figures/cycle_time_and_iterations.png)
*Figure 4: Simulated cycle-time breakdown and optimization iterations across the 5 trajectory profiles (`optimization_results/cycle_time_and_iterations.png`).*

![3D Cartesian Robot Paths](figures/cartesian_paths_3d.png)
*Figure 5: 3D Cartesian `tool0` paths of UR10 and UR10e showing preserved functional poses (`optimization_results/cartesian_paths_3d.png`).*

![Vision Coordinate Verification](figures/vision_coordinate_verification.png)
*Figure 6: Camera homography verification frame (`fika_ws/src/vision_model/vision_models/calibration_new_board/coordinate_verification.png`) used by `StationVisionBridge` Mode B.*

---

## 4. Challenges, Problem-Solving and Learning

1. **Spout-Tip TCP Mismatch & Flow-Knee Sensitivity:** When physical pours drifted and high-fill pours surged (`162.9–196.3 g`), I traced the discrepancy to the `37.6 mm` difference between the CAD spout estimate and the UR10e pendant `Kettle_Tip_TCP`, combined with a fixed `6.0 s` hold time. Around `876 g` net, six consecutive `120 ml` trials between `58.66°` and `59.17°` produced `98.4–153.4 g` because the angle sat directly on the spout-lip threshold where `±1°` kettle seating variance caused large swings. Pushing `120 ml` past the knee to `60.42°` with a shorter `3.60 s` hold immediately stabilized delivery (`130.1 g` dispensed / `124.0 g` cup).
2. **Vision Occlusion & Fault Recovery Ordering:** Early physical runs failed `verify_cup_returned` (`Cup 1 not detected on table after serving`) even though the cup was placed safely, because the UR10 gripper remained directly over the cup in the C922 camera's view. Reordering `P8` arm retreat *before* `verify_cup_returned` resolved this false fault.
3. **System A / System B Contention:** Running both the ROS 2 supervisor and the standalone PolyScope RTDE backup caused `/dev/ttyACM1` and robot-controller conflicts, which I solved by adding `ControllerOwnershipLock` and `--takeover` in `launch_fika_backup.sh`.

`[PERSONAL REFLECTION — WRITE IN YOUR OWN WORDS: What was the most challenging technical problem for you personally, what new engineering skills did you develop (e.g., closed-loop verification vs open-loop timing, simulation-to-reality gaps), and what would you do differently if you faced a similar problem again?]`

---

## 5. Reflection on Teamwork and Your Own Contribution

I contributed to team planning and integration by defining clear, decoupled interfaces between subsystems: WebSocket JSON (`:8765`) for Malcolm's Nuxt HMI, USB serial (`115200` baud) for his ESP32 scale, a unified `StationVisionBridge` wrapper for Maritza's YOLO model, and a zero-ROS2 RTDE bridge (`polyscope_backup_bridge/`) for David and Safwan's PolyScope workflow. When physical commissioning exposed integration mismatches—such as differing empty-kettle tare assumptions (`620 g` in System A, `629 g` in System B, `~850 g` in early docs) and `tool0` vs `145 mm` TCP conventions—I updated `config.py` and the test suite so all subsystems shared consistent constants.

`[PERSONAL REFLECTION — WRITE IN YOUR OWN WORDS: Evaluate what worked well in the 5-person team collaboration, what could have been improved (e.g., unifying into a single Git repository earlier and agreeing on shared tare/frame conventions upfront), your personal strengths, and what you would do differently in a future engineering project.]`

---

## Appendix A: Order Execution Sequence Diagram

![Order Execution Sequence](diagrams/02_order_execution_sequence.png)
*Figure A1: End-to-end sequence from Nuxt HMI order entry through PyBullet collision checking, vision/scale/gripper verification, spout-TCP pouring, and `TASK_COMPLETED`.*

## Appendix B: Early URSim & HMI Validation Snapshots

| URSim Robot A (UR10e) | Early Nuxt HMI Ready State |
|---|---|
| ![URSim Robot A](figures/ursim_robotA_moving.png) | ![HMI Default Ready](figures/hmi_default_ready.png) |
