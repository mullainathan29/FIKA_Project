# Individual Technical Contribution Draft — Mullainathan V H

**Course:** Design and Development Project II (VP774A) — Master's in Intelligent Automation, University of Skövde  
**Project:** Collaborative Robotic Coffee Serving System (FIKA Robotic Café)  
**Target Length:** ~1,300–1,450 words (preliminary technical draft for independent academic writing)

---

## 1. Your Role and Responsibilities

Within the five-member project team (Mullainathan, David, Safwan, Maritza, and Malcom), my initial assignment per the Project Plan (`Project Plan – Design & Development Project II.pdf`) was **Lead for WP3 (HMI and Supervisory Controller)**, supported by Safwan, alongside shared participation in **WP5 (System Integration and Evaluation)**. Initially, WP3 encompassed developing the Python supervisory controller, process state machine, subsystem communication interfaces, fault handling, and integrating the web-based HMI.

As the system evolved from early PolyScope/digital-I/O prototyping toward collision-checked autonomous operation, I took primary engineering ownership of the core software, kinematics, and system-integration architecture:

- **Original CAD and URDF/Xacro Workcell Modelling:** Developing the workcell CAD assembly and `workcell_urdf` URDF/Xacro/SRDF model, establishing unified coordinate frames across the dual-robot table.
- **Autonomous Architecture & Supervisory Control:** Designing the centralized Python asyncio supervisor (`Collaborative-robotic-coffee-serving-system/supervisor/` and `fika_autonomous_core/rviz_hmi_server.py`) and ROS 2 `FollowJointTrajectory` / `GripperCommand` orchestration.
- **Collision-Aware Motion Planning & Trajectory Optimization:** Building the PyBullet `UnifiedPlanningScene` (`scene.py`), `KinematicsEngine` (`kinematics.py`), `HybridMotionPlanner` (`planner.py`), minimum-jerk `TrajectoryGenerator` (`trajectory.py`), and multi-iteration `optimizer.py`.
- **Execution Verification & Pouring Algorithm Development:** Implementing `ExecutionVerifier` and `GripperVerifier` (`execution_verifier.py`), simulation-to-hardware parity (`simulated_devices.py`), and `PouringEngine` (`pouring.py`) using `Kettle_Tip_TCP` kinematics.
- **Digital Twin & Subsystem Integration:** Developing the `/twin` live digital twin, extending Malcom's initial Nuxt HMI (`hmi-reference` / `fika-robot-hmi-main`) with global multi-device synchronization, integrating Maritza's vision model (`vision_model/`) and 36-point pouring dataset, Malcom's ESP32 weighing-scale firmware (`Scale_FikaRobot/`), and David and Safwan's 30 taught waypoints and PolyScope RTDE routines (`polyscope_backup_bridge/`).

---

## 2. Your Technical Contributions

### A. Dual-Robot Architecture and Autonomous Execution
**Engineering problem:** Two 6-DOF manipulators (UR10e for kettle handling/pouring; UR10 for cup handling/serving) share a compact pouring zone. Early PolyScope routines taught by David and Safwan (`REG_START=42`, `REG_ANGLE=42`, `REG_STATUS=42`) operated sequentially over digital I/O without dynamic collision checking or unified fault recovery.  
**Implemented solution:** I implemented a centralized supervisor (`FikaHmiSupervisor` in `rviz_hmi_server.py`) enforcing an explicit deterministic state machine (`IDLE`, `PLANNING`, `GRIPPING`, `VERIFYING_GRASP`, `EXECUTING`, `VERIFYING_TARGET`, `VERIFYING_SETTLING`, `POURING`, `SERVING`, `TASK_COMPLETED`, `TASK_FAILED`). Rather than replacing PolyScope outright, I retained David and Safwan's PolyScope/RTDE stack as a zero-ROS2 backup (`polyscope_backup_bridge/`) protected by a mutual-exclusion lock (`controller_lock.py`), while making ROS 2 + MoveIt + PyBullet the primary autonomous controller. To reduce idle waiting safely, I implemented `execute_dual_trajectory_smooth()` with staggered dual-arm overlap across four verified windows (`P3 || P4`, `rev_path || P7`, `P8 || P9`, `P10a_final || P10b`).

### B. Digital Workcell and Collision-Aware Motion Planning
**Engineering problem:** Early integration trials experienced physical collisions because auto-generated MoveIt collision matrices exempted adjacent link pairs and lacked live attached-object geometry.  
**Implemented solution:** Starting from my CAD assembly and `workcell_urdf` model, I audited `workcell_urdf.srdf` to enforce **zero inter-robot ACM exemptions** and built `UnifiedPlanningScene` (`scene.py`) in PyBullet with attached kettle/cup collision volumes and a strict `>= 20.0 mm` minimum separation constraint. Using the 30 waypoints physically taught by David and Safwan (`fika_recorded_waypoints.json`), I implemented `optimizer.py` to classify 13 fixed functional targets, simplify redundant approach/retreat segments, and apply minimum-jerk fifth-order polynomial time parameterization (`s(t) = 10τ³ - 15τ⁴ + 6τ⁵`).  
**Resulting improvement:** Across five generated profiles in `fika_optimized_trajectories.json`, simulated cycle time dropped from `87.581 s` (`baseline`, `25` stops) to `67.788 s` (`balanced`, `-22.6%`, `19` stops), `58.366 s` (`fastest`, `-33.4%`), and `55.375 s` (`coordinated`, `-36.8%`), preserving `>= 23.8 mm` simulated clearance and all 13 fixed task poses.

### C. Physical Execution Verification and Reliability
**Engineering problem:** In early physical and simulated runs, trajectories advanced before physical arm settling completed, virtual objects attached when grippers closed in empty air, and post-delivery vision checks failed when the UR10 gripper occluded Cup 1.  
**Implemented solution:** I implemented `ExecutionVerifier` (joint/Cartesian error convergence and velocity damping gates) and `GripperVerifier` (finger-position contact validation) in `execution_verifier.py`. I also added `wait_for_fault_recovery()` and verified `clear_fault` checks in `rviz_hmi_server.py` so mid-cycle recoverable faults pause the active order without allowing a new order to preempt it, and moved `verify_cup_returned()` to execute after `P8_ur10_retreat_safe`.

### D. Precision Pouring and Calibration
**Engineering problem:** Rotating the kettle around `tool0` caused `37.6 mm` of spout translation away from the cup rim, and a fixed tilt angle could not dose `90 ml` or `120 ml` accurately across changing liquid levels in the conical kettle.  
**Implemented solution:** Using Maritza's 36-point pouring dataset (`UR10e_Coffee_Pot_Measurements.pdf`) and teach-pendant TCP measurements (`KETTLE_SPOUT_TIP_IN_TOOL0 = [-0.17675, 0.04026, 0.17411]` m), I implemented `PouringEngine` (`pouring.py`) to pivot purely around the `-Y` axis in `Kettle_Tip_TCP` while interpolating tilt from live net coffee mass read via Malcom's ESP32 scale (`HIGH_FILL_BACKOFF_ANCHORS` and `MID_FILL_CORR_ANCHORS`). Physical tests on 2026-12-03 identified a `+1.8°` mid-fill offset (`125.0 g` gross cup weight for `120 ml` at `534.6 g` net) and steep high-fill sensitivity (`~45 g/deg` around `960 g` net: `0.0 g` dispensed at `52.16°`, `60.0 g` net dispensed at `56.0°`, `196.3 g` gross at `58.84°`), leading to refined anchors (`55.77°` for `90 ml`, `57.25°` for `120 ml` at `963.6 g` net).

### E. System Integration and Operational Interfaces
**Engineering problem:** Independently developed vision (`vision_model`), ESP32 scale (`Scale_FikaRobot`), Nuxt HMI (`hmi-reference`), and PolyScope backup components required unified supervision, single-order enforcement across multiple client devices, and live observability.  
**Implemented solution:** I integrated `StationVisionBridge` (`vision_bridge.py`) with single-owner MJPEG streaming (`:8766`), `ScaleDriver` (`scale_driver.py`), and a server-authoritative WebSocket session (`state_version` monotonicity, atomic single-order reservation, 5 s backend-managed completion reset) in `rviz_hmi_server.py`. I extended Malcom's Nuxt HMI with functional `/dev` admin controls (including `180 ml` gating), a 16:9 `/twin` digital twin (live 2D SVG arm kinematics + MJPEG + vision errors), iPad Pro PWA configuration, synchronized backup HMI (`backup_hmi_server.py`), and unified launchers (`launch_fika_main.sh`, `launch_fika_backup.sh`).

---

## 3. Testing, Evaluation and Engineering Judgement

Automated offline verification (`ROS_DOMAIN_ID=99`) across all 5 test files covers **34 tests**: `test_offline_system_audit.py` (7), `test_simulation_parity.py` (7), `test_trajectory_optimization.py` (13), `test_hmi_and_launchers.py` (6), and `test_backup_bridge.py` (1). *(An earlier 32-test run passed prior to adding the 2 multi-client synchronization tests in `test_hmi_and_launchers.py`; post-pouring-calibration subsets passed `7/7`, `6/6`, and `5/5`.)*

**Simulated vs. Physical Performance:** Simulated benchmarks establish theoretical cycle-time gains (`87.581 s` → `55.375 s`) and `>= 23.8 mm` clearance under ideal dynamics. Physically measured cycle times are longer due to controller settling, scale/vision polling, and customer pickup dwell (e.g., `126.81 s` measured for `120 ml` `coordinated` at `50%` speed). `EnergyEffortMonitor` (`energy.py`) estimates joint actuator effort in PyBullet simulation; on physical hardware where joint torque feedback is unavailable, `0.0 J` / `0.0 W` in logs reflects unavailable torque telemetry rather than zero energy consumption. Physical iPad Pro field testing and formal 20-cycle pouring repeatability trials remain pending confirmation.

---

## 4. Challenges, Problem-Solving and Learning

1. **Early Collisions vs. Collision-Free Operation:** Early integration collisions were traced to permissive SRDF link exemptions and unverified transitions. Enforcing zero inter-robot ACM exemptions and `>= 20.0 mm` PyBullet gating eliminated collisions across all subsequent simulated and physical `fastest`/`coordinated` trials.
2. **Premature Transitions & Virtual Attachment:** Command-only progression caused motion overlap and false grasps. Closed-loop `ExecutionVerifier` and contact-gated `GripperVerifier` resolved both failure modes.
3. **Gripper Occlusion & High-Fill Pour Nonlinearity:** Physical testing revealed that `verify_cup_returned` failed when executed before UR10 retreated clear of Cup 1, and that conical kettle geometry exhibits `~45 g/deg` sensitivity above `900 ml`. Reordering `P8_ur10_retreat_safe` before vision verification and calibrating separate high-fill/mid-fill anchors resolved these hardware-specific behaviors.

---

## 5. Reflection on Teamwork and Your Own Contribution

Clear division of responsibilities enabled parallel progress across five members: David and Safwan on physical UR10/UR10e teaching, PolyScope/RTDE, and mechanical fixtures; Maritza on vision/YOLO and the 36-point pouring dataset; Malcom on the initial Nuxt HMI and ESP32 scale firmware; and Mullainathan on CAD/URDF modelling, ROS 2/MoveIt/PyBullet architecture, supervisory control, trajectory optimization, pouring algorithms, digital twin, and full-system integration.

**Personal Reflection Prompts (to complete in your own words):**
- *What worked well in coordinating across five members with distinct hardware and software deliverables?*
- *How did early interface definitions (`Integration Concept 22.11.2026.pdf`) help or limit integration?*
- *What were your strongest technical contributions, and which engineering skills would you develop further?*
- *What would you structure differently in a future multi-robot integration project?*
