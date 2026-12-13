# FIKA Dual-Robot Coffee Serving System — Full Project Status & Roadmap

**Workspace:** `/home/mullai/fika`  
**Last Updated:** 2026-12-03

---

## 1. Work Completed Across the Entire FIKA Workspace

### A. Workcell CAD, URDF/SRDF & ROS 2 Hardware Control (`fika_ws/src/`)
- **Workcell Description & MoveIt Config ([workcell_urdf/](file:///home/mullai/fika/fika_ws/src/workcell_urdf/)):**
  - Full dual-arm URDF/Xacro & SRDF (`workcell_urdf.urdf.xacro`, `workcell_urdf.srdf`) with **zero inter-robot ACM exemptions** so all dual-arm proximity is strictly checked.
  - Configured `workcell_controllers.yaml`, `joint_limits.yaml`, `ompl_planning.yaml`, `kinematics.yaml`, and per-arm kinematics configs.
  - Launch infrastructure: `workcell_control.launch.py` (real & mock hardware), `fika_simulation.launch.py`, `read_only_mirror.launch.py`, `workcell_moveit.launch.py`.
- **Hardware Drivers & Custom UI:**
  - `Universal_Robots_ROS2_Driver` (`ur10e` @ `192.168.50.101`, `ur10` @ `192.168.50.102`), `ros2_robotiq_gripper` (Robotiq 2F-85 on both arms), `fika_workcell_panel` (RViz2 custom panel).

### B. Core Planning, Kinematics, Safety & Execution (`fika_autonomous_core/`)
- **Collision & Kinematics:** PyBullet `UnifiedPlanningScene` ([scene.py](file:///home/mullai/fika/fika_autonomous_core/scene.py)), `KinematicsEngine` ([kinematics.py](file:///home/mullai/fika/fika_autonomous_core/kinematics.py)), `HybridMotionPlanner` ([planner.py](file:///home/mullai/fika/fika_autonomous_core/planner.py)), `TrajectoryGenerator` ([trajectory.py](file:///home/mullai/fika/fika_autonomous_core/trajectory.py)).
- **Closed-Loop Verification & Object Lifecycle:**
  - `ExecutionVerifier` & `GripperVerifier` ([execution_verifier.py](file:///home/mullai/fika/fika_autonomous_core/execution_verifier.py)) enforcing target convergence, vibration settling, and contact-verified grasps.
  - `ObjectAttachmentManager` ([attachment.py](file:///home/mullai/fika/fika_autonomous_core/attachment.py)) and `SimulatedRobotiqGripper` / `SimulatedObjectManager` ([simulated_devices.py](file:///home/mullai/fika/fika_autonomous_core/simulated_devices.py)) for full simulation-to-hardware parity.
  - `EnergyEffortMonitor` ([energy.py](file:///home/mullai/fika/fika_autonomous_core/energy.py)) streaming live cycle time, energy (J/Wh), peak power, and actuator effort.
- **Gripper & Approach Fixes ([config.py](file:///home/mullai/fika/fika_autonomous_core/config.py), [rviz_hmi_server.py](file:///home/mullai/fika/fika_autonomous_core/rviz_hmi_server.py)):**
  - Updated recorded gripper references (`GRIPPER_OPEN = 0.0094`, `GRIPPER_APPROACH_KETTLE = 0.4518`, `GRIPPER_CLOSE_KETTLE = 0.6055`, `GRIPPER_RELEASE_KETTLE = 0.3890`, `GRIPPER_CLOSE_CUP = 0.1757`).
  - Set `ur10e` kettle approach and drop-off to `GRIPPER_RELEASE_KETTLE` (`0.3890 rad`) in both simulation and physical modes to prevent hitting the kettle body, plus pre-task gripper open checks in `PLANNING`.

### C. Spout-Tip TCP Pouring & ESP32 Weighing Scale
- **Measured `Kettle_Tip_TCP` ([config.py](file:///home/mullai/fika/fika_autonomous_core/config.py), [pouring.py](file:///home/mullai/fika/fika_autonomous_core/pouring.py)):**
  - Updated `KETTLE_SPOUT_TIP_IN_TOOL0` to `[-0.17675, 0.04026, 0.17411]` m and `KETTLE_SPOUT_TIP_ROTVEC` to `[-1.2163, -1.1851, 1.3631]` rad from the UR10e teach pendant, fixing the `37.6 mm` offset and pivoting around the `-Y` axis in `Kettle_Tip_TCP` frame.
- **ESP32 Scale & Pouring Calibration ([scale_driver.py](file:///home/mullai/fika/fika_autonomous_core/scale_driver.py), [Scale_FikaRobot/](file:///home/mullai/fika/fika_ws/src/Scale_FikaRobot/)):**
  - Live USB serial driver (`/dev/ttyACM*` auto-detect), pre-order liquid sufficiency checks, and simulated progressive pour curve.
  - Empirically calibrated `HIGH_FILL_BACKOFF_ANCHORS` (`825–1000 ml`) and `MID_FILL_CORR_ANCHORS` (`180–800 ml`) across the conical kettle geometry for `90 ml` and `120 ml` orders (verified physically to `88.8 g` for `90 ml` and `117.3 g` for `120 ml`), synced in both [pouring.py](file:///home/mullai/fika/fika_autonomous_core/pouring.py) and [polyscope_rtde_runner.py](file:///home/mullai/fika/polyscope_backup_bridge/polyscope_rtde_runner.py).

### D. Vision Subsystem ([vision_bridge.py](file:///home/mullai/fika/fika_autonomous_core/vision_bridge.py), [vision_model/](file:///home/mullai/fika/fika_ws/src/vision_model/))
- Multi-mode `StationVisionBridge` (`mode_a_simulated`, `mode_b_recorded`, `mode_c_physical`) using YOLO Pose (`best.pt`) and camera homography (`homography.npy`) on Logitech C922 (`/dev/video0`).
- Pre-motion kettle/cup verification, pre-pour absence check, served-cup verification, and `3.5 s` polling kettle-return verification (preventing false failures during arm retraction).

### E. Supervisor, Nuxt HMI & Multi-Iteration Trajectory Optimization
- **Supervisor & HMI ([rviz_hmi_server.py](file:///home/mullai/fika/fika_autonomous_core/rviz_hmi_server.py), [fika-robot-hmi-main/](file:///home/mullai/fika/fika-robot-hmi-main/)):**
  - Nuxt web kiosk (`:3000`) + WebSocket supervisor (`:8765`), step-by-step commissioning (`--step-mode`), failure injection, and RViz trajectory comparison markers.
- **Trajectory Optimization ([optimizer.py](file:///home/mullai/fika/fika_autonomous_core/optimizer.py), [optimize_trajectories.py](file:///home/mullai/fika/tools/optimize_trajectories.py), [fika_optimized_trajectories.json](file:///home/mullai/fika/fika_optimized_trajectories.json)):**
  - Analyzed all 30 Dec 1 waypoints and generated 5 profiles (`baseline` `87.58 s`, `conservative` `78.53 s`, `balanced` `67.79 s` / `-22.6%`, `fastest` `58.37 s` / `-33.4%`, `coordinated` `55.38 s` / `-36.8%`), all preserving `>= 23.8 mm` clearance and all 13 fixed targets.
  - Raised `effective_speed` ceiling from `0.45` to `0.65` and implemented `execute_dual_trajectory_smooth(...)` with **4 collision-verified simultaneous dual-arm windows** (`P3 || P4`, `rev_path || P7`, `P8 || P9`, `P10a_final || P10b`).
  - Physically verified `fastest` profile end-to-end on the real UR10 + UR10e with real scale and camera.

### F. Zero-ROS2 PolyScope Backup System ([polyscope_backup_bridge/](file:///home/mullai/fika/polyscope_backup_bridge/))
- Standalone fallback system (`scale_hmi_bridge.py`, `colleague_client.py`, `polyscope_rtde_runner.py`, `local_scale_hmi_rtde.py`, `test_backup_bridge.py`) with `ur-rtde==1.6.6` installed, tested both via network pub/sub and direct laptop RTDE execution.

### G. Diagnostics & Automated Test Suite ([tools/](file:///home/mullai/fika/tools/), [tests/](file:///home/mullai/fika/tests/))
- Hardware readiness check ([check_real_robot_setup.py](file:///home/mullai/fika/check_real_robot_setup.py)), `check_scale.py`, `check_camera.py`, `test_gripper.py`, `record_waypoint.py`, `step_console.py`.
- Automated regression suites: `test_offline_system_audit.py` (7 tests), `test_simulation_parity.py` (7 tests), `test_trajectory_optimization.py` (13 tests), and `test_backup_bridge.py` (1 test).

---

## 2. What Is Left & Recommendations for Stability and Production Readiness

### Immediate Morning Tasks
1. **Physical Real-Robot Test of `coordinated` Profile:**
   - Verified in simulation (`test_order_cycle_profiles_and_cup_sizes[coordinated-medium-120.0]`: `1 passed in 39.66s`), not yet tested on the physical robots.
2. **Post-Commissioning Full Regression Re-Run:**
   - Run all 4 test files together (`test_offline_system_audit.py`, `test_simulation_parity.py`, `test_trajectory_optimization.py`, `test_backup_bridge.py`) after finalizing physical tuning.
3. **Wire `trajectory_profile` into [workcell_control.launch.py](file:///home/mullai/fika/fika_ws/src/workcell_urdf/launch/workcell_control.launch.py):**
   - Once `coordinated` is validated on hardware, expose `trajectory_profile` as a launch argument so Terminal 1 starts the desired profile without `start_bridge:=false`.

### Stability & Robustness Improvements
4. **Multi-Cup Optimization (`cup_2`, `cup_3`):**
   - Currently cached/coordinated passes are optimized for `cup_1` (`--single-cup`). Extending optimized & coordinated trajectories to dispenser slots 2 and 3 will allow uninterrupted 3-cup batches.
5. **Post-Pour Scale Audit & Drift Logging:**
   - After `verify_kettle_returned`, compare `pre_net - post_net` from the ESP32 scale against `dose_ml`, log actual poured accuracy to the HMI, and flag excessive drift automatically.
6. **Camera Exposure & Focus Lock:**
   - Lock Logitech C922 (`/dev/video0`) exposure, white balance, and autofocus via `v4l2-ctl` at startup to prevent lighting glare on the stainless kettle from dropping YOLO detection confidence.
7. **One-Click Safe Home Recovery:**
   - Add an automated collision-checked "Recover to Home" action in `FikaHmiSupervisor` after `TASK_FAILED` or E-Stop recovery so operators don't have to manually jog arms back to `working_home_pose`.
8. **Optional `180 ml` Calibration:**
   - If `180 ml` (Large) is re-enabled later, run 1–2 physical pours to validate/tune the high-dose curve.
9. **Process & Port Arbitration:**
   - Guard `/dev/ttyACM1` and port `8765` cleanly (e.g., startup lockfile or systemd unit) so the main ROS 2 server and `polyscope_backup_bridge` cannot contend for the serial port.
