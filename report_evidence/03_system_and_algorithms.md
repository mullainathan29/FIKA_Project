# System Architecture, Algorithms & Doc-vs-Code Divergences (`03_system_and_algorithms.md`)

Diagrams (editable Mermaid sources in `diagrams/`):
- [`diagrams/01_system_architecture.mmd`](diagrams/01_system_architecture.mmd)
- [`diagrams/02_order_execution_sequence.mmd`](diagrams/02_order_execution_sequence.mmd)
- [`diagrams/03_state_machine_and_faults.mmd`](diagrams/03_state_machine_and_faults.mmd)
- [`diagrams/04_kettle_pouring_calibration.mmd`](diagrams/04_kettle_pouring_calibration.mmd)

---

## 1. Coordinate Frames, Units & Physical Constants
- **World / Base Frame (`workcell_link`):** Meters (`m`), radians (`rad`), seconds (`s`). Station coordinates in `fika_autonomous_core/config.py` L133–146 (`kettle_pickup`, `scale_plate`, `cup_dispenser[1..3]`, `serving[1..3]`).
- **Flange vs Gripper TCP:** `TOOL0_TO_GRIPPER_TCP = [0.0, 0.0, 0.145]` m along `+Z` of `tool0` (`config.py` L76). Recorded waypoints in `fika_recorded_waypoints.json` are joint-space (`rad`) configurations of `tool0` (`test_tool0_vs_tcp_offset_and_task_frames`).
- **Kettle Spout Tip TCP (`Kettle_Tip_TCP`):** `KETTLE_SPOUT_TIP_IN_TOOL0 = [-0.17675, 0.04026, 0.17411]` m, `KETTLE_SPOUT_TIP_ROTVEC = [-1.2163, -1.1851, 1.3631]` rad (`config.py` L92–93).
- **Scale Mass & Kettle Tare:** ESP32-C6 streams `"<grams> g\n"` at `115200` baud (~5 Hz, `scale_driver.py` L6). System A uses `KETTLE_EMPTY_MASS_G = 620.0` g (`config.py` L81); System B uses `KETTLE_EMPTY_WEIGHT_G = 629.0` g (`polyscope_rtde_runner.py` L50). Liquid density assumed `1.0 g/ml`.
- **Robotiq 2F-85 Gripper Positions (`config.py` L180–185):** `GRIPPER_OPEN = 0.0094` rad, `GRIPPER_RELEASE_KETTLE = 0.3890` rad, `GRIPPER_APPROACH_KETTLE = 0.4518` rad, `GRIPPER_CLOSE_KETTLE = 0.6055` rad, `GRIPPER_CLOSE_CUP = 0.1757` rad, empty-air threshold `> 0.75` rad.

---

## 2. Order Handling, Single-Order Enforcement & Execution (`rviz_hmi_server.py`)
1. **Admission & Session Sync:** Customer HMI (`:3000`) sends `submit_order` over WebSocket (`:8765`). Backend checks `not is_busy`, `not faulted`, `acceptingOrders`, and rejects `180 ml` unless `enableLargeCoffee180ml` is enabled in `params.yaml`. Only **1 active order** is allowed (`self.is_busy`); all connected clients receive `system_state` snapshots (`state_version`, `customer_view`, `active_order`) so iPad/laptop/phone stay synchronized.
2. **Pre-Motion Verification (`PLANNING`):** Ensures `ur10` gripper is open (`<= 0.12` rad) and `ur10e` gripper is at `0.389` rad (`0.30..0.50` rad), checks `scale_driver.check_kettle_has_coffee(dose_ml)` (`pre_net >= dose_ml + 50.0`), computes `pour_angle_rad, pour_angle_deg`, and verifies kettle/cup/serving-hatch via `vision_bridge` (`>= 80%` confidence, `±25 mm` XY, `±15°` kettle orientation).
3. **Simulation vs Physical Execution (`execute_trajectory_smooth`, L1485–1660):**
   - Both modes run the same PyBullet collision check (`>= 20.0 mm` clearance margin across interpolated waypoints) before motion.
   - **Physical (`--real`):** Requires `FollowJointTrajectory` action servers (`/ur10_joint_trajectory_controller`, `/ur10e_joint_trajectory_controller`) ready; sends parameterized `JointTrajectory` with `effective_speed = clip(speed_factor * (speed_pct / 60.0), 0.05, 0.65)`. Teach-pendant speed slider (`85%` or `100%`) scales hardware execution on top of `effective_speed`.
   - **Simulation (`--sim`):** Streams `positions[i]` directly into `bridge.q_ur10` / `bridge.q_ur10e` at `dt = 0.02 s` when action servers are absent (or via mock `ros2_control` when active) and computes `EnergyEffortMonitor` torque-velocity estimates.
4. **Closed-Loop Feedback Gates (`execution_verifier.py`):** After every trajectory, `ExecutionVerifier` checks `age <= 0.25 s`, `max(|q_t - q_c|) <= 0.015 rad`, `||p_t - p_c|| <= 0.008 m`, geodesic orientation `<= 0.030 rad`, and velocity `<= 0.005 rad/s` for `0.40 s`. After every grasp, `GripperVerifier` confirms contact (`< 0.75 rad`) before object attachment.
5. **Fault Handling & Recovery (`wait_for_fault_recovery`, L1306–1325; `clear_fault`, L2939–2980+):** Recoverable vision/scale/controller faults pause the active cycle in `TASK_FAILED` until the operator fixes the issue and sends `clear_fault`, which re-verifies controller readiness, scale coffee mass, and vision presence before resuming.

```text
function HANDLE_ORDER(request):
  assert not is_busy and not faulted and acceptingOrders
  assert dose_ml != 180 or enableLargeCoffee180ml
  lock_single_order(); broadcast(system_state -> PREPARING)
  pre_net = scale.read_net_coffee_g()
  assert pre_net >= dose_ml + 50.0
  angle_rad, angle_deg = compute_pouring_angle_from_weight(pre_net, dose_ml)
  assert vision.verify_kettle_ready() and vision.verify_cup_ready(cup_id)
  execute_passes_with_pybullet_and_verifiers()   # P1..P5 (coordinated overlaps P3||P4)
  assert vision.verify_objects_absent_for_pour(cup_id)
  pour_sec = compute_pour_hold_time_s(pre_net, base_hold_s, dose_ml)
  execute_spout_tcp_pour(angle_rad, pour_sec)   # P6a -> sleep(pour_sec) -> P6b||P7
  execute_retreat_and_home()                    # P8 -> verify_cup_returned -> P9 -> P10
  assert vision.verify_kettle_returned()
  dispensed_g = pre_mass - scale.read_mass_g()
  broadcast(TASK_COMPLETED); sleep(5s); unlock_to_READY()
```

---

## 3. Kettle Pouring Calibration, Interpolation & Pivot Invariance (`pouring.py`)
1. **Weight-to-Angle & Hold-Time Calculation (`pouring.py` L77–209):**
   - `remaining_ml = clip(net_volume_ml - target_volume_ml, 50, 1000)` -> linear interpolation on `LOOKUP_TABLE_V2` (`50..1000 ml` → `104.16..44.68°`).
   - `angle_deg = clip(base_deg - mid_fill_corr + fill_offset_deg + dose_corr, 30.0, 115.0)`:
     - `mid_fill_corr`: `180 -> -5.10°` up to `800 -> 0.00°`.
     - `fill_offset_deg`: `170 -> +4.00°`, `290 -> +3.00°`, `386..600 -> +1.80°`, `700..721 -> -0.75°`, `755 -> +1.65°`, `825 -> -1.25°`, `875 -> -0.75°`, `920 -> -1.00°`, `965 -> -1.40°`, `1000 -> -2.30°`.
     - `dose_corr`: `+1.82°` peak at `875 g` for `120 ml` (flow-knee clearing); `-0.85°` peak at `610 g` for `90 ml`.
   - `compute_pour_hold_time_s`: keeps `6.00 s` nominal, tapers down above `900 g` (`940 -> 0.65`, `975 -> 0.40`, `1000 -> 0.25`, plus `dose_extra_s` for `120 ml`), tapers `90 ml` at `610 g` (`0.70 -> 4.21 s`), and `120 ml` at `875 g` (`0.583 -> 3.50 s`).
2. **Stationary Spout-Tip Pivot IK (`plan_spout_tcp_pour`, L245–330):**
   - Computes world spout tip `p_spout_stationary = p_tool0_0 + R_tool0_0 * spout_tcp_in_tool0`.
   - For each tilt step `deg` in `linspace(0, total_tilt_deg, 18)`: rotates kettle by `R_y(-rad)` in `Kettle_Tip_TCP`, maps to `R_tool0_tilted = R_tool0_0 * (R_rel * R_y(-rad) * R_rel^-1)`, and solves flange position `p_tool0(t) = p_spout_stationary - R_tool0_tilted * spout_tcp_in_tool0` via damped-least-squares IK.

```text
function PLAN_SPOUT_TCP_POUR(q_start, total_tilt_deg, steps=18):
  p0, q0 = FK("ur10e", q_start)
  p_spout = p0 + R(q0) * KETTLE_SPOUT_TIP_IN_TOOL0
  for deg in linspace(0, total_tilt_deg, steps + 1):
    R_tool_t = R(q0) * R_rel * RotY(-radians(deg)) * R_rel.inv()
    p_tool_t = p_spout - R_tool_t * KETTLE_SPOUT_TIP_IN_TOOL0
    q_next = IK("ur10e", p_tool_t, R_tool_t, seed=q_curr)
    append(path, q_next)
  return fwd_path, hold_pose, reversed(fwd_path)
```

---

## 4. Documented Divergences (Documentation vs Actual Code)
1. **Spout TCP & Scale Interface (`docs/POURING_SEQUENCE_IMPLEMENTATION.md` vs `config.py` & `scale_driver.py`):** Doc lists earlier CAD TCP `[-161.04, +70.44, +190.18]` mm, `W_tare ≈ 850 g`, and `analog_in[0]` `[0–10 V]`; actual code uses teach-pendant `[-176.75, +40.26, +174.11]` mm (`37.6 mm` shift), `620.0 g` (`629.0 g` in Backup RTDE), and ESP32 USB serial (`115200` baud).
2. **36-Point Table vs Runtime Pouring (`pot_calibration.py` vs `pouring.py`):** `pot_calibration.py` (`COFFEE_POT_CALIBRATION_TABLE` from `UR10e_Coffee_Pot_Measurements.pdf`) is retained in `PouringEngine.compute_tilt_angle_from_calibration()` as legacy/fallback, whereas live orders call `compute_pouring_angle_from_weight()` (`LOOKUP_TABLE_V2` + empirical offsets).
3. **Backup vs Main `LOOKUP_TABLE_V2` Sync (`docs/FIKA_PROGRESS_AND_REMAINING_WORK.md` vs current `pouring.py`):** Dec 3 doc noted both were synced; since Dec 8–11, `pouring.py` added `dose_corr`, `compute_pour_hold_time_s`, and low/mid/high-fill anchors that were **not** back-ported to `polyscope_backup_bridge/polyscope_rtde_runner.py`.
4. **Launch Argument Wiring (`docs/FIKA_PROGRESS_AND_REMAINING_WORK.md` §2.3 vs `workcell_control.launch.py` L66–70):** `trajectory_profile` and `step_mode` **are** now declared in `workcell_control.launch.py`, contrary to the Dec 3 "What is Left" note.
5. **Dual SRDF Files:** Both `fika_ws/src/workcell_urdf/config/workcell_urdf.srdf` (audited by `test_offline_system_audit.py`) and `fika_ws/src/workcell_urdf/srdf/workcell_urdf.srdf` exist.
6. **Evaluation CSV Speed Column:** `autonomous_evaluation_log.csv` logs software `speedPct` (`60.0%`), not the physical UR teach-pendant slider (`85%` / `100%`).
