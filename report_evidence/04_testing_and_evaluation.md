# Testing, Evaluation & Engineering Judgment (`04_testing_and_evaluation.md`)

Full structured records are in [`test_matrix.csv`](test_matrix.csv) and [`../docs/final_report_preparation/Dec11_Autonomous_Physical_Evaluation.csv`](../docs/final_report_preparation/Dec11_Autonomous_Physical_Evaluation.csv).

---

## 1. Automated Offline, Simulation & Integration Test Suites
- **34 automated tests** across 5 test files (`docs/final_report_preparation/04_Quantitative_Results.csv` L103–137):
  - `tests/test_offline_system_audit.py` (**7 tests**): SRDF/PyBullet zero inter-robot ACM exemptions, `tool0` vs `145 mm` TCP offset, `ExecutionVerifier` convergence/settling, `GripperVerifier` empty-air rejection, `< 1 mm` `Kettle_Tip_TCP` invariance, `>= 20 mm` clearance, and `StationVisionBridge` gating. **Last re-run in this workspace (Dec 11, post-pouring edits): 7/7 passed** (together with 6/6 HMI tests = **13/13 passed in 3.89 s**).
  - `tests/test_hmi_and_launchers.py` (**6 tests**): `ControllerOwnershipLock` mutual exclusion, Backup HMI `90/120 ml` & 50 s gating, launcher `--help`/permissions, `180 ml` rejection + persisted admin toggle, 3-client WS race/late-joiner sync, and `BackupSessionManager`. **Last re-run Dec 11: 6/6 passed.**
  - `tests/test_simulation_parity.py` (**7 tests**) & `tests/test_trajectory_optimization.py` (**13 tests**) & `polyscope_backup_bridge/test_backup_bridge.py` (**1 test**, 7 assertions): Passed in full `32/32` run on Dec 2–3 prior to Dec 8–11 pouring/HMI edits; not re-run after Dec 11 edits.

---

## 2. Simulation Benchmark: 5 Trajectory Profiles (Dec 2, 2026)
Source: `fika_optimized_trajectories.json`, `optimization_results/waypoint_analysis.json`. All 5 profiles preserve all 13 fixed functional poses and `>= 23.8 mm` PyBullet clearance:

| Profile | Sim Cycle Time (s) | Motion Time (s) | Full Stops | Min Clearance (mm) | Dual-Arm Distance (m) | Status |
|---|---:|---:|---:|---:|---:|---|
| `baseline` | `87.581` | `76.238` | `25` | `23.8` | `9.200` | Simulated benchmark |
| `conservative` | `78.528` (`-10.34%`) | `67.688` | `19` | `23.8` | `8.449` | Simulated benchmark |
| `balanced` | `67.788` (`-22.60%`) | `58.298` | `19` | `23.9` | `8.168` | Default sim profile |
| `fastest` | `58.366` (`-33.36%`) | `49.476` | `19` | `23.9` | `8.168` | Physically tested Dec 2–3 |
| `coordinated` | `55.375` (`-36.77%`) | `46.685` | `19` | `23.9` | `8.168` | Physically tested Dec 11 |

---

## 3. Physical Evaluation (Dec 11, 2026 — `coordinated` Profile)
Source: `autonomous_evaluation_log.csv` (34 rows: 32 completed, 2 pre-pour faults) + user-recorded `cup_raw_weight_g`.

### A. Mass Measurement Methodology (Important Caveat)
- **Scale Dispensed Mass (`dispensed_g`):** `pre_gross_g - post_gross_g` from the ESP32-C6 kettle scale (`EMPTY_KETTLE_MASS_G = 620.0 g`, assuming `1.0 g/ml`).
- **Cup Raw Weight (`cup_raw_weight_g`):** Gross mass of paper cup + poured coffee weighed externally. Empty cup mass was not tared per trial (`~6–7 g` typical on Dec 11; `8.6 g` derived on Dec 8). Therefore, net coffee in cup is ~`cup_raw_weight_g - 7 g`, and ~`5–8 g` difference between `dispensed_g` and `cup_raw_weight_g` reflects cup tare minus spout/transit drip.
- **Controlled Comparison Caveat:** Trials across `17:27–20:31` varied fill level (`170.5–1024.0 g`), pendant speed (`85%` vs `100%`), and pouring parameters between iterations; only back-to-back runs at matching parameters (e.g., `746.9 g` & `746.4 g` `120 ml`) represent direct repeatability checks.

### B. Physical Cycle Times (`coordinated`, software `speedPct = 60%`)
- **85% Pendant Speed (`n = 11` completed runs, 18:04–19:25):** `89.67 – 97.76 s`, mean `95.25 s`.
- **100% Pendant Speed (`n = 17` completed runs, 19:30–20:31):** `84.80 – 91.46 s`, mean `87.61 s`.
- Physical cycle times exceed the `55.38 s` simulated benchmark due to `60%` software speed (`<= 0.65` cap), physical settling waits, live vision/scale polling, and the `5 s` pickup dwell.

### C. Validated vs Pending Physical Pours
- **Validated (`386–983 g` net):** `90 ml` (`86.6–99.5 g` cup gross across `386–983 g` net); `120 ml` (`120.0–130.6 g` cup gross across `511–983 g` net, including `746.9 g` / `746.4 g` repeat pair `129.6 g` & `130.6 g` cup).
- **Pre-Adjustment / Pending Retest:** `289.4 g` (`120 ml`: `119.2 g` dispensed / `113.3 g` cup at `99.84°`, raised to `101.04°`) and `170.5 g` (`90 ml`: `84.8 g` dispensed / `78.7 g` cup at `108.18°`, raised to `110.39°`).
- **Missing / Unvalidated Physical Tests:** `180 ml` (Large, intentionally disabled), `cup_2`/`cup_3` physical multi-cup sequence, physical electrical energy metering (`EnergyEffortMonitor` reports `0.0 J` on real hardware), and physical iPad Pro multi-client log evidence.

---

## 4. Engineering Judgment: Accuracy, Safety, Reliability & Handover
- **Accuracy:** Closed-loop trajectory verification (`< 0.015 rad` / `< 0.008 m`) and `Kettle_Tip_TCP` invariance (`< 1 mm` offline) are strong; open-loop timed pouring achieves ~`±10 g` once calibrated across fill bands, but remains sensitive (`±20 g`) near the spout-lip onset knee (`~876 g`, `59.1°`) unless tilted past the knee.
- **Safety:** Removing 18 inter-robot SRDF exemptions, enforcing `>= 20 mm` PyBullet separation (`25.7 mm` min in `coordinated`), `0.65` software speed ceiling, and `ControllerOwnershipLock` provide strong software safeguards, while clearly preserving the physical UR E-stop as the safety-rated stop.
- **Reliability & Handover:** System A and System B are independently launchable, fault-gated (`wait_for_fault_recovery` + `clear_fault` re-checks), and well-documented for next year's team, with clear next priorities: re-test `170–290 g` low-fill tweaks, calibrate `180 ml`, extend `coordinated` paths to `cup_2`/`cup_3`, and consolidate code into a single Git repository.
