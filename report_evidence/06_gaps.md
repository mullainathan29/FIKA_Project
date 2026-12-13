# Evidence Gaps & Conflicting Records (`06_gaps.md`)

Ordered from **highest** to **lowest** priority for finalizing your 4–6 page VP774A individual report.

---

## 1. Highest-Priority Gaps (Supply or Confirm Before Final Submission)

1. **No Top-Level Git History for `fika_autonomous_core/`, `workcell_urdf/`, `polyscope_backup_bridge/`, `fika-robot-hmi-main/`:**
   - *Gap:* Only `Collaborative-robotic-coffee-serving-system/` and `hmi-reference/` have commit logs attributing work to Mullainathan (`a8b9019`, `fe2f340`) and Malcolm (`Malkithefreshdon`). Everything in `fika_autonomous_core/`, `fika_ws/src/workcell_urdf/`, `fika_ws/src/updated_urdf_model/`, `fika_ws/src/fika_workcell_panel/`, and `polyscope_backup_bridge/` has no top-level `.git` history.
   - *Action:* Confirm exact ownership of `fika_workcell_panel/` and `updated_urdf_model/` (e.g., whether `updated_urdf_model/` was a teammate CAD export or your own).
2. **Missing Physical Cell Photos & Current Digital Twin / RViz2 Screenshots:**
   - *Gap:* `report_evidence/figures/` contains Oct 12–19 URSim/HMI screenshots, Nov 30 vision calibration, and Dec 2 optimizer plots, but **zero photos of the physical ASSAR dual-robot workcell** and **zero screenshots of the Dec 3–11 `/twin` or RViz2 view**.
   - *Action:* Add 2–3 physical lab photos and 1 offline `--sim --presentation` `/twin` + RViz2 screenshot.
3. **Exact Empty Cup Tare Mass & Origin of `LOOKUP_TABLE_V2`:**
   - *Gap:* `cup_raw_weight_g` on Dec 11 was recorded as gross cup + coffee without a per-cup empty tare (`8.6 g` was derived on Dec 8; `~6–7 g` was noted on Dec 11). Also, `LOOKUP_TABLE_V2` (`26.11.2026`, `50–1000 ml`) appears in both `pouring.py` and `polyscope_rtde_runner.py`, separate from the 36-point `UR10e_Coffee_Pot_Measurements.pdf` table (`pot_calibration.py`).
   - *Action:* Confirm the exact cup brand/empty weight (`g`) and who measured `LOOKUP_TABLE_V2` on Nov 26.
4. **Post-Adjustment Low-Fill Retest (`170.5 g`, `289.4 g`) & `180 ml` Status:**
   - *Gap:* After the final two Dec 11 runs (`289.4 g` → `113.3 g` cup; `170.5 g` → `78.7 g` cup), `pouring.py` was updated to `101.04°` and `110.39°`, but **no physical re-test** is in `autonomous_evaluation_log.csv`. `180 ml` remains disabled and uncalibrated on hardware.
   - *Action:* Either run 2 quick low-fill verification pours or state clearly in the report that these two angles are pending re-test and `180 ml` is intentionally uncalibrated.
5. **Physical iPad Pro Kiosk Logs & Full `34/34` Post-Edit Regression Run:**
   - *Gap:* Multi-client sync was verified by `tests/test_hmi_and_launchers.py` (`6/6` passed Dec 11) and `tests/test_offline_system_audit.py` (`7/7` passed Dec 11), but `test_simulation_parity.py` and `test_trajectory_optimization.py` were last run on Dec 2–3 (`32/32`), and there are no captured logs/screenshots of the physical iPad Pro kiosk session.
   - *Action:* Note the exact test dates in Section 3 (do not claim a post-Dec-11 `34/34` pass unless re-run).

---

## 2. Conflicting Evidence Across Project Files (Already Flagged in `03_system_and_algorithms.md`)
- **Empty Kettle Tare Weight:** `config.py` / `scale_driver.py` use `620.0 g`, `polyscope_rtde_runner.py` uses `629.0 g`, and `docs/POURING_SEQUENCE_IMPLEMENTATION.md` wrote `~850 g`.
- **Dual SRDF Files:** `fika_ws/src/workcell_urdf/config/workcell_urdf.srdf` (audited by `test_offline_system_audit.py`) vs `fika_ws/src/workcell_urdf/srdf/workcell_urdf.srdf`.
- **Physical Energy Telemetry:** `EnergyEffortMonitor` computes torque-velocity work in simulation (`step_simulation`), whereas physical runs record `0.0 J` / `0.0 W` (not electrically metered).
- **Backup RTDE vs Main `pouring.py`:** `polyscope_backup_bridge/polyscope_rtde_runner.py` was not updated with the Dec 11 `pouring.py` `dose_corr` and `compute_pour_hold_time_s` changes.
