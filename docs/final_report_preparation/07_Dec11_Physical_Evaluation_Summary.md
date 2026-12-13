# FIKA System A (Main Autonomous) — Physical Evaluation Summary (Dec 11, 2026)

**Execution Mode:** Physical (`coordinated` profile, software speed `60%`)  
**Full Trial Dataset:** [`Dec11_Autonomous_Physical_Evaluation.csv`](file:///home/mullai/fika/docs/final_report_preparation/Dec11_Autonomous_Physical_Evaluation.csv) (34 logged runs: 32 completed, 2 early pre-pour vision/cup-presence checks; raw logger [`autonomous_evaluation_log.csv`](file:///home/mullai/fika/autonomous_evaluation_log.csv))

---

## 1. Key Engineering Changes Validated Today

1. **Dynamic High-Fill & Dose-Aware Hold Time (`PouringEngine.compute_pour_hold_time_s`):**
   - Scaled down the default `6.00 s` pour hold time above `900 g` net (`2.12–2.83 s` at `~983 g`, `1.50–2.33 s` at `~1020 g`) to stop post-angle over-pouring when the kettle is nearly full.
   - Added dedicated order-type entry points `compute_90ml_pour_params`, `compute_120ml_pour_params`, and `compute_pour_params_for_order` in `fika_autonomous_core/pouring.py`.
2. **Spout-Lip Flow-Knee Compensation (`~876 g` & `~746 g`):**
   - At `~876 g` net (`120 ml`), `58.66–59.17°` exhibited a ±25 g spout-lip threshold spread; pushing past the knee to `60.42°` with a shorter `3.60 s` hold stabilized delivery (`130.1 g` dispensed, `124.0 g` cup gross).
   - At `~610 g` net (`90 ml`), trimming `dose_corr` to `-0.85°` (`73.41°`) with `4.21 s` hold brought cup gross from `110.0 g` down to `92.8 g`.
3. **Physical Cycle-Time Benchmarking (`coordinated` profile, 25.7 mm min simulated clearance):**
   - **85% Teach Pendant Speed** (11 logged runs from 18:04–19:25): **`89.67 – 97.76 s`** (mean `95.25 s`).
   - **100% Teach Pendant Speed** (17 logged runs from 19:30–20:31): **`84.80 – 91.46 s`** (mean `87.61 s`).

---

## 2. Validated Operating Points Across the Kettle Fill Range

*(Empty cup mass ≈ `6–7 g`, so `cup_raw_weight_g` ≈ `net_coffee_in_cup + 6–7 g`.)*

| Net Fill Band | Order | Pour Angle | Hold Time | Scale Dispensed | Cup Raw Weight | Status |
|---|---|---:|---:|---:|---:|---|
| `982.8 g` | `120 ml` | `53.76°` | `2.83 s` | `127.2 g` (`+7.2 g`) | `120.5 g` | Validated |
| `982.9 g` | `90 ml` | `52.15°` | `2.12 s` | `106.1 g` (`+16.1 g`) | `99.5 g` | Validated |
| `876.7 g` | `90 ml` | `57.63°` | `6.00 s` | `97.6 g` (`+7.6 g`) | `90.9 g` | Validated |
| `876.7 g` | `120 ml` | `60.42°` | `3.60 s` | `130.1 g` (`+10.1 g`) | `124.0 g` | Validated (locked) |
| `746.9 g` | `120 ml` | `67.12°` | `6.00 s` | `135.6 g` (`+15.6 g`) | `129.6 g` | Validated (repeat 1) |
| `746.4 g` | `120 ml` | `67.10°` | `6.00 s` | `136.3 g` (`+16.3 g`) | `130.6 g` | Validated (repeat 2) |
| `746.2 g` | `90 ml` | `65.78°` | `6.22 s` | `91.8 g` (`+1.8 g`) | `86.6 g` | Validated |
| `610.3 g` | `120 ml` | `76.03°` | `6.00 s` | `134.6 g` (`+14.6 g`) | `129.2 g` | Validated |
| `610.0 g` | `90 ml` | `73.41°` | `4.21 s` | `98.5 g` (`+8.5 g`) | `92.8 g` | Validated |
| `511.7 g` | `120 ml` | `82.35°` | `6.00 s` | `125.7 g` (`+5.7 g`) | `120.0 g` | Validated |
| `386.3 g` | `90 ml` | `89.54°` | `6.00 s` | `96.9 g` (`+6.9 g`) | `90.9 g` | Validated |
| `289.4 g` | `120 ml` | `99.84°` | `6.00 s` | `119.2 g` (`-0.8 g`) | `113.3 g` | Adjusted to `101.04°` (pending retest) |
| `170.5 g` | `90 ml` | `108.18°` | `6.00 s` | `84.8 g` (`-5.2 g`) | `78.7 g` | Adjusted to `110.39°` (pending retest) |

---

## 3. Notes for Team Sharing

- `autonomous_evaluation_log.csv` logs `speed_ur10e_pct` / `speed_ur10_pct` from the software `speedPct` parameter (`60.0%`), while `Dec11_Autonomous_Physical_Evaluation.csv` adds `pendant_speed_pct` (`85%` vs `100%`) and `cup_raw_weight_g` recorded on the external cup scale.
- Two early runs failed before pouring (`17:36:47` Cup 1 missing from slot 1; `17:39:43` pre-pour camera communication failure); zero robot or gripper collisions occurred across all 34 trials (`min_clearance_mm = 25.7 mm`).
