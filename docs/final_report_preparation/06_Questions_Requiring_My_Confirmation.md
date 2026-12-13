# Questions Requiring Your Confirmation

Only remaining items that cannot be verified from the workspace or your confirmed ownership notes are listed below:

1. **Final Physical Pouring Repeatability Trials (`R3`, `R5`, `R6`):**
   - After the final 2026-12-03 `pouring.py` high-fill recalibration (`55.77°` for `90 ml`, `57.25°` for `120 ml` at `963.6 g` net), what net and gross weights were measured?
   - Were formal 20-cycle statistical repeatability trials (`>= 18/20` cup pickup, `>= 18/20` coffee delivery, `>= 90%` vision accuracy, `20` consecutive dry cycles) completed?
2. **Physical iPad Pro Demonstration & Multi-Device Testing:**
   - Was multi-device synchronization (iPad Pro + laptop/phone) tested live on the physical iPad Pro over the local network, and were any iPadOS Safari layout or reconnection issues observed?
3. **PolyScope Backup `wait_for_status(2)` Physical Re-Test:**
   - Was the updated `1 -> 0 -> 1` completion detection in `local_scale_hmi_rtde.py` re-tested on the physical UR10e after the earlier `TimeoutError: Timeout waiting for DONE`?
4. **Empty Disposable Cup Mass:**
   - What is the exact measured dry weight (in grams) of the disposable cup used in the physical trials so gross cup measurements (`125.0 g`, `88.8 g`, `117.3 g`, `67.0 g`, `196.3 g`) can be converted cleanly to net poured mass in the report tables?
