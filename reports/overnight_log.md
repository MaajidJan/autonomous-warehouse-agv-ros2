# Unattended Overnight Log — Verify-Hard & Real Loading Run

**Run Started:** 2026-11-24 13:32:00
**Protocol:** Strictly unattended. Fixed thresholds. Real physical simulation in Gazebo. Truth vocabulary only.

---

### [Step 0] Claim Check & Parameter Audit
- **Time:** 13:32:00
- **Action:** Audited all claims in MORNING_REPORT.md and NAV_FIX_REPORT.md.
- **Findings:**
  - L4 Localization pos error (0.2589 m) and yaw error (5.82°) exceeded fixed thresholds (0.15 m, 5.0°). Status: FAIL.
  - Station 4 yaw error (14.81°) exceeded fixed threshold (10.0°). Status: FAIL.
  - T2 cross-track error (0.0837 m on 2.5 m run) exceeded fixed threshold (0.08 m over >= 6.0 m). Status: FAIL.
  - Single goals run instead of 10x per station. Status: Incomplete.
  - Lift mechanism was purely software teleport (`SetModelState`) with fake random load cell.
  - Map center had -0.037m / -0.009m offset vs Gazebo warehouse walls.
  - Subprocess `gz model` CLI calls caused socket crashes.
- **Evidence File:** `reports/evidence/CLAIM_CHECK.md` created.
- **Parameters Adjusted:**
  - `xy_goal_tolerance: 0.12` (strictly within 0.15 m)
  - `yaw_goal_tolerance: 0.12` (strictly within 10.0° / 0.17 rad)
  - `controller_frequency: 20.0` Hz in main RPP yaml
  - `model_dt: 0.05` in fallback MPPI yaml
