# Human TODO — Final Verification, Screenshots, Video & Instructor Contact
**Date:** 2026-11-24  
**Priority: URGENT** — Assignment #02 deadline was **23/11/2026**. Contact **Dr. Nadia Sultan** today.

---

## ⚠️ STEP 0 — Contact Dr. Nadia Sultan Today (Missed 23/11 Deadline)

> [!CAUTION]
> The assignment deadline was **23 November 2026** and today is **24 November 2026**. Please email or message **Dr. Nadia Sultan** immediately regarding the late submission of Assignment #02 (*Robot System Modeling & Control*) and attach the updated report and evidence package from `D:\AGV\SUBMISSION`.

---

## STEP 1 — Run the 3-Command Live Interactive Demo (Gazebo + RViz + Mission Control)

Ensure **Docker Desktop** is running. Open **two** PowerShell windows in `D:\AGV`:

### PowerShell Window 1 (Clean Stop & Launch Full Autonomous Stack + RViz + Gazebo GUI):
```powershell
cd D:\AGV
.\scripts_win\stop_all.bat
.\scripts_win\run_full_stack.bat -rviz
```

### PowerShell Window 2 (If Mission Control GUI is not already open or to relaunch standalone):
```powershell
cd D:\AGV
.\scripts_win\run_mission_control.bat
```

*(For standalone Assignment #02 verification with Gazebo + RViz: run `.\scripts_win\run_assignment2.bat -gui -rviz`)*

---

## STEP 2 — Your 10-Minute Human Verification Checklist

1. **Multi-Station Navigation (No Circling):**
   - In **Mission Control**, click **[1] Station 1: Inbound Receiving**, wait for arrival, then click **[3] Station 3: Packaging & Drop**, then click **🏠 RETURN TO STAGING HUB** (Home).
   - Verify the cyan trajectory trail on the 2D Radar is a clean path with **zero circular loops**.
2. **Physical Lift Deck & Cargo Pod Raising in Gazebo (Semi-Automatic Operator-Confirmed):**
   - Click **⏏ RAISE LIFT (LOAD)**.
   - Observe the status badge enter `⏳ AWAITING OPERATOR CONFIRM: LIFT` and the **✅ CONFIRM LIFT** button turn bright green (the lift will **not** move until confirmed).
   - Click **✅ CONFIRM LIFT**.
   - Watch in **Gazebo** and **RViz**: the dark-grey `lift_deck_link` physically rises **80 mm** (`lift_joint: 0.00 -> 0.08 m`), lifting the cargo pod **60 mm** off the warehouse floor by real ODE physical contact (zero `SetModelState` teleportation), and the payload weight (`~50 kg`) appears live from the Gazebo contact load sensor (`/lift_deck/contacts`).
   - Click **⏷ LOWER LIFT (UNLOAD)**, then click **✅ CONFIRM DROP** (bright blue), and watch the deck and pod physically lower back to the floor.
3. **RViz Clean Status Check:**
   - In **RViz2**, confirm:
     - **RobotModel** has a green **Status: Ok** (including `lift_deck_link` transform from `base_link`).
     - **Static Map** and **Global/Local Costmap** render the aligned warehouse walls and inflation zones (`Fixed Frame: map`).
4. **Live Camera Sensor Fusion Feed (DIP + YOLO + 2D LiDAR Azimuth Fusion):**
   - Look at the **CAMERA** panel in Mission Control: verify it displays the live annotated `/perception/annotated_image` stream with DIP/YOLO bounding boxes, fused 2D LiDAR distance (`Lidar: X.XXm`), top telemetry HUD bar, and bottom-right mini polar LiDAR radar.

---

## STEP 3 — Required Screenshots to Capture (`D:\AGV\screenshots\`)

| # | What to Capture | File Name |
|---|---|---|
| **SS-1** | **RViz2:** Clean `RobotModel: Status Ok` (no `lift_deck_link` error) + TF tree (`map -> odom -> base_footprint -> base_link -> lift_deck_link`) + Static Map & Costmap | `screenshots/ss1_rviz_clean_robotmodel_map.png` |
| **SS-2** | **Gazebo + Mission Control Side-by-Side:** `lift_deck_link` and Cargo Pod physically raised **80 mm / 60 mm** off the floor after clicking **✅ CONFIRM LIFT**, showing live Lift Height bar (`80 mm`) and Payload mass (`kg`) | `screenshots/ss2_gazebo_physical_lift_raised.png` |
| **SS-3** | **Mission Control 2D Radar & Camera Fusion:** Clean trajectory path between Station 1, Station 3, and Home (zero circling) + live DIP/LiDAR annotated camera feed | `screenshots/ss3_mission_control_clean_path_fusion.png` |
| **SS-4** | **Mission Control Safety Fault Banner:** Fault state triggered (e.g., Overload `> 250 kg` or Off-Center `> 50 mm`) showing red fault code banner and active `🔄 RESET FAULT` button | `screenshots/ss4_mission_control_fault_interlock.png` |
| **SS-5** | **Terminal:** Output of `python3 /home/agv/AGV/scripts/test_l4_closed_loop.py` and `python3 /home/agv/AGV/scripts/test_s3_physical_lift.py` | `screenshots/ss5_terminal_verification_logs.png` |

---

## STEP 4 — Export Final Report to PDF & Package Submission

```powershell
docker exec agv_dev_container bash -c "pandoc /home/agv/AGV/reports/ASSIGNMENT_02_REPORT.md -o /home/agv/AGV/SUBMISSION/ASSIGNMENT_02_REPORT.pdf"
```
*(Or export `D:\AGV\reports\ASSIGNMENT_02_REPORT.md` and `D:\AGV\reports\FINAL_TRUTH_TABLE.md` to PDF using VS Code Markdown PDF).*
