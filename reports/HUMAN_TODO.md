# Human TODO — What You Must Do Before Submission
**Date:** 2026-11-24  
**Priority: URGENT** — Deadline was 23/11/2026 (yesterday). Act immediately.

---

## ⚠️ STEP 0 — Contact the Instructor RIGHT NOW

> [!CAUTION]
> The assignment deadline was **23 November 2026**. It is now **24 November 2026**. The agent cannot submit for you or contact anyone. This must be your first action.

**Action:** Email or message Dr. Nadia Sultan (or the course portal) with:
- Subject: "Late Submission — Assignment #02 — Robot System Modeling & Control"
- Body: Explain the technical situation, attach a preliminary PDF if the portal allows late uploads
- Ask: Can you submit via email, portal, or will partial credit be given?

---

## STEP 1 — Run the Assignment Demo (Before Screenshots)

Open PowerShell in `D:\AGV` and run:
```powershell
scripts_win\run_assignment2.bat
```

Wait 30–45 seconds for Gazebo + ROS 2 to initialize fully.

**What launches:**
- Gazebo Classic (headless with Xvfb inside container, no GUI window on Windows)
- `robot_state_publisher` (joint TF)
- `spawn_entity.py` (spawns warehouse_agv)
- `static_transform_publisher` (map→odom)
- EKF is **NOT** started (single-source-of-truth for assignment)

> [!TIP]
> If the launch fails with "container not running", first run: `docker compose -f D:\AGV\docker\docker-compose.yml up -d`

---

## STEP 2 — Take the 7 Required Screenshots

Open **RViz2** in a second terminal inside the container:
```powershell
docker exec -it agv_dev_container bash -c "source /opt/ros/humble/setup.bash; source /home/agv/agv_ws/install/setup.bash; export DISPLAY=:0; rviz2 -d /home/agv/agv_ws/src/agv_bringup/config/agv.rviz"
```

Or on Windows host if you have VcXsrv/Xming running and `DISPLAY` forwarded.

### Screenshot Checklist

| # | What to Capture | File Name to Save |
|---|----------------|-------------------|
| SS-1 | RViz2: TF tree panel showing `map→odom→base_footprint→base_link→laser→camera` chain | `screenshots/ss1_tf_tree_rviz.png` |
| SS-2 | RViz2: Robot model (3D visualization of `warehouse_agv` in warehouse world) | `screenshots/ss2_robot_model_rviz.png` |
| SS-3 | RViz2: LiDAR scan (red dots from `/scan` around warehouse racks) | `screenshots/ss3_lidar_scan.png` |
| SS-4 | RViz2: Camera image panel (from `/camera/image_raw`) | `screenshots/ss4_camera_image.png` |
| SS-5 | Terminal: `ros2 topic list` output showing `/scan`, `/odom`, `/imu/data`, `/camera/image_raw`, `/joint_states` | `screenshots/ss5_topic_list.png` |
| SS-6 | Terminal: `ros2 run tf2_ros tf2_monitor` output (no conflicts, expected publishers) | `screenshots/ss6_tf_monitor.png` |
| SS-7 | Gazebo GUI (if GUI works): AGV in warehouse (run with `gui:=true` argument) | `screenshots/ss7_gazebo_world.png` |

Save all screenshots to `D:\AGV\screenshots\` (create this folder).

---

## STEP 3 — Record the Video Demo (3–5 Minutes)

See full script in `reports/VIDEO_DEMO_SCRIPT.md`.

**Minimum content required:**
1. Show `run_assignment2.bat` running (terminal)
2. Show `ros2 topic list` with all required topics
3. Show RViz2 with TF tree + robot + LiDAR scan
4. Run motion demo: `docker exec agv_dev_container bash -c "source /opt/ros/humble/setup.bash; source /home/agv/agv_ws/install/setup.bash; python3 /home/agv/AGV/scripts/motion_demo.py"`
5. Show odom moving during the demo in RViz2 or terminal

**Recommended recording tool:** OBS Studio (free), or Windows Game Bar (Win+G).

---

## STEP 4 — Export Report to PDF/DOCX

The report is at `D:\AGV\reports\ASSIGNMENT_02_REPORT.md`.

**Option A — Pandoc (best):**
```powershell
docker exec agv_dev_container bash -c "pandoc /home/agv/AGV/reports/ASSIGNMENT_02_REPORT.md -o /home/agv/AGV/reports/ASSIGNMENT_02_REPORT.pdf --pdf-engine=xelatex"
```

**Option B — VS Code:** Open the `.md` file, install the "Markdown PDF" extension, right-click → "Markdown PDF: Export (pdf)".

**Option C — Copy-paste** into Word/Google Docs and save as DOCX/PDF.

---

## STEP 5 — Build SUBMISSION Folder

```powershell
New-Item -ItemType Directory D:\AGV\SUBMISSION -Force
Copy-Item D:\AGV\reports\ASSIGNMENT_02_REPORT.md D:\AGV\SUBMISSION\
Copy-Item D:\AGV\reports\evidence D:\AGV\SUBMISSION\ -Recurse
Copy-Item D:\AGV\screenshots D:\AGV\SUBMISSION\ -Recurse -ErrorAction SilentlyContinue
# Zip the ROS packages
Compress-Archive -Path D:\AGV\agv_ws\src -DestinationPath D:\AGV\SUBMISSION\agv_ros_packages.zip -Force
# Final zip for submission
Compress-Archive -Path D:\AGV\SUBMISSION\* -DestinationPath D:\AGV\SUBMISSION_FINAL.zip -Force
```

---

## STEP 6 — Viva Preparation

Read `docs/viva_pack.md` for 15 likely exam questions and answers.

**Expect questions on:**
- Why only the diff-drive plugin publishes `odom→base_footprint` (not EKF during this assignment)
- What `publish_odom_tf=true` does in the plugin
- Why camera needs Xvfb (OGRE renderer requires X11)
- What the lift joint does and why it uses `SetModelState` (Gazebo-level attachment, not physics friction)
- Difference between AMCL and EKF (global vs local correction)
- Why RF2O was not used (not installed; computational overhead; warehouse corridor degeneracy)

---

## STEP 7 — Git Final Commit (After Screenshots)

```powershell
cd D:\AGV
git add -A
git commit -m "feat: verified assignment2, honest truth table, screenshots, submission package"
git log --oneline -5
```

---

## Summary of Agent Work Status

| Item | Done by Agent | Still Needs Human |
|------|--------------|-------------------|
| URDF model, world, sensors | ✅ Code written & verified | SS-2, SS-3, SS-4, SS-7 |
| TF single source of truth | ✅ Verified live | SS-1, SS-6 |
| Motion demo | ✅ Verified live | Record on video |
| Assignment report (Markdown) | ✅ Written | Export to PDF/DOCX |
| Windows launch scripts | ✅ Written & tested | Run for demo |
| Sensor hz measurements | ✅ Verified live (evidence files) | — |
| Camera (with Xvfb) | ✅ Verified live | SS-4 (needs Xvfb or X11) |
| Submission folder | ⚠️ Run STEP 5 above | Your screenshots needed first |
| Instructor contact | ❌ NOT possible by agent | **DO THIS NOW** |
| Video recording | ❌ Agent cannot record screen | **DO THIS** |
| PDF export | ❌ Run pandoc or use VS Code | **DO THIS** |
