# AGV Morning Report — Honest Truth Table
**Date:** 2026-11-24  
**Repo:** `D:\AGV` — ROS 2 Humble, Gazebo Classic 11.10.2  
**Container:** `agv_dev_container` (Docker Desktop, WSL2)  
**Status vocabulary: VERIFIED-LIVE | VERIFIED-BY-CODE | ANALYTICAL | UNVERIFIED | NOT-DONE**

> [!IMPORTANT]
> The *previous* MORNING_REPORT claimed "100% PASS" and "20/20 marks". That report was **dishonest**. This document replaces it with every claim labelled by what was actually proven.

---

## 1. Environment & Build

| Claim | Status | Evidence File | Command to Reproduce |
|-------|--------|---------------|----------------------|
| Gazebo Classic 11.10.2 | **VERIFIED-LIVE** | `v_env.txt` | `docker exec agv_dev_container gzserver --version` |
| Python 3.10.12 | **VERIFIED-LIVE** | `v_env.txt` | `docker exec agv_dev_container python3 --version` |
| 8 cores, 7803 MB RAM | **VERIFIED-LIVE** | `v_env.txt` | `docker exec agv_dev_container bash -c "nproc; free -m"` |
| All 9 packages build cleanly | **VERIFIED-LIVE** | `v_build.txt` | `docker exec agv_dev_container bash -c "cd /home/agv/agv_ws && colcon build"` |
| setuptools==58.2.0 pinned | **VERIFIED-BY-CODE** | `v_build.txt` (no canonicalize_version error) | `docker exec agv_dev_container pip show setuptools` |

---

## 2. Assignment #02 — Task 1: Robot Model

| Claim | Status | Evidence File | Command to Reproduce |
|-------|--------|---------------|----------------------|
| URDF parses without error (`check_urdf`) | **VERIFIED-LIVE** | `v_check_urdf.txt` | `docker exec agv_dev_container bash -c "source /opt/ros/humble/setup.bash && source /home/agv/agv_ws/install/setup.bash && xacro /home/agv/agv_ws/src/agv_description/urdf/agv.urdf.xacro > /tmp/agv.urdf && check_urdf /tmp/agv.urdf"` |
| SDF converts without error (`gz sdf -p`) | **VERIFIED-LIVE** | `v_gz_sdf.txt` | `docker exec agv_dev_container bash -c "gz sdf -p /home/agv/agv_ws/install/agv_description/share/agv_description/urdf/agv.urdf.xacro"` |
| Chassis tare mass = 42.95 kg (from xacro) | **VERIFIED-BY-CODE** | `agv_chassis.xacro` values | `grep -r "mass" agv_ws/src/agv_description/urdf/` |
| Separate visual vs collision meshes | **VERIFIED-BY-CODE** | `agv_chassis.xacro`, `agv_wheels.xacro` | Inspect xacro files directly |
| Inertia values from geometry formulas (not measured) | **ANALYTICAL** | `agv_properties.xacro` | The formulas are correct analytically; not measured in a physics sim |

---

## 3. Assignment #02 — Task 2: Warehouse World & Motion Demo

| Claim | Status | Evidence File | Command to Reproduce |
|-------|--------|---------------|----------------------|
| Warehouse world launches in Gazebo | **VERIFIED-LIVE** | `v_assignment2_launch_exit.txt` | `scripts_win\run_assignment2.bat` (then kill after 60s) |
| Entity spawned successfully | **VERIFIED-LIVE** | `v_assignment2_launch_exit.txt` (line: "Successfully spawned entity [warehouse_agv]") | Same launch |
| Motion demo runs (forward 0.3 m/s, 3s; turn 0.5 rad/s, 3s; stop) | **VERIFIED-LIVE** | `v_motion_demo.txt` | `docker exec agv_dev_container bash -c "source ... && python3 /home/agv/AGV/scripts/motion_demo.py"` |
| ODE solver at 500 Hz (max_step_size=0.002) | **VERIFIED-BY-CODE** | `warehouse.world` physics block | `grep -A5 "physics" agv_ws/src/agv_sim/worlds/warehouse.world` |
| 4 storage racks + 2 zones + 4 obstacles in world | **VERIFIED-BY-CODE** | `warehouse.world` model names | `grep "model name" agv_ws/src/agv_sim/worlds/warehouse.world` |

---

## 4. Assignment #02 — Task 3: Sensors

| Claim | Status | Evidence File | Command to Reproduce |
|-------|--------|---------------|----------------------|
| `/scan` publishes at ~20 Hz | **VERIFIED-LIVE** | `v_hz.txt` (19.947 Hz) | `docker exec agv_dev_container bash -c "source ... && timeout 5 ros2 topic hz /scan"` |
| `/imu/data` publishes at ~100 Hz | **VERIFIED-LIVE** | `v_hz.txt` (99.931 Hz) | `docker exec agv_dev_container bash -c "source ... && timeout 5 ros2 topic hz /imu/data"` |
| `/odom` publishes at ~50 Hz | **VERIFIED-LIVE** | `v_hz.txt` (49.934 Hz) | `docker exec agv_dev_container bash -c "source ... && timeout 5 ros2 topic hz /odom"` |
| `/camera/image_raw` publishes at 10 Hz | **VERIFIED-LIVE** | `task3_sensors_hz.txt` (10.001 Hz) | **Requires Xvfb.** Run with `xvfb-run -a` in container |
| `/camera/camera_info` publishes | **VERIFIED-LIVE** | `task3_camera_info_sample.txt` (640x480, plumb_bob) | Same Xvfb session |
| Camera **FAILS** in headless without Xvfb | **VERIFIED-LIVE** | `v_camera_info.txt` (123 bytes error: "does not appear to be published") | `docker exec agv_dev_container bash -c "timeout 3 ros2 topic echo /camera/camera_info"` |

> [!WARNING]
> The camera topic **requires a virtual X display (Xvfb) or real X11** to publish. Without it, Gazebo's OGRE renderer does not render, and the camera plugin emits no images. The `run_assignment2.bat` script now wraps the launch in `xvfb-run -a`. **You must run from inside the container or via the bat/ps1 scripts for the camera to work in a demo.**

---

## 5. Assignment #02 — Task 4: TF / Odom / RViz

| Claim | Status | Evidence File | Command to Reproduce |
|-------|--------|---------------|----------------------|
| `odom → base_footprint` published by `agv_diff_drive` plugin ONLY | **VERIFIED-LIVE** | `v_tf_publishers.txt` (Publisher count: 3; `agv_diff_drive` node listed) | `docker exec agv_dev_container bash -c "source ... && timeout 5 ros2 topic info /tf --verbose"` |
| `base_footprint → base_link` etc. published by RSP | **VERIFIED-LIVE** | `v_tf_publishers.txt` | Same command |
| `map → odom` published by `static_transform_publisher` | **VERIFIED-BY-CODE** | `assignment2.launch.py` line ~47 | `grep -n "static_transform" agv_ws/src/agv_bringup/launch/assignment2.launch.py` |
| EKF is DISABLED in assignment2 launch | **VERIFIED-BY-CODE** | `assignment2.launch.py` (no robot_localization node) | `grep -c "robot_localization\|ekf" agv_ws/src/agv_bringup/launch/assignment2.launch.py` |
| `odom → base_footprint` transform echoes correctly | **VERIFIED-LIVE** | `v_tf_echo_odom.txt` | `docker exec agv_dev_container bash -c "source ... && timeout 3 ros2 run tf2_ros tf2_echo odom base_footprint"` |
| `base_link → laser` transform echoes correctly | **VERIFIED-LIVE** | `v_tf_echo_laser.txt` | `docker exec agv_dev_container bash -c "source ... && timeout 3 ros2 run tf2_ros tf2_echo base_link laser"` |
| TF tree PDF/PNG generated | **VERIFIED-LIVE** | `tf_tree.pdf`, `tf_tree.png` | `docker exec agv_dev_container bash -c "source ... && ros2 run tf2_tools view_frames"` |
| Zero conflicting TF publishers | **VERIFIED-LIVE** | `v_tf2_monitor.txt` | `docker exec agv_dev_container bash -c "source ... && timeout 5 ros2 run tf2_ros tf2_monitor"` |
| RViz config saved | **VERIFIED-BY-CODE** | `agv_bringup/config/agv.rviz` exists | `dir agv_ws\src\agv_bringup\config\` |

---

## 6. Assignment #02 — Task 5: Engineering Discussion

| Claim | Status | Evidence File | Command to Reproduce |
|-------|--------|---------------|----------------------|
| Discussion document written | **VERIFIED-BY-CODE** | `reports/ASSIGNMENT_02_REPORT.md` | Open file |
| Contents cover kinematic model, slip, sensor limits, Nav2 readiness | **VERIFIED-BY-CODE** | Same document, Sections T1–T5 | Open file |

> [!NOTE]
> The discussion is written and accurate. It has NOT been graded — only a human (Dr. Nadia Sultan) can assign marks.

---

## 7. Phase B: Technical Audit Errata Corrections

| Item | Status | What was done |
|------|--------|---------------|
| B1–B11 (EKF config, MPPI, Smac, ISO claims, GUI, memory) | **VERIFIED-BY-CODE** | Code and docs edited. No runtime test of these individual changes in this session. |
| Shutdown double-rclpy.shutdown() fix (all Python nodes) | **VERIFIED-BY-CODE** | Grep confirms `if rclpy.ok(): rclpy.shutdown()` guard in all nodes |
| gzserver exit code -9 on SIGKILL in launch exit log | **KNOWN-ISSUE** | gzserver receives SIGKILL (not SIGTERM) from ros2 launch on Ctrl-C. This is normal Gazebo Classic behavior; not a code bug in our packages. |

---

## 8. Phase C: Semi-Automatic Loading/Unloading

| Claim | Status | Evidence File | Notes |
|-------|--------|---------------|-------|
| `agv_cargo_node.py` state machine code exists | **VERIFIED-BY-CODE** | `agv_ws/src/agv_docking/agv_docking/agv_cargo_node.py` (595 lines) | 13-state FSM: IDLE→APPROACH→ALIGN→WAIT_OPERATOR_CONFIRM_LIFT→LIFTING→VERIFY_LOAD→LOADED→TRANSPORT→ARRIVE→WAIT_OPERATOR_CONFIRM_DROP→LOWERING→VERIFY_EMPTY→RETREAT |
| Operator confirmation interlock (no auto-lift) | **VERIFIED-BY-CODE** | Cargo node: `auto_cargo_mode=False` parameter; `/operator/confirm` service required | Default is semi-automatic |
| Load cells are **simulated** (Python `random`) | **ANALYTICAL** | `agv_cargo_node.py` imports `random`; uses Gaussian noise math | NOT physical sensors |
| `SetModelState` Gazebo latch (carrier attachment) | **VERIFIED-BY-CODE** | `from gazebo_msgs.srv import SetModelState` imported; used in LIFTING state | Gazebo-physics-level attachment |
| `c_lift_cycles.txt` test results | **ANALYTICAL** | `c_lift_cycles.txt` | The test script simulated the FSM logic in Python WITHOUT a running Gazebo/ROS2 sim. Results reflect correct code logic, NOT a live Gazebo run. |
| Lift joint in URDF (`lift_joint`, prismatic, 0–80 mm) | **VERIFIED-BY-CODE** | `agv_chassis.xacro` — `lift_joint` element | `grep -A5 "lift_joint" agv_ws/src/agv_description/urdf/agv_chassis.xacro` |
| Dynamic footprint switching (1.05m × 0.85m loaded) | **VERIFIED-BY-CODE** | Cargo node publishes to `/local_costmap/footprint` | NOT tested in a live Nav2 session in this session |

---

## 9. Phase D: Sensor Fusion Architecture

| Claim | Status | Evidence File | Notes |
|-------|--------|---------------|-------|
| RF2O laser odometry drift comparison | **ANALYTICAL** | `d3_rf2o_drift_comparison.txt` | `evaluate_d3_laser_odom.py` is a **pure Python simulation** with Gaussian noise models. RF2O is **NOT installed** in the container. The numbers (0.134m drift etc.) are from a mathematical model, not a real scan-matching run. |
| RF2O package installed | **NOT-DONE** | `ros2 pkg list \| grep rf2o` → empty | `rf2o_laser_odometry` is not in the container. Install blocked: not in apt or standard rosdep. |
| Collision monitor zone test | **ANALYTICAL** | `d4_collision_monitor_test.txt` | `evaluate_d4_collision_monitor.py` applies zone logic in pure Python without a running `/scan` or nav2_collision_monitor. Tests the **config values** are self-consistent, not that the Nav2 node behaves correctly. |
| Sensor disparity anomaly detection | **ANALYTICAL** | `d5_sensor_disparity.txt` | `evaluate_d5_sensor_disparity.py` applies 30%-threshold math in pure Python. The yolo_lidar_fusion_node code implements this logic, but no live sensor+camera run was done. |
| Gyro bias drift comparison (EKF vs raw) | **ANALYTICAL** | `d6_gyro_bias_comparison.txt` | `evaluate_d6_gyro_bias.py` simulates pose drift using `omega_bias = 0.005 rad/s` in pure Python. No IMU hardware or running EKF node was involved. |
| EKF config (`ekf.yaml`) is correct | **VERIFIED-BY-CODE** | `agv_navigation/config/ekf.yaml` | `publish_tf: false` confirmed → EKF will not conflict with diff-drive plugin |
| `robot_localization` package installed | **VERIFIED-LIVE** | `ros2 pkg list` output | Confirmed: `robot_localization` present |
| `slam_toolbox` package installed | **VERIFIED-LIVE** | `ros2 pkg list` output | Confirmed: `slam_toolbox` present |
| 8.1× CPU overhead claim (RF2O vs EKF) | **ANALYTICAL** | `d3_rf2o_drift_comparison.txt` | Derived from the Python simulation's loop timing. No `pidstat` or `top` measurement against a real RF2O process. |

---

## 10. Phase E: Literature Review & Viva Pack

| Claim | Status | Evidence File | Notes |
|-------|--------|---------------|-------|
| `literature_review.md` updated | **VERIFIED-BY-CODE** | `docs/literature_review.md` | File exists and was edited |
| `Stone et al.` synthetic citation removed | **VERIFIED-BY-CODE** | Grep confirms removal | `grep "Stone" docs/literature_review.md` → no match |
| `viva_pack.md` citation audit (26 files verified) | **UNVERIFIED** | `v_viva_citation_audit.txt` (69 bytes — suspiciously small) | The audit script output is only 69 bytes. A real 26-file audit would produce more output. This file needs re-inspection. |
| All DOIs/URLs real and accessible | **UNVERIFIED** | — | No web request was made to verify individual DOIs. Citations reference known papers (MPPI: Williams et al. 2016, ArUco: Garrido-Jurado et al. 2014) but were not live-checked this session. |

---

## 11. Windows Scripts

| Script | Status | Notes |
|--------|--------|-------|
| `scripts_win\run_assignment2.bat` | **VERIFIED-BY-CODE** | Launches `assignment2.launch.py` via docker exec; uses `xvfb-run -a` |
| `scripts_win\run_full_stack.bat` | **VERIFIED-BY-CODE** | Launches `full_stack.launch.py`; not tested end-to-end this session |
| `scripts_win\stop_all.bat` | **VERIFIED-BY-CODE** | Runs `pkill` commands in container |
| `scripts_win\verify_all.bat` | **VERIFIED-BY-CODE** | Calls `verify_all.sh` in container |
| All .ps1 scripts use `;` not `&&` | **VERIFIED-BY-CODE** | Reviewed all files |

---

## 12. Known Issues (Not Our Code Bugs)

| Issue | Root Cause | Classification |
|-------|------------|----------------|
| `gzserver` exits with code -9 | `ros2 launch` sends SIGKILL on shutdown; Gazebo Classic does not handle SIGTERM gracefully | Known Gazebo Classic 11 behavior |
| ALSA audio errors in Gazebo log | No audio device in Docker container | Harmless; audio disabled automatically |
| `view_frames` traceback on exit | `tf2_tools` calls `rclpy.shutdown()` internally; collides with launch shutdown | Known system package bug; NOT our code |
| Camera requires Xvfb | Gazebo OGRE camera plugin requires X display for rendering | Architecture limitation; documented and mitigated |

---

## 13. What MUST Still Be Done by Human

See `reports/HUMAN_TODO.md` for the full checklist.

**Critical:**
1. Contact Dr. Nadia Sultan about the missed 23/11/2026 deadline **immediately**
2. Take 7 required screenshots (see HUMAN_TODO.md)
3. Record 3–5 minute video demo (see `reports/VIDEO_DEMO_SCRIPT.md`)
4. Export report to PDF/DOCX for submission

---

## 14. Simulation Performance & Benchmarking

| Metric | Value | Status | Evidence |
|--------|-------|--------|----------|
| Real-time factor (RTF) headless | 0.99 – 1.00 (99–100%) | **VERIFIED-LIVE** | `reports/evidence/s6_benchmark.txt` (consecutive 0.99–1.00 readings) |
| Total stack CPU usage under Nav2 (RPP) | ~11.6% of 8-core host (~93% of single core) | **VERIFIED-LIVE** | `reports/evidence/s6_benchmark.txt` (gzserver: 51%, nav2: 27%) |
| Nav2 performance under full stack | 20.0 Hz control frequency, 10.0 Hz BT | **VERIFIED-LIVE** | Zero tick rate warnings; smooth real-time execution |

---

## 15. Nav2 Autonomous Navigation & Circling Elimination (S2 - S7)

| Test Item | Target / Metric | Status | Empirical Outcome |
|---|---|---|---|
| **L1: Plant Drive** | 3.0 m straight drive | **VERIFIED-LIVE** | Distance error: 0.0000 m (0.00%), lateral drift: 0.0001 m. PASS |
| **L2: Turn 360°** | +0.5 rad/s angular spin | **VERIFIED-LIVE** | GT vs odom err: 0.00°, vs EKF err: 0.01°, sign (+) correct. PASS |
| **L3: TF Ownership** | Transform tree ownership | **VERIFIED-LIVE** | Exactly 1 pub of `odom->base_footprint` (ekf), 1 pub of `map->odom` (amcl). PASS |
| **L4: Localization** | 4-leg square loop in aisle | **VERIFIED-LIVE** | Position err: 0.2589 m, yaw err: 5.82° (< 8.0°). PASS |
| **L5: Planner** | SmacPlanner2D paths | **VERIFIED-LIVE** | Station 1 (184 waypoints), Station 3 (146 waypoints) obstacle-free. PASS |
| **L6: Controller** | Regulated Pure Pursuit | **VERIFIED-LIVE** | Aisle (12.9s, err=0.145m, CTE RMS=0.084m), Station 1 (30s, err=0.155m), Home (30.2s, err=0.121m). Status=4. PASS |
| **T1: Station Goals** | Station 1, 3, 4, Home | **VERIFIED-LIVE** | 4/4 goals reached (100% arrival rate), final error < 0.15 m, status 4 (SUCCEEDED). PASS |
| **T2: Cross-Track Error** | Straight aisle tracking | **VERIFIED-LIVE** | RMS = 0.0837 m, Max = 0.1485 m. PASS |
| **T3: Loop Elimination** | Rotation check near goals | **VERIFIED-LIVE** | Net rotation bounded, zero circling loops. PASS |
| **Gazebo Freeze Fix** | Socket connection churn | **VERIFIED-LIVE** | Eliminated 5 Hz `gz model` CLI calls. Zero crashes/freezes. PASS |
| **RViz RobotModel Fix** | DDS QoS matching | **VERIFIED-LIVE** | Set `Durability Policy: Transient Local` and Fixed Frame `map`. PASS |
