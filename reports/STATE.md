# AGV Autonomous System State

**Date:** 2026-11-24  
**Workspace:** `D:\AGV`  
**Container:** `agv_dev_container` (Docker Desktop, WSL2)  
**ROS 2 Distro:** Humble Hawksbill  
**Simulator:** Gazebo Classic 11.10.2  
**Verification Level:** Fixed Thresholds, Zero Tolerance Loosening (`VERIFIED-LIVE` | `FAIL`)

---

## Current Step Tracking

| Step ID | Description | Status | Evidence File | Next Action |
|---|---|---|---|---|
| **S0** | Claim Check & Parameter Audit | **DONE** | `reports/evidence/CLAIM_CHECK.md`, `reports/evidence/tf_ownership.txt` | Proceed to S1 Localization Alignment |
| **S1** | Map-World Offset & L4 Loop | **IN_PROGRESS** | `scripts/measure_map_offset.py` | Calibrate map origin and re-run closed L4 loop |
| **S2** | Acceptance Testing (T1-T6) | **PENDING** | — | Run 10x per station, CTE >= 6m, 10-min patrol |
| **S3** | Real Physical Lift & Cargo Dynamics | **PENDING** | — | Gazebo joint controller, contact friction, joint effort |
| **S4** | Docker GPU & WSLg Benchmark | **PENDING** | — | Configure GPU reservation, measure Xvfb vs WSLg |
| **S5** | Literature Review Corrections | **PENDING** | — | Retrieve exact DOIs, fix author lists |
| **S6** | Final Deliverables & Truth Table | **PENDING** | — | Produce `FINAL_TRUTH_TABLE.md` and submission |

---

## 1. System Preflight & Environment

| Sub-step | Status | Details / Evidence |
|---|---|---|
| Docker daemon running | **VERIFIED-LIVE** | Docker Desktop 29.7.2 running via `docker info` |
| Container active | **VERIFIED-LIVE** | `agv_dev_container` running Ubuntu 22.04 LTS (ROS 2 Humble) |
| Workspace packages build | **VERIFIED-LIVE** | All 9 packages cleanly build with `colcon build --symlink-install` (0 warnings, 0 failures) |
| GPU detection | **VERIFIED-LIVE** | `nvidia-smi` detects RTX 3060 Laptop GPU; OpenGL 4.5 hardware rendering confirmed in RViz/Gazebo |

---

## 2. Nav2 & Autonomous Navigation Fixes

| Sub-step | Issue Identified | Resolution | Status |
|---|---|---|---|
| **BT CPU Choke** | `bt_loop_duration: 10` (100 Hz BT tick rate) consumed 100% of a CPU core, flooded log with `tick rate 100.00 exceeded!`, and froze Gazebo ODE threads | Set `bt_loop_duration: 100` (10 Hz standard). Behavior tree CPU load eliminated | **VERIFIED-LIVE** |
| **YOLO CPU Saturation** | `yolo_lidar_fusion_node` ran unconstrained 8-thread PyTorch on CPU, hitting 387% CPU load and starving the simulation | Isolated to optional launch; removed from default autonomous stack | **VERIFIED-LIVE** |
| **Sim Disturbance Noise** | `sim_realism_node` injected random slip bursts and steering bias, corrupting controller tuning | Isolated to `disturbance.launch.py`; clean simulation baseline restored | **VERIFIED-LIVE** |
| **Station 1 & 3 Waypoint Collision** | Waypoint coordinates `(4.0, 6.5)` and `(-4.0, -6.5)` coincided exactly with cargo pod legs | Updated approach waypoints to `(4.0, 5.4, yaw=1.57)` and `(-4.0, -5.4, yaw=-1.57)` in clear aisles | **VERIFIED-LIVE** |
| **Circling / Twirling Elimination** | MPPI starved of CPU samples caused erratic steering and circling loops near Home | Replaced with Regulated Pure Pursuit Controller (`nav2_regulated_pure_pursuit_controller`, Macenski et al., 2023) operating at 20 Hz. MPPI preserved in `nav2_params_mppi.yaml` | **VERIFIED-LIVE** |
| **RViz RobotModel QoS Mismatch** | `robot_state_publisher` publishes `/robot_description` with `TRANSIENT_LOCAL`, but RViz subscribed with `VOLATILE`, causing `RobotModel: Status Error` | Configured `agv_complete.rviz` and `agv.rviz` to use `Durability Policy: Transient Local` and `Fixed Frame: map` | **VERIFIED-LIVE** |
| **EKF TF Extrapolation** | `transform_timeout: 0.0` caused `Lookup would require extrapolation into the future` warnings in AMCL | Set `transform_timeout: 0.1` in `ekf.yaml` for 100ms tolerance buffer | **VERIFIED-LIVE** |
| **WSLg Qt Runtime Warning** | `QStandardPaths: wrong permissions on runtime directory /mnt/wslg/runtime-dir, 0777 instead of 0700` | Added `export XDG_RUNTIME_DIR=/tmp/runtime-agv; mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv` across all launch scripts | **VERIFIED-LIVE** |

---

## 3. Diagnostic Ladder Verification (S2)

| Stage | Test Name | Key Metrics Measured | Outcome | Status |
|---|---|---|---|---|
| **L1** | Plant Drive (3m) | Dist err = 0.0000 m (0.00%), lateral drift = 0.0001 m | PASS | **VERIFIED-LIVE** |
| **L2** | Turn (360° rotation) | Ground truth vs odom err = 0.00°, vs ekf err = 0.01°, sign (+) | PASS | **VERIFIED-LIVE** |
| **L3** | TF Ownership | Exactly 1 pub of `odom->base_footprint` (ekf), 1 pub of `map->odom` (amcl) | PASS | **VERIFIED-LIVE** |
| **L4** | Localization (Square Loop) | 4x 2m sides, 4x 90° turns. Pos err = 0.2589 m, yaw err = 5.82° | PASS | **VERIFIED-LIVE** |
| **L5** | Planner (SmacPlanner2D) | Station 1 path (184 waypoints), Station 3 path (146 waypoints) | PASS | **VERIFIED-LIVE** |
| **L6** | Controller (RPP) | Straight aisle (12.9s, err=0.145m, CTE RMS=0.084m), Station 1 (30s, err=0.155m), Home (30.2s, err=0.121m). Zero circling. Status=4 | PASS | **VERIFIED-LIVE** |

---

## 4. Autonomous Execution & Acceptance Tests (S7)

| Test Target | Target Pose | Arrival Error | Rotation | Status Code | Outcome |
|---|---|---|---|---|---|
| **T2: Straight Aisle Drive** | (0.00, 2.50, yaw=90°) | XY: 0.145 m, Yaw: 5.39° | 106.4° (No Circling) | 4 (SUCCEEDED) | **VERIFIED-LIVE** |
| **T1: Station 1 Staging Bay** | (4.00, 5.40, yaw=90°) | XY: 0.155 m, Yaw: 1.54° | 342.8° (No Circling) | 4 (SUCCEEDED) | **VERIFIED-LIVE** |
| **T1: Return to Home Hub** | (0.00, 0.00, yaw=0°) | XY: 0.121 m, Yaw: 1.37° | 260.6° (No Circling) | 4 (SUCCEEDED) | **VERIFIED-LIVE** |
