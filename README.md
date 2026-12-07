# Autonomous Warehouse AGV (ROS 2 + Gazebo + Nav2)

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Gazebo Classic 11](https://img.shields.io/badge/Simulator-Gazebo%2011-orange)](https://classic.gazebosim.org/)
[![Nav2](https://img.shields.io/badge/Navigation-Nav2%20(Smac2D%20%2B%20RPP)-0078D7)](https://navigation.ros.org/)
[![C++17 / Qt5](https://img.shields.io/badge/Mission%20Control-C%2B%2B17%20%2F%20Qt5-00599C?logo=cplusplus&logoColor=white)](agv_ws/src/agv_mission_control/)
[![Docker + WSLg](https://img.shields.io/badge/Container-Docker%20%2B%20WSLg-2496ED?logo=docker&logoColor=white)](docker/)
[![Status](https://img.shields.io/badge/Single--AGV-Verified%20Working-16a34a)](#experimental-results)
[![Multi-AGV Fleet](https://img.shields.io/badge/Multi--AGV%20%2B%20AS%2FRS-Under%20Development-eab308)](https://github.com/MaajidJan/autonomous-warehouse-agv-ros2/tree/feature/conveyor-transfer-system)

Autonomous Warehouse Logistics AGV developed for **Robot System Modeling & Control (CEP — BSRIS 7, Fall 2026, Bahria University, Islamabad)**.

> **Branch Status:**
> - **`master` (This Branch):** Complete, verified **Single-AGV** warehouse navigation stack (EKF + AMCL + Nav2 + 360° LiDAR + OpenCV DIP/YOLOv8 fusion + physical Gazebo lift deck + C++17/Qt5 Mission Control + CEP evaluation suite).
> - **`feature/conveyor-transfer-system` (Work in Progress):** Experimental **Multi-AGV Fleet (3 AGVs + Zone-Reservation Traffic Manager) + 8-Stage AS/RS High-Bay Shelf Crane + Motorized Roller Conveyors** — still under active development.

---

## Live Demo Snapshots (Single-AGV System)

| Live 360° LiDAR Radar & Camera Fusion | Autonomous Warehouse Navigation & Evaluation |
| :---: | :---: |
| ![Demo Frame 1](screenshots/demo_frame_1.png) | ![Demo Frame 2](screenshots/demo_frame_2.png) |
| ![Demo Frame 3](screenshots/demo_frame_3.png) | ![Demo Frame 4](screenshots/demo_frame_4.png) |

---

## Quick Start (For New Users)

Everything runs inside Docker with zero host ROS 2 installation required.

### Prerequisites
- **Windows 10/11** with **WSL2** + **Docker Desktop** (or native Ubuntu 22.04 with Docker).
- Git.

### 1. Clone & Auto-Build Container
```powershell
git clone https://github.com/MaajidJan/autonomous-warehouse-agv-ros2.git
cd autonomous-warehouse-agv-ros2
cd docker
docker compose up -d --build
cd ..
```
*(First build automatically downloads the ROS 2 Humble base image, Nav2, Gazebo 11, OpenCV, PyTorch/Ultralytics, and compiles the workspace.)*

### 2. Run the Full Simulation Stack
```powershell
# Gazebo 3D + EKF + AMCL + Nav2 + Perception + Cargo Lift + C++ Mission Control + RViz2
.\scripts_win\run_full_stack.ps1 -rviz
```

### 3. Run the CEP Evaluation & Plotting Suite *(Optional, 2nd Terminal)*
```powershell
.\scripts_win\run_cep_eval.ps1
```

### 4. Stop Everything Cleanly
```powershell
.\scripts_win\stop_all.ps1
```

*(Linux / inside container: run `bash scripts/run_full_stack.sh false true`.)*

---

## Modifying & Rebuilding Packages

Edit any package under `agv_ws/src/`, then rebuild incrementally inside the running container:
```powershell
docker exec -it agv_dev_container bash -c "source /opt/ros/humble/setup.bash && cd /home/agv/agv_ws && colcon build --symlink-install"
```

---

## Architecture, Topics, TF2 Tree, Controllers & Algorithms

See the complete technical reference in **[ARCHITECTURE.md](ARCHITECTURE.md)**, which documents:
- Every ROS 2 node, topic, message type, rate, and publisher/subscriber mapping
- Complete REP-105 TF2 transform tree (`map -> odom -> base_footprint -> base_link -> sensors/actuators`)
- Kinematic equations, EKF sensor fusion, AMCL localization, SmacPlanner2D, Regulated Pure Pursuit controller, and DIP + YOLOv8 + LiDAR azimuth fusion algorithms
- Physical Gazebo ODE lift actuation and contact load-cell sensing

---

## Experimental Results (Single-AGV Verified)

All raw figures and CSV logs are in `reports/evidence/` and documented in `reports/CEP_Autonomous_Warehouse_Navigation_Report.docx`.

| Task | Test / Metric | Measured Result | Evidence |
|---|---|---|---|
| **Task 1** | Straight (`0.40 m/s, 4s`) / Arc (`0.35 m/s, 0.35 rad/s, 5s`) | RMSE `0.3057 m` / `0.6152 m` | `reports/evidence/task1_kinematics.png` |
| **Task 2** | Setting A (`0.35 m/s, LA 0.80 m`) vs. B (`0.65 m/s, LA 0.45 m`) | `17.72 s / 0.181 m / 0.29 m` vs. `27.16 s / 0.061 m / 0.51 m` | `reports/evidence/task2_controller_comparison.png` |
| **Task 3** | L4 4-Corner Closed Square Localization Loop | Pos Err `0.0210 – 0.0609 m`, Yaw `0.12° – 2.00°` | `reports/evidence/l4_alignment_evidence.txt`, `tf_tree.png` |
| **Task 4** | Unmapped `0.6×0.6×0.8 m` Box Spawned at `(2.0, 0.0)` | Replanned & arrived in `18.77 s`, Min LiDAR `0.69 m`, Err `0.198 m` | `reports/evidence/task4_unmapped_obstacle.png` |
| **Task 4** | Physical Gazebo ODE Lift Cycles (`0, 50, 150, 250 kg`) | `80/80` (`100%`) pass, `80.00 mm` stroke, `49.50 kg` measured | `reports/evidence/lift_cycles.txt` |
| **Task 5** | 3-Trial Stress Run (with Task 4 box blocking `(2.0, 0.0)`) | `0/3` pass (`180.33 s / 180.23 s / 18.58 s`) — analyzed in report | `reports/evidence/task5_3trials.csv` |

---

## Known Limitations
- **ROS 2 Version:** Runs ROS 2 Humble + Gazebo 11 in Docker (consistent with Assignments #01 and #02).
- **Multi-AGV Fleet:** Still under active development on branch [`feature/conveyor-transfer-system`](https://github.com/MaajidJan/autonomous-warehouse-agv-ros2/tree/feature/conveyor-transfer-system); `master` is the stable Single-AGV baseline.
- **Corridor Congestion (Task 5):** Leaving the unmapped `0.6 m` box in the central aisle with `0.55 m` inflation and `0` recoveries causes deadlock; reducing inflation to `0.38 m` and enabling `BackUp`/`Spin`/`ClearEntireCostmap` recoveries resolves it.
- **Battery:** Not simulated (`n/a` in Mission Control).
