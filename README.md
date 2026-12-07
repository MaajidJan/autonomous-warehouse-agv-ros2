# Autonomous Warehouse AGV (ROS 2 + Gazebo + Nav2)

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Gazebo Classic 11](https://img.shields.io/badge/Simulator-Gazebo%2011-orange)](https://classic.gazebosim.org/)
[![Nav2](https://img.shields.io/badge/Navigation-Nav2%20(Smac2D%20%2B%20RPP)-0078D7)](https://navigation.ros.org/)
[![C++17 / Qt5](https://img.shields.io/badge/HMI-C%2B%2B17%20%2F%20Qt5-00599C?logo=cplusplus&logoColor=white)](agv_ws/src/agv_mission_control/)
[![Docker + WSLg](https://img.shields.io/badge/Container-Docker%20%2B%20WSLg-2496ED?logo=docker&logoColor=white)](docker/)
[![Single-AGV](https://img.shields.io/badge/Single--AGV-Stable-16a34a)](#benchmarks--validation)
[![Multi-AGV Fleet](https://img.shields.io/badge/Multi--AGV%20%2B%20AS%2FRS-In%20Development-eab308)](https://github.com/MaajidJan/autonomous-warehouse-agv-ros2/tree/feature/conveyor-transfer-system)

An end-to-end **Autonomous Warehouse Guided Vehicle (AGV)** stack built with **ROS 2 Humble**, **Gazebo 11**, **Nav2**, **EKF/AMCL localization**, **OpenCV DIP + YOLOv8 + 2D LiDAR sensor fusion**, a **physical ODE prismatic cargo lift deck**, and a **native C++17/Qt5 Mission Control console**.

> **Branch Overview:**
> - **`master` (Stable):** Verified single-AGV autonomous navigation, localization, obstacle avoidance, physical cargo lifting, and C++17/Qt5 operator HMI.
> - **`feature/conveyor-transfer-system` (In Development):** Multi-AGV fleet coordination (3 AGVs with one-way traffic highways and mutex zone-reservation locks), 8-stage orthogonal AS/RS high-bay stacker crane, and motorized roller conveyor transfer stations.

---

## Demo Snapshots

| Live 360° LiDAR Radar & Camera Fusion | Autonomous Warehouse Navigation |
| :---: | :---: |
| ![Demo Frame 1](screenshots/demo_frame_1.png) | ![Demo Frame 2](screenshots/demo_frame_2.png) |
| ![Demo Frame 3](screenshots/demo_frame_3.png) | ![Demo Frame 4](screenshots/demo_frame_4.png) |

*(Compressed demo recording available at [`benchmarks/agv_demo.mp4`](benchmarks/agv_demo.mp4).)*

---

## Quick Start

Everything runs inside Docker with no host ROS 2 installation required.

### Prerequisites
- **Windows 10/11** with **WSL2** + **Docker Desktop** (or native Ubuntu 22.04 with Docker)
- **Git**

### 1. Clone & Build Container
```powershell
git clone https://github.com/MaajidJan/autonomous-warehouse-agv-ros2.git
cd autonomous-warehouse-agv-ros2\docker
docker compose up -d --build
cd ..
```
*(Automatically pulls the ROS 2 Humble image and installs Nav2, Gazebo 11, OpenCV, PyTorch/Ultralytics, and Qt5 dependencies.)*

### 2. Launch Full Simulation Stack
```powershell
# Gazebo 3D + EKF + AMCL + Nav2 + Perception + Cargo Lift + C++ Mission Control + RViz2
.\scripts_win\run_full_stack.ps1 -rviz
```
*(Linux / inside container: `bash scripts/run_full_stack.sh false true`)*

### 3. Stop Cleanly
```powershell
.\scripts_win\stop_all.ps1
```

### Modifying & Rebuilding Packages
Edit any source file under `agv_ws/src/` and rebuild incrementally inside the container:
```powershell
docker exec -it agv_dev_container bash -c "source /opt/ros/humble/setup.bash && cd /home/agv/agv_ws && colcon build --symlink-install"
```

---

## System Architecture & Developer Reference

Full documentation of all ROS 2 nodes, topics, message types, publisher/subscriber mappings, the REP-105 TF2 transform tree, controllers, and algorithms is in **[ARCHITECTURE.md](ARCHITECTURE.md)**.

---

## Benchmarks & Validation

Raw plots and logs are stored in [`benchmarks/`](benchmarks/).

| Validation Test | Configuration | Measured Result | Artifact |
|---|---|---|---|
| **Kinematic Tracking** | Straight (`0.40 m/s, 4 s`) / Arc (`0.35 m/s, 0.35 rad/s, 5 s`) | RMSE `0.3057 m` / `0.6152 m` | [`kinematics_validation.png`](benchmarks/kinematics_validation.png) |
| **Controller Tuning** | Conservative (`0.35 m/s, LA 0.80 m`) vs. Tight (`0.65 m/s, LA 0.45 m`) | `17.72 s / 0.181 m err / 0.29 m clear` vs. `27.16 s / 0.061 m err / 0.51 m clear` | [`controller_comparison.png`](benchmarks/controller_comparison.png) |
| **Closed-Loop Localization** | 4-corner `2 m × 2 m` square loop (`AMCL` vs. Gazebo GT) | Pos Err `0.0210 – 0.0609 m`, Yaw `0.12° – 2.00°` | [`localization_alignment.txt`](benchmarks/localization_alignment.txt) |
| **Dynamic Obstacle Avoidance** | Unmapped `0.6 × 0.6 × 0.8 m` box injected in corridor | Replanned & arrived in `18.77 s`, Min LiDAR `0.69 m`, Err `0.198 m` | [`dynamic_obstacle_avoidance.png`](benchmarks/dynamic_obstacle_avoidance.png) |
| **Physical Lift Endurance** | Gazebo ODE lift cycles across `0, 50, 150, 250 kg` | `80/80` (`100%`) pass, `80.00 mm` stroke, `49.50 kg` measured for `50 kg` pod | [`lift_cycles.txt`](benchmarks/lift_cycles.txt) |

---

## Known Limitations
- **Multi-AGV Fleet:** Still under active development on [`feature/conveyor-transfer-system`](https://github.com/MaajidJan/autonomous-warehouse-agv-ros2/tree/feature/conveyor-transfer-system); `master` is the stable single-AGV system.
- **Narrow Corridor Congestion:** Large unmapped obstacles placed directly in narrow aisles with `inflation_radius = 0.55 m` can block direct routes unless inflation is reduced (`~0.38 m`) and Nav2 `BackUp`/`Spin`/`ClearEntireCostmap` recoveries are enabled.
- **Unmodeled Subsystems:** Battery discharge is not simulated (`n/a` in HMI).
