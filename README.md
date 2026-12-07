# Autonomous Warehouse Navigation AGV (ROS 2 + Gazebo + Nav2)

Repository for the Complex Engineering Problem (CEP) in **Robot System Modeling & Control** (BSRIS 7, Fall 2026 — Bahria University, Islamabad).

The project extends the differential-drive warehouse AGV from Assignments #01 and #02 with EKF sensor fusion, AMCL localization against a saved warehouse occupancy grid, Nav2 path planning/control, unmapped obstacle avoidance, a physical prismatic lift deck, and a Qt5/C++ operator console.

---

## Repository Structure

```
AGV/
├── agv_ws/src/
│   ├── agv_description/      # Differential-drive URDF/Xacro (r=0.08m, L=0.52m, LiDAR, IMU, camera, lift deck)
│   ├── agv_sim/              # 20m x 20m Gazebo warehouse world, cargo pods, and simulation launch files
│   ├── agv_navigation/       # Saved map (warehouse_map.yaml), EKF (ekf.yaml), and Nav2 (nav2_params.yaml)
│   ├── agv_perception/       # OpenCV DIP + YOLOv8 + 2D LiDAR azimuth fusion and RViz laser ray markers
│   ├── agv_docking/          # Physical Gazebo lift controller (/apply_joint_effort + contact load cell) & ArUco docking
│   ├── agv_mission_control/  # Native C++17/Qt5 Mission Control UI (TF2-aligned 360-deg LiDAR radar, teleop, dispatch)
│   ├── agv_bringup/          # Top-level launch files (assignment2.launch.py, full_stack.launch.py) & RViz configs
│   └── agv_msgs/             # Custom message definitions
├── docker/                   # Dockerfile, docker-compose.yml, entrypoint.sh (ROS 2 Humble + Gazebo 11 + WSLg)
├── scripts/                  # In-container scripts (run_full_stack.sh, run_assignment2.sh, cep_evaluator.py)
├── scripts_win/              # Windows PowerShell launchers (run_full_stack.ps1, run_cep_eval.ps1, stop_all.ps1)
├── reports/                  # CEP Word report (.docx) and raw experimental evidence (plots, CSVs, TF tree)
└── screenshots/              # Captured evaluation and UI screenshots
```

---

## How to Run (Windows + Docker Desktop / WSLg)

1. Start **Docker Desktop** and open PowerShell in the repo root:
   ```powershell
   cd D:\AGV
   .\scripts_win\run_full_stack.ps1 -rviz
   ```
   This starts `agv_dev_container`, Gazebo 3D, EKF, Nav2 (AMCL + SmacPlanner2D + Regulated Pure Pursuit), Perception, Cargo Lift, RViz2, and the C++ Mission Control window.

2. *(Optional)* In a second PowerShell terminal, run the CEP evaluation and plotting suite (Tasks 1, 2, 4, and 5):
   ```powershell
   cd D:\AGV
   .\scripts_win\run_cep_eval.ps1
   ```

3. Stop all simulation and ROS 2 processes cleanly:
   ```powershell
   .\scripts_win\stop_all.ps1
   ```

To run only the minimal Assignment #02 baseline (Gazebo + URDF + sensors + diff-drive odometry without Nav2):
```powershell
.\scripts_win\run_assignment2.ps1 -gui -rviz
```

---

## Experimental Results (Ground Truth & Evidence)

All plots, logs, and CSV files are stored in `reports/evidence/`.

| Task | Test / Metric | Measured Result | Evidence File |
|---|---|---|---|
| **Task 1 (Kinematics)** | Straight (`v=0.40 m/s, 4s`) | RMSE `0.3057 m`, Final Err `0.5352 m` | `reports/evidence/task1_kinematics.png` |
| **Task 1 (Kinematics)** | Circular Arc (`v=0.35 m/s, w=0.35 rad/s, 5s`) | RMSE `0.6152 m`, Final Err `1.1755 m` | `reports/evidence/task1_kinematics.png` |
| **Task 2 (Control)** | Setting A (`0.35 m/s`, lookahead `0.80 m`) | Time `17.72 s`, Final Err `0.181 m`, Min Clearance `0.29 m` | `reports/evidence/task2_controller_comparison.png` |
| **Task 2 (Control)** | Setting B (`0.65 m/s`, lookahead `0.45 m`) | Time `27.16 s`, Final Err `0.061 m`, Min Clearance `0.51 m` | `reports/evidence/task2_controller_comparison.png` |
| **Task 3 (Map & AMCL)** | 4-corner closed square loop (`L4`) | Pos Err `0.0210 – 0.0609 m`, Yaw Err `0.12° – 2.00°` | `reports/evidence/l4_alignment_evidence.txt`, `tf_tree.png` |
| **Task 4 (Unmapped Box)** | `0.6 × 0.6 × 0.8 m` box spawned at `(2.0, 0.0)` | Replanned & reached `(4.0, 0.0)` in `18.77 s`, Min LiDAR `0.69 m`, Final Err `0.198 m` | `reports/evidence/task4_unmapped_obstacle.png` |
| **Task 4 (Physical Lift)** | Gazebo ODE lift cycles (`0, 50, 150, 250 kg`) | `80/80` (`100%`) pass, mean stroke `80.00 mm`, load-cell reading `49.50 kg` for `50 kg` pod | `reports/evidence/lift_cycles.txt` |
| **Task 5 (3-Trial Stress)** | 3 trials run while Task 4 box remained at `(2.0, 0.0)` | `0/3` pass (`180.33 s`, `180.23 s`, `18.58 s`; `0` recoveries) — documented in failure analysis | `reports/evidence/task5_3trials.csv` |

---

## Known Limitations & Simulation Notes

- **ROS 2 Distribution:** The containerized simulation runs **ROS 2 Humble** with **Gazebo 11** (`warehouse_agv:humble`) rather than ROS 2 Jazzy, matching the existing Docker image built for Assignments #01 and #02.
- **Open-Loop Kinematic Error:** In Task 1, Gazebo's `2.5 rad/s²` wheel acceleration limit, `30 kg` chassis inertia, and passive caster scrub introduce lag and under-steering relative to ideal no-slip kinematics.
- **Corridor Congestion Deadlock (Task 5):** When the `0.60 m` unmapped obstacle from Task 4 is left in the central transfer lane (`(2.0, 0.0)`) with `inflation_radius = 0.55 m` and `0` recovery behaviors triggered before the `90 s/leg` timeout, multi-station trials stall. Reducing inflation radius to `0.38 m` and enabling Nav2 `ClearEntireCostmap` + `BackUp` + `Spin` recoveries resolves this limitation.
- **Unmodeled Subsystems:** Battery discharge is not simulated (labeled `n/a (not simulated)` in Mission Control).
- **Demonstration Video:** Due to host RAM constraints while running Gazebo 3D, Nav2, RViz2, and Mission Control simultaneously in WSL2/Docker, the demonstration video was recorded externally via phone camera.
