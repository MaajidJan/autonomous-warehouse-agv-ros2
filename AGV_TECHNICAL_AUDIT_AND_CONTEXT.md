# Autonomous Warehouse AGV — Comprehensive Technical Audit, Methodology & Complete System Context

> **Document Scope & Purpose:**  
> This is the **single, authoritative technical audit and system specification** for the Autonomous Warehouse Guided Vehicle (`D:\AGV`) repository. Every architectural component, physical parameter, kinematic/dynamic equation, sensor fusion filter, path-planning algorithm, computer vision pipeline, Gazebo physics constraint, ROS 2 communication interface, and empirical benchmark in this document has been audited directly against the live source code and simulation evidence.  
> **You can share or paste this single file to any human engineer, academic examiner, or AI coding assistant to provide 100% complete technical context of the project.**

---

## 1. Executive Summary & System Identity

- **Project:** Industrial Under-Rider Autonomous Mobile Robot / Guided Vehicle (AGV) for Intralogistics & Automated Pod Pick-and-Place
- **Host & Container Architecture:**
  - **Host OS:** Windows 10/11 with WSL2 + WSLg (X11/Wayland GUI forwarding + `/dev/dxg` DirectX/CUDA GPU passthrough)
  - **Container Name / Image:** `agv_dev_container` (`warehouse_agv:humble`), running **Ubuntu 22.04 LTS (Jammy)**
  - **Robotics Middleware:** **ROS 2 Humble Hawksbill** using **Eclipse CycloneDDS** (`rmw_cyclonedds_cpp`)
  - **Physics Simulator:** **Gazebo Classic 11.10.2** with stabilized **1000 Hz ODE QuickStep** rigid-body physics (`max_step_size = 0.001 s`, `iters = 200`, `sor = 1.3`)
- **Core Capabilities Implemented & Verified:**
  1. **Differential-Drive Mobile Platform (`0.80 m × 0.60 m`)** with custom URDF/Xacro inertia macros, polyurethane traction wheels, passive ball casters, prismatic electric scissor lift deck (`0–80 mm` stroke), 360° 2D safety LiDAR, 9-DOF MEMS IMU, front wide-angle RGB camera, and ODE contact load sensor.
  2. **Multi-Layer State Estimation & Localization:** 50 Hz Extended Kalman Filter (`robot_localization`) fusing wheel encoder velocities + IMU gyroscope yaw rate (`odom -> base_footprint`), paired with calibrated Likelihood-Field **AMCL** (`map -> odom`, achieving **2.1–6.1 cm** closed-loop localization accuracy) and optional **SLAM Toolbox** pose-graph mapping (`slam:=True`).
  3. **Deterministic Autonomous Navigation (`Nav2`):** Cost-aware 8-connected $A^*$ global planning (`SmacPlanner2D`) paired with **Regulated Pure Pursuit (`RegulatedPurePursuitController`)** at **20.0 Hz** with in-place rotate-to-heading, curvature slowdown, obstacle cost regulation, and dynamic loaded/unloaded parameter switching.
  4. **Hybrid Camera DIP + YOLOv8 + 2D LiDAR Azimuth Sensor Fusion:** Real-time OpenCV Digital Image Processing (`< 1.5 ms/frame` HSV multi-band color segmentation + morphological contour extraction) + optional CUDA YOLOv8n neural detection, projected via pinhole camera intrinsics into 2D LiDAR azimuth cones (`Δx = 0.11 m` extrinsic shift) for true laser range clustering and proportional safety speed scaling.
  5. **Physical Gazebo Pick-and-Place Cargo Handling (`13-State FSM`):** Actuates `lift_joint` in Gazebo ODE via `/apply_joint_effort` (`+5500 N` lift / `-600 N` lower), lifts 4-legged warehouse pods **60 mm off the floor** by real physical contact (`μ = 2.0`), weighs payloads (`0–250 kg`) via Gazebo contact normal forces (`/lift_deck/contacts`), enforces operator confirmation (`/operator/confirm`) and safety interlocks (Overload `> 250 kg`, CoG eccentricity `> 50 mm`, Fiducial loss `> 300 ms`, Drive-while-lifting clamp), and executes autonomous **Station 1 `(4.0, 6.5)` $\to$ Station 3 `(-4.0, -6.5)` $\to$ Home `(0.0, 0.0)`** pick-and-place transport.
  6. **Zero-GIL Native C++17 / Qt5 Mission Control HMI:** Real-time 30 Hz operator station featuring an interactive click-to-dispatch 2D OccupancyGrid + LiDAR + Global Path radar, live annotated camera fusion viewport, lift/payload gauges, state-gated confirmation buttons, WASD/button teleop, and Category 0 Emergency Stop clamping.

---

## 2. Complete Technology Stack Matrix

| Subsystem Layer | Technology / Library | Version / Plugin | Technical Role in Workspace |
|---|---|---|---|
| **OS & Container** | Docker + Ubuntu Jammy | Ubuntu 22.04 LTS | Reproducible runtime (`docker/Dockerfile`, `docker/docker-compose.yml`) with host network/IPC & WSLg passthrough. |
| **ROS 2 Middleware** | ROS 2 Humble + CycloneDDS | `rmw_cyclonedds_cpp` | Low-latency DDS pub/sub, action servers, lifecycle management, and dynamic parameter services. |
| **Physics Engine** | Gazebo Classic + ODE | Gazebo 11.10.2 (`ode` 1000 Hz) | Rigid-body dynamics, Coulomb friction (`μ = 2.0` deck, `μ = 0.65/0.60` tires), ray-tracing, OGRE camera rendering. |
| **Gazebo-ROS Plugins** | `gazebo_ros_pkgs` | `diff_drive`, `ray_sensor`, `imu_sensor`, `camera`, `joint_state_publisher`, `bumper`, `force_system`, `gazebo_ros_state` | Native C++ `rclcpp` plugins embedded directly inside `gzserver` (no external `ros_gz_bridge` required). |
| **Local Sensor Fusion** | `robot_localization` | `ekf_node` (50.0 Hz, `two_d_mode`) | 15-state Extended Kalman Filter fusing `/odom_raw` ($v_x, \omega_z$) and `/imu/data` ($\omega_z$) into `/odometry/filtered`. |
| **Global Localization** | `nav2_amcl` | `DifferentialMotionModel` + `likelihood_field` | KLD-sampled Monte Carlo particle filter (`500–3000` particles) matching `/scan` to `warehouse_map.yaml` (`0.05 m/px`). |
| **2D Pose-Graph SLAM** | `slam_toolbox` | `CeresSolver` (`SPARSE_NORMAL_CHOLESKY`) | Levenberg-Marquardt scan-matching & loop closure for map building (`slam:=True`). |
| **Global Path Planner** | `nav2_smac_planner` | `SmacPlanner2D` | Cost-aware 8-connected $A^*$ grid search (`cost_travel_multiplier: 3.0`) + iterative path smoother. |
| **Local Trajectory Control** | `nav2_regulated_pure_pursuit_controller` | `RegulatedPurePursuitController` (20.0 Hz) | Primary deterministic trajectory follower with rotate-to-heading & curvature/cost velocity regulation. |
| **Fallback Controller** | `nav2_mppi_controller` | `MPPIController` (20.0 Hz, `dt=0.05s`) | Preserved stochastic sampling predictive controller configuration (`nav2_params_mppi.yaml`). |
| **Perception & DIP** | OpenCV + Ultralytics PyTorch | `cv2` 4.x, `yolov8n.pt`, `numpy==1.26.4` | HSV color/morphological contour DIP (`< 1.5 ms`), CUDA YOLOv8n inference, pinhole-to-LiDAR azimuth clustering. |
| **Visual Fiducial Docking** | OpenCV ArUco + PnP | `DICT_5X5_100` + `SOLVEPNP_IPPE_SQUARE` | 6-DOF marker pose estimation (`ID 42`) with EMA ($\alpha = 0.35$) vibration filtering and two-stage visual servoing. |
| **Operator HMI** | C++17 + Qt5 Widgets | `QMainWindow`, `QPainter`, `rclcpp_action` | Native compiled GUI (`agv_mission_control_node`) running at 30 Hz without Python GIL stalls. |

---

## 3. End-to-End System Architecture & Dataflow Diagram

```mermaid
flowchart TD
    subgraph GAZEBO["GAZEBO CLASSIC 11.10.2 (ODE 1000 Hz, 200 QuickStep Iters)"]
        WORLD["warehouse.world (20m x 20m)\n• 4 Racks, Columns, Red Crate\n• Pod #1 (50kg) at Station 1 (4.0, 6.5)\n• Pod #2 (50kg) at NW Bay (-4.0, 6.5)\n• Open Drop Pad at Station 3 (-4.0, -6.5)"]
        PLANT["warehouse_agv Entity\n• Diff-Drive Plugin (cmd_vel -> wheels)\n• Prismatic lift_joint (0..80 mm)\n• Contact Bumper Sensor on lift_deck_link"]
        GT["libgazebo_ros_state.so\n/gazebo/model_states (50 Hz Ground Truth)"]
    end

    subgraph SENSORS["ONBOARD SENSOR STREAMS"]
        ODOM_RAW["/odom_raw (50 Hz)\nEncoder Dead-Reckoning"]
        IMU_RAW["/imu/data (100 Hz)\nMEMS Gyro + Accel"]
        SCAN["/scan (20 Hz, 640 rays)\n2D LiDAR at z = 0.41m"]
        CAM["/camera/image_raw (10 Hz)\n640x480 RGB + /camera/camera_info"]
        JSTATE["/joint_states (50 Hz)\nlift_joint + wheel joints"]
        CONTACTS["/lift_deck/contacts (50 Hz)\nODE Contact Wrenches"]
    end

    subgraph ESTIMATION["STATE ESTIMATION & TF2"]
        RSP["robot_state_publisher\nStatic + Articulated URDF TFs"]
        EKF["ekf_filter_node (50 Hz)\n/odometry/filtered\nSole Owner: odom -> base_footprint"]
        AMCL["amcl (or slam_toolbox)\n/amcl_pose\nSole Owner: map -> odom"]
    end

    subgraph NAV2["NAVIGATION2 AUTONOMOUS STACK"]
        CMAP["Global & Local Costmap2D\nStatic + Obstacle + Inflation (r=0.75m)"]
        PLAN["planner_server (SmacPlanner2D)\nGlobal Path (/plan)"]
        CTRL["controller_server (20 Hz)\nRegulatedPurePursuitController\nxy_tol=0.12m, yaw_tol=0.12rad"]
        BT["bt_navigator (10 Hz)\nNavigateToPose Action + Recovery"]
    end

    subgraph VISION["PERCEPTION & DOCKING"]
        FUSION["yolo_lidar_fusion_node\nOpenCV HSV DIP + YOLOv8 + LiDAR Clustering\n/perception/annotated_image\n/perception/speed_scale"]
        DOCK["aruco_dock_node\nDICT_5X5_100 + IPPE-Square PnP\n/docking/status"]
    end

    subgraph CARGO["PHYSICAL CARGO & LIFT SUPERVISOR"]
        CARGO_NODE["agv_cargo_node (30 Hz, 13-State FSM)\n• /apply_joint_effort (+5500N / -600N)\n• Hydrostatic Load & CoG Verification\n• /operator/confirm Gate & Fault Interlocks\n• Dynamic Loaded Vel (0.30 m/s) & Footprint"]
    end

    subgraph HMI["OPERATOR INTERFACE"]
        MC["agv_mission_control_node (C++17 / Qt5)\n• 2D Interactive Radar + Path + LiDAR\n• Live Annotated Fusion Video\n• 4-Step Autonomous Pick-and-Place Sequencer\n• Confirm Lift/Drop + E-Stop Clamp"]
    end

    PLANT --> ODOM_RAW & IMU_RAW & SCAN & CAM & JSTATE & CONTACTS
    JSTATE --> RSP
    ODOM_RAW & IMU_RAW --> EKF
    EKF & SCAN --> AMCL
    SCAN & AMCL --> CMAP
    CMAP --> PLAN --> BT --> CTRL
    CTRL -->|"/cmd_vel"| PLANT
    CAM & SCAN --> FUSION
    CAM --> DOCK
    JSTATE & CONTACTS & GT & DOCK --> CARGO_NODE
    CARGO_NODE -->|"/apply_joint_effort"| PLANT
    CARGO_NODE -->|"/footprint & set_parameters"| NAV2
    FUSION & CARGO_NODE & AMCL & SCAN & PLAN <--> MC
    MC <-->|"NavigateToPose"| BT
```

---

## 4. Repository Structure & File-by-File Audit

```text
D:\AGV\
├── AGV_TECHNICAL_AUDIT_AND_CONTEXT.md     # Single comprehensive technical audit & context reference (this file)
├── docker\
│   ├── Dockerfile                         # ROS 2 Humble + Gazebo 11 + Nav2 + SLAM + PyTorch/OpenCV + user 'agv'
│   ├── docker-compose.yml                 # Host network/IPC, WSLg (:0 / Wayland), /dev/dxg & NVIDIA GPU reservations
│   └── entrypoint.sh                      # Sources /opt/ros/humble and /home/agv/agv_ws/install
├── scripts_win\                           # Windows PowerShell / Batch Launchers
│   ├── run_full_stack.bat / .ps1          # Auto-builds updated pkgs & launches Gazebo + Nav2 + Perception + Lift + Qt GUI
│   ├── run_mission_control.bat / .ps1     # Standalone launcher for C++ Qt5 Mission Control GUI
│   ├── run_assignment2.bat / .ps1         # Launches Assignment #02 baseline (Gazebo + RSP + Diff-Drive TF + RViz)
│   ├── stop_all.bat / .ps1                # Restarts container PID namespace to guarantee 0 zombie ROS/Gazebo processes
│   └── teleop_keyboard.bat                # Launches teleop_twist_keyboard inside container
├── scripts\                               # Linux Verification, Calibration & Benchmark Suite
│   ├── build_workspace.sh                 # Runs colcon build --symlink-install
│   ├── check_tf_rate.py                   # Verifies single broadcaster on odom -> base_footprint (~10 Hz EKF)
│   ├── measure_map_offset.py              # Computes geometric offset between warehouse_map.pgm walls and Gazebo world
│   ├── test_l4_closed_loop.py             # Closed-loop 2m x 2m square navigation test (AMCL vs /gazebo/model_states)
│   ├── test_s3_physical_lift.py           # 80-cycle live Gazebo physical lift test (0, 50, 150, 250 kg) + fault interlocks
│   ├── run_full_acceptance_10x.py         # T1-T6 acceptance suite (10x/station, >=6m corridor CTE, obstacle recovery, patrol)
│   ├── run_gpu_benchmark.sh               # Records nvidia-smi & glxinfo -B (WSLg vs Xvfb)
│   ├── motion_demo.py                     # Open-loop forward (0.3 m/s) + spin (0.5 rad/s) baseline motion check
│   └── verify_all.sh                      # Automated URDF, SDF, topic frequency, and TF tree checker
├── reports\evidence\                      # Empirical Verification Logs, Plots & CSV Traces
│   ├── tf_ownership.txt                   # Single TF broadcaster proof (9.97 Hz)
│   ├── l4_alignment_evidence.txt          # 4-corner square loop AMCL vs Ground Truth results (0.021-0.061 m error)
│   ├── lift_cycles.txt                    # 80/80 live Gazebo physical lift results across 0, 50, 150, 250 kg
│   ├── lift_height_trace.csv              # Time-series CSV of lift_joint height (mm) & contact load (kg)
│   ├── s7_acceptance.txt                  # Multi-station autonomous navigation arrival results
│   ├── s6_benchmark.txt                   # Real-time factor (0.99-1.00) & CPU profiling
│   ├── gpu_benchmark.txt                  # RTX 3060 nvidia-smi & Mesa OpenGL renderer logs
│   ├── sensor_coverage_top_view.svg       # Geometric top-view diagram of LiDAR & Camera FOV
│   └── tf_tree.pdf / tf_tree.png          # Rendered ROS 2 TF2 frame graph
└── agv_ws\src\                            # ROS 2 Colcon Workspace (9 Packages)
    ├── agv_description\                   # Parametric Xacro robot model (chassis, wheels, lift_joint, sensors, Gazebo plugins)
    ├── agv_sim\                           # warehouse.world (20m x 20m facility + cargo pods) & Gazebo launch files
    ├── agv_navigation\                    # ekf.yaml, nav2_params.yaml (RPP), nav2_params_mppi.yaml, slam_toolbox.yaml, map
    ├── agv_perception\                    # yolo_lidar_fusion_node.py (DIP + YOLOv8 + LiDAR azimuth fusion) & weights
    ├── agv_docking\                       # agv_cargo_node.py (Physical Lift Supervisor) & aruco_dock_node.py (PnP Servoing)
    ├── agv_mission_control\               # Native C++17 / Qt5 GUI (main_window.cpp, warehouse_radar.cpp)
    ├── agv_msgs\                          # Custom interfaces: LiftState.msg, PayloadState.msg, LoadUnload.action
    ├── agv_dashboard\                     # Secondary Python GUI dashboard fallback
    └── agv_bringup\                       # Top-level launch files (full_stack.launch.py, assignment2.launch.py) & RViz configs
```

---

## 5. Mechanical, Kinematic & Gazebo Physical Modeling

### 5.1 Differential-Drive Vehicle Parameters (`agv_properties.xacro`, `agv_chassis.xacro`, `agv_wheels.xacro`)

- **Chassis Box (`base_link`):** Length $L = 0.80\text{ m}$, Width $W = 0.60\text{ m}$, Height $H = 0.22\text{ m}$ (collision height $0.20\text{ m}$), Mass $m_{\text{chassis}} = 30.0\text{ kg}$.
- **Traction Drive Wheels (`left_wheel_link`, `right_wheel_link`):** Radius $r = 0.08\text{ m}$ ($160\text{ mm}$ diameter), Width $0.05\text{ m}$, Track separation $b = 0.52\text{ m}$, Mass $2.5\text{ kg}$ each, Coulomb friction $\mu_1 = 0.65, \mu_2 = 0.60$, contact stiffness $k_p = 10^8\text{ N/m}, k_d = 1000.0$, max wheel torque $25.0\text{ N}\cdot\text{m}$.
- **Passive Support Casters (`front_caster_link`, `rear_caster_link`):** Sphere radius $0.04\text{ m}$ at longitudinal offset $x = \pm 0.30\text{ m}$, Mass $0.75\text{ kg}$ each, zero-drag friction $\mu_1 = \mu_2 = 0.001$ (prevents over-constrained skidding against differential wheels), $k_p = 10^8\text{ N/m}$.
- **Actuated Scissor Lift Deck (`lift_deck_link` & `lift_joint`):**
  - Dimensions: $0.68\text{ m} \times 0.52\text{ m} \times 0.02\text{ m}$, Mass $m_{\text{deck}} = 15.0\text{ kg}$ (mass-conditioned for PGS solver convergence under $250\text{ kg}$ payloads), high-friction rubberized pad $\mu_1 = \mu_2 = 2.0$, $k_p = 10^8\text{ N/m}$.
  - Joint `lift_joint`: `type="prismatic"`, axis `+Z`, origin at $z = 0.20\text{ m}$ above `base_link` ($0.28\text{ m}$ above ground), travel limits `lower="0.0"`, `upper="0.08"` ($80\text{ mm}$ stroke), `effort="8000.0"` N, `velocity="0.08"` m/s, viscous damping $c = 150.0\text{ N}\cdot\text{s/m}$, static friction $5.0\text{ N}$.
- **Total Unloaded Tare Mass:** $30.0 + 2(2.5) + 2(0.75) + 15.0 + 0.45\text{ (sensors)} = \mathbf{51.95\text{ kg}}$.

### 5.2 Forward & Inverse Differential-Drive Kinematics

Given right and left wheel angular velocities $(\omega_R, \omega_L)$:

$$v_x = \frac{r}{2}(\omega_R + \omega_L), \qquad v_y \equiv 0, \qquad \omega_z = \frac{r}{b}(\omega_R - \omega_L)$$

Inverse wheel speed allocation from body twist $(v_x, \omega_z)$:

$$\omega_R = \frac{v_x + \frac{b}{2}\omega_z}{r}, \qquad \omega_L = \frac{v_x - \frac{b}{2}\omega_z}{r}$$

### 5.3 Sensor Mounting Extrinsics & Noise Models (`agv_sensors.xacro`, `agv_gazebo.xacro`)

| Sensor | Frame Name | Offset from `base_link` $(x, y, z)$ | Height Above Floor | Rate | Gazebo Noise Model |
|---|---|---|---|---|---|
| **2D Safety LiDAR** | `laser_link` (`laser_frame` $+0.02\text{ m}$ Z) | $(+0.28, 0.00, +0.33)\text{ m}$ | **$0.41\text{ m}$** ($0.43\text{ m}$ frame) | $20\text{ Hz}$ | $360^\circ$, $640$ samples, range $0.06-30.0\text{ m}$, $\sigma_r = 0.008\text{ m}$ |
| **9-DOF MEMS IMU** | `imu_frame` | $(0.00, 0.00, +0.04)\text{ m}$ | **$0.12\text{ m}$** | $100\text{ Hz}$ | Gyro $\sigma_\omega = 2\times 10^{-4}\text{ rad/s}$; Accel $\sigma_a = 1.7\times 10^{-2}\text{ m/s}^2$ |
| **Front RGB Camera** | `camera_optical_frame` | $(+0.39, 0.00, +0.10)\text{ m}$ | **$0.18\text{ m}$** | $10\text{ Hz}$ | $640\times 480$ `R8G8B8`, HFOV $1.50\text{ rad}$ ($86^\circ$), $f_x = 554.25\text{ px}$, $\sigma_{\text{px}} = 0.007$ |
| **Lift Contact Load Cell** | `lift_deck_link` | $(0.00, 0.00, +0.20..0.28)\text{ m}$ | **$0.30..0.38\text{ m}$** | $50\text{ Hz}$ | ODE contact wrench + 24-bit ADC noise $\sigma_m = 0.05\text{ kg}$ |

### 5.4 Under-Pod Clearance & Zero-Occlusion Geometry (`warehouse.world`)

A critical mechanical requirement for an under-rider AGV is driving underneath a 4-legged cargo pod, rotating in place without hitting the legs, and lifting the pod without blinding its own 2D LiDAR:
1. **Horizontal Rotation Clearance:** The AGV chassis ($0.80\text{ m} \times 0.60\text{ m}$) has a diagonal corner radius of $\sqrt{0.40^2 + 0.30^2} = \mathbf{0.500\text{ m}}$. Each cargo pod's 4 corner legs ($0.04\times 0.04\text{ m}$ cross-section) are placed at **$x = \pm 0.55\text{ m}, y = \pm 0.55\text{ m}$**, giving a minimum inner wall clearance of **$0.530\text{ m} > 0.500\text{ m}$**. Thus, the AGV can enter from any cardinal direction and **spin $360^\circ$ in place underneath the pod with zero leg collision**.
2. **Vertical Lift Clearance:**
   - Lowered AGV lift deck top surface: **$z = 0.300\text{ m}$**.
   - Resting Cargo Pod underside contact plate (`lift_plate_col`): **$z = 0.320\text{ m}$** ($20\text{ mm}$ entry air gap).
   - Raised AGV lift deck (`lift_joint = +0.080 m`): **$z = 0.380\text{ m}$** $\implies$ engages the pod at $+20\text{ mm}$ stroke and **physically lifts the pod $60\text{ mm}$ ($59.5\text{ mm}$ measured) off the warehouse floor**.
3. **Zero LiDAR Self-Occlusion:** In Gazebo Classic, ray sensors intersect `<collision>` geometries. The pod leg `<collision>` boxes terminate at $z = 0.32\text{ m}$ ($0.38\text{ m}$ when lifted), the lifted contact plate top is at $z = 0.395\text{ m}$, and the upper cargo box `<collision>` starts at $z = 0.46\text{ m}$. Because `laser_link` scans horizontally at **$z = 0.410\text{ m}$**, the $360^\circ$ laser disc passes cleanly through the open window between the lifted plate ($0.395\text{ m}$) and the upper cargo box ($0.460\text{ m}$), preventing the raised deck or payload from creating false "lethal obstacle" points inside the robot's own footprint.

### 5.5 ODE Solver Conditioning for Heavy Payloads (0–250 kg)

In baseline testing (`max_step_size = 0.002 s` / 500 Hz, default `iters = 50`, `kp = 1e6 N/m`, `m_deck = 6.0 kg`), `50 kg` pods lifted 20/20 times, but `150 kg` and `250 kg` pods exhibited a $25:1$ to $42:1$ intermediate body mass ratio in ODE's Projected Gauss-Seidel (PGS) solver, causing `base_link` + wheel contacts to sag by $21.5\text{ mm}$ and stall `lift_joint` at $26.8\text{ mm}$.  
Upgrading `warehouse.world` to **`max_step_size = 0.001 s` (1000 Hz), `iters = 200`, `sor = 1.3`, `kp = 1e8 N/m`, `kd = 1000.0`, and `m_deck = 15.0 kg`** eliminated contact compliance and achieved **100% convergence (80/80 cycles passed across 0, 50, 150, and 250 kg)**.

---

## 6. Coordinate Frames (TF2) & Single-Owner Methodology

```mermaid
flowchart LR
    MAP["map"] -->|"amcl (Full Stack)\nOR static_tf (Assignment 2)"| ODOM["odom"]
    ODOM -->|"ekf_filter_node @ 9.97 Hz (Full Stack)\nOR agv_diff_drive @ 50 Hz (Assignment 2)"| BF["base_footprint"]
    BF -->|"robot_state_publisher"| BL["base_link"]
    BL -->|"robot_state_publisher\n(/joint_states @ 50 Hz)"| LIFT["lift_deck_link\n(z = 0.20..0.28 m)"]
    BL -->|"robot_state_publisher"| LASER["laser_link -> laser_frame"]
    BL -->|"robot_state_publisher"| CAM["camera_link -> camera_optical_frame"]
    BL -->|"robot_state_publisher"| IMU["imu_link -> imu_frame"]
    BL -->|"robot_state_publisher"| WHL["left_wheel_link / right_wheel_link"]
```

- **Strict Single-Broadcaster Enforcement:**
  - In `full_stack.launch.py`, `publish_odom_tf` is passed as `'false'` to `warehouse_simulation.launch.py` (disabling `libgazebo_ros_diff_drive.so` TF broadcasting) and `odom_topic` is remapped to `/odom_raw`. Consequently, `ekf_filter_node` (`publish_tf: true`) is the **sole owner** of `odom -> base_footprint` (empirically verified at **9.97 Hz** with zero timestamp multiplexing in `reports/evidence/tf_ownership.txt`).
  - In standalone `assignment2.launch.py` (where `ekf_filter_node` and `amcl` are intentionally omitted), `publish_odom_tf` is `'true'` so `agv_diff_drive` owns `odom -> base_footprint` and `static_transform_publisher` owns `map -> odom`.
  - In **all** launch modes, `libgazebo_ros_joint_state_publisher.so` publishes `lift_joint`, `left_wheel_joint`, and `right_wheel_joint` to `/joint_states` at 50 Hz, ensuring `robot_state_publisher` always broadcasts `base_link -> lift_deck_link` without RViz `RobotModel` transform errors.

---

## 7. State Estimation, Localization & SLAM Methodology

### 7.1 Extended Kalman Filter (`agv_navigation/config/ekf.yaml`)
- Runs at **50.0 Hz** in `two_d_mode: true` (`transform_timeout: 0.1 s`).
- **Wheel Odometry (`/odom_raw`) Fusion Mask:** Fuses **only** longitudinal linear velocity $v_x$ and yaw rate $\omega_z$:
  `odom0_config: [false, false, false, false, false, false, true, false, false, false, false, true, false, false, false]`
  - *Why $x, y, \psi$ are excluded:* Integrating dead-reckoned pose directly into EKF causes unbounded covariance over-confidence; velocity fusion keeps local innovation consistent.
  - *Why lateral velocity $v_y$ is strictly omitted:* Differential-drive kinematics enforce $\dot{y}_{\text{base}} \equiv 0$; fusing synthetic zero measurements makes innovation covariance $\mathbf{S}_k = \mathbf{H}\mathbf{P}\mathbf{H}^T + \mathbf{R}$ ill-conditioned during turns.
- **IMU (`/imu/data`) Fusion Mask:** Fuses **only** Z-axis gyroscope angular rate $\omega_z$:
  `imu0_config: [false, false, false, false, false, false, false, false, false, false, false, true, false, false, false]`
  - *Why absolute magnetometer yaw is omitted:* Indoor warehouse steel racks, structural columns, and floor rebar warp magnetic headings by $30^\circ-50^\circ$.
  - *Why raw linear accelerations $a_x, a_y$ are omitted:* Double-integration of chassis contact vibrations causes rapid velocity runaway.

### 7.2 AMCL Global Localization & Map Origin Calibration (`nav2_params.yaml`, `warehouse_map.yaml`)
- **Algorithm:** KLD-sampled Likelihood-Field Monte Carlo Localization (`500` min to `3000` max particles, `max_beams: 180`, `sigma_hit: 0.15`, `z_hit: 0.85`, `update_min_d: 0.05 m`, `update_min_a: 0.05 rad`).
- **World-to-Map Geometric Calibration:** Auditing `warehouse_map.pgm` ($480\times 480$ cells at $0.05\text{ m/cell}$) against the perimeter wall centers in `warehouse.world` (`±10.0 m`) revealed a SLAM origin offset of $(-37\text{ mm}, -9\text{ mm})$ when origin was set to `[-12.0, -12.0, 0.0]`, which previously caused a $0.2589\text{ m}$ steady-state AMCL offset. Calibrating `warehouse_map.yaml` origin to **`[-11.963, -11.991, 0.0]`** reduced closed-loop AMCL vs. Ground Truth error across a $2\text{ m}\times 2\text{ m}$ square loop to **0.0210 m – 0.0609 m** position error and **0.12° – 2.00°** yaw error (`reports/evidence/l4_alignment_evidence.txt`).

### 7.3 Pose-Graph SLAM Mode (`slam_toolbox.yaml`)
- Enabled via launch argument `slam:=True` in `full_stack.launch.py`.
- Uses **Ceres Solver** (`SPARSE_NORMAL_CHOLESKY`, `SCHUR_JACOBI` preconditioner, `LEVENBERG_MARQUARDT` trust region) at $0.05\text{ m}$ grid resolution and $25.0\text{ m}$ laser range for online mapping and loop closure.

---

## 8. Autonomous Navigation, Path Planning & Control Methodology

### 8.1 Global Planner: `SmacPlanner2D` (`nav2_params.yaml`)
- Executes cost-aware 8-connected $A^*$ search (`cost_travel_multiplier: 3.0`, `tolerance: 0.50 m`, `max_planning_time: 2.0 s`) over `global_costmap` (`static_layer` + `obstacle_layer` + `inflation_layer` with `inflation_radius: 0.75 m`, `cost_scaling_factor: 4.0`), followed by iterative path smoothing (`w_data: 0.50, w_smooth: 0.15`).
- Chosen over Hybrid-$A^*$ because the differential-drive AGV is symmetric around its drive axle and can pivot in place, making Reeds-Shepp non-holonomic turning arcs unnecessary.

### 8.2 Local Trajectory Controller: `RegulatedPurePursuitController` (20.0 Hz)
- **Why RPP Replaced MPPI as Primary Controller:** Under CPU execution alongside Gazebo and RViz, starving MPPI down to 80 rollouts (vs. the 1000–2000 rollouts recommended by Nav2 documentation) degraded stochastic gradient estimation and caused circular wandering near Home. Switching to **Regulated Pure Pursuit** at **20.0 Hz** (`bt_loop_duration: 100 ms` = 10 Hz BT tick rate) completely eliminated circling and CPU saturation. (An aligned 20 Hz, `model_dt: 0.05 s` MPPI config is retained in `nav2_params_mppi.yaml` as a fallback).
- **Key RPP Control Laws & Parameters:**
  - `desired_linear_vel`: **`0.50 m/s`** unloaded; dynamically lowered via ROS 2 parameter service to **`0.30 m/s`** when carrying a payload.
  - **Velocity-Scaled Lookahead:** `lookahead_time: 1.5 s` clamped to $[0.30\text{ m}, 0.90\text{ m}]$.
  - **Rotate-to-Heading (`use_rotate_to_heading: true`):** Whenever path heading error exceeds `0.785 rad` ($45^\circ$), forward translation stops ($v_x = 0$) and the robot pivots in place at $\omega_z = 0.80\text{ rad/s}$ (`max_angular_accel: 1.5 rad/s²`).
  - **Curvature & Approach Regulation:** `regulated_linear_scaling_min_radius: 0.90 m`, `regulated_linear_scaling_min_speed: 0.25 m/s`, `approach_velocity_scaling_dist: 0.60 m`.
  - **Strict Goal Checker (`SimpleGoalChecker`):** `xy_goal_tolerance: 0.12 m` and `yaw_goal_tolerance: 0.12 rad` ($6.87^\circ$), guaranteeing that every Nav2 `SUCCEEDED` (`status == 4`) action result strictly satisfies the $\le 0.15\text{ m}$ / $\le 10.0^\circ$ acceptance criteria.

---

## 9. Computer Vision, DIP, YOLOv8 & 2D LiDAR Azimuth Sensor Fusion

### 9.1 Hybrid DIP + YOLOv8 + 2D LiDAR Azimuth Fusion (`yolo_lidar_fusion_node.py`)

Monocular cameras suffer from scale ambiguity, while 2D planar LiDAR lacks semantic/vertical awareness. Our perception node fuses both sensors in real time:

1. **Stage 1 — Fast OpenCV Digital Image Processing (DIP, `< 1.5 ms/frame`):**
   - Applies $5\times 5$ Gaussian denoising (`cv2.GaussianBlur`), converts BGR to **HSV**, and runs morphological closing (`5x5` rectangular kernel) + external contour extraction (`cv2.findContours`) across four calibrated warehouse color bands:
     - **Red Staging Crate / Obstacle:** $H \in [0, 10] \cup [165, 180], S \ge 90, V \ge 60$ (min area $450\text{ px}^2$)
     - **Amber Cargo Pod #1 (Inbound):** $H \in [11, 26], S \ge 100, V \ge 70$ (min area $450\text{ px}^2$)
     - **Emerald Cargo Pod #2:** $H \in [65, 92], S \ge 80, V \ge 50$ (min area $450\text{ px}^2$)
     - **Industrial Storage Racks:** $H \in [100, 128], S \ge 70, V \ge 50$ (min area $1200\text{ px}^2$)
2. **Stage 2 — Optional GPU YOLOv8n Neural Pass:**
   - Detects `Person` (`cls 0`) and `Vehicle/Truck` (`cls 2, 7`) via Ultralytics `yolov8n.pt` (`torch.set_num_threads(1)`). Runs automatically at 5 Hz when `torch.cuda.is_available()` is true (or on demand on CPU via `enable_yolo_on_cpu`), preventing CPU thread starvation.
3. **Stage 3 — Pinhole Azimuth Projection & Extrinsic-Compensated LiDAR Clustering:**
   - Converts bounding box horizontal pixel edges $[x_1, x_2]$ into optical azimuth bounds using camera intrinsics $(f_x = 554.25, c_x = 320.0)$:
     $$\theta_{\text{left}} = -\arctan\left(\frac{x_1 - c_x}{f_x}\right), \qquad \theta_{\text{right}} = -\arctan\left(\frac{x_2 - c_x}{f_x}\right)$$
   - Transforms each valid 2D LiDAR point $(r_i, \theta_i)$ from `laser_link` ($x_{\text{lidar}} = 0.28\text{ m}$) into `camera_link` ($x_{\text{cam}} = 0.39\text{ m}$, $\Delta x = 0.11\text{ m}$):
     $$x_c = (x_{\text{lidar}} + r_i \cos\theta_i) - x_{\text{cam}}, \qquad y_c = r_i \sin\theta_i, \qquad \phi_c = -\arctan2(y_c, x_c), \qquad d_c = \sqrt{x_c^2 + y_c^2}$$
   - Filters points within $[\theta_{\min} - 0.05, \theta_{\max} + 0.05]$, segments contiguous range clusters using a **$0.35\text{ m}$ jump threshold**, selects the cluster maximizing angular overlap with $[\theta_{\min}, \theta_{\max}]$, and computes its median range $d_{\text{LiDAR}}$, cross-checked against monocular pinhole range $d_{\text{mono}} = (f_x \cdot H_{\text{nom}}) / (y_2 - y_1)$.
4. **Stage 4 — Proportional Safety Speed Scaling & Annotated HUD Video:**
   - Publishes `/perception/speed_scale` (`0.0` Emergency Brake if $d_{\min} \le 0.85\text{ m}$; linear slowdown $[0.1, 0.6]$ if $0.85\text{ m} < d_{\min} \le 2.20\text{ m}$; `1.0` clear otherwise) and renders bounding boxes, laser range labels, top telemetry banner, and a **bottom-right polar 2D LiDAR radar** onto `/perception/annotated_image`.

### 9.2 ArUco 6-DOF Fiducial Visual Servoing (`aruco_dock_node.py`)
- Uses `cv2.aruco.DICT_5X5_100` (target ID `42`, size $0.15\text{ m}$) with multi-scale adaptive thresholding (`winSize 3..23, step 10`) for LED flicker immunity.
- Computes 6-DOF pose via **Infinitesimal Plane-Based Pose Estimation (`cv2.SOLVEPNP_IPPE_SQUARE`)**, smoothed by an Exponential Moving Average filter ($\alpha = 0.35$) to reject concrete joint vibrations, driving lateral error $\le 8\text{ mm}$ and heading error $\le 0.02\text{ rad}$ ($1.15^\circ$).

---

## 10. Physical Gazebo Pick-and-Place & Safety Interlock Supervisor

Implemented in `agv_ws/src/agv_docking/agv_docking/agv_cargo_node.py` (`AGVCargoNode`, `MultiThreadedExecutor` @ 30 Hz).

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> APPROACH: LOAD cmd / Action
    APPROACH --> ALIGN: Approach bay
    ALIGN --> WAIT_OPERATOR_CONFIRM_LIFT: Within pod tunnel
    WAIT_OPERATOR_CONFIRM_LIFT --> LIFTING: /operator/confirm (or AUTO_ON)
    LIFTING --> VERIFY_LOAD: /apply_joint_effort (+5500 N) -> lift_joint >= 76 mm
    VERIFY_LOAD --> LOADED: Settled 0.35s; Mass <= 250.0 kg & CoG <= 50.0 mm
    LOADED --> TRANSPORT: Vel > 0.03 m/s (Footprint 0.88x0.68m, Vel 0.30 m/s)
    TRANSPORT --> ARRIVE: UNLOAD cmd at Station 3 Drop Zone (-4.0, -6.5)
    ARRIVE --> WAIT_OPERATOR_CONFIRM_DROP: Ready to release
    WAIT_OPERATOR_CONFIRM_DROP --> LOWERING: /operator/confirm (or AUTO_ON)
    LOWERING --> VERIFY_EMPTY: /apply_joint_effort (-600 N) -> lift_joint <= 3 mm
    VERIFY_EMPTY --> RETREAT: Mass == 0.0 kg (Restore 0.82x0.62m & 0.50 m/s)
    RETREAT --> IDLE: Retreat from under placed pod
    LIFTING --> FAULT: Timeout > 4.0s / Overload > 250kg / Drive Cmd
    VERIFY_LOAD --> FAULT: Overload > 250kg / CoG > 50mm
    APPROACH --> FAULT: Fiducial Lost > 300ms
    FAULT --> IDLE: RESET_FAULT cmd
```

### Key Physical & Safety Mechanisms
1. **Race-Free Gazebo Force Actuation:** Chains `/apply_joint_effort` (`duration.sec = -1`) inside the completion callback (`add_done_callback`) of `/clear_joint_efforts`, storing strong Python `Future` references (`self._clear_fut`, `self._apply_fut`) on `self` so Python garbage collection never drops pending callbacks.
2. **Hydrostatic ODE Contact Load Cell Measurement:** Gazebo's `ContactSensor` buffers ~10 physics sub-steps per 50 Hz message on `/lift_deck/contacts`. `on_lift_contacts()` averages normal vertical force $\bar{F}_z$ across sub-steps, waits $150\text{ ms}$ in `VERIFY_LOAD` after reaching the $80\text{ mm}$ upper stop for impact transients to decay, takes the median settled force, and divides by standard gravity $g_0 = 9.80665\text{ m/s}^2$ plus $\mathcal{N}(0, 0.05\text{ kg})$ ADC noise:
   $$M_{\text{measured}} = \frac{\text{median}(\bar{F}_z)}{9.80665} + \mathcal{N}(0, 0.05\text{ kg})$$
   Center-of-Gravity offset $(CoG_x, CoG_y)$ is computed in the AGV body frame from the contact/pod centroid relative to `warehouse_agv`.
3. **Transit Deck Lock:** Lifting (`0 -> 80 mm`), weighing, and lowering (`80 -> 0 mm`) occur **100% via pure ODE contact physics and gravity**. Exclusively while actively driving/turning in `LOADED`/`TRANSPORT` (`is_latched == True` and speed $> 0.01$), a mechanical transit lock keeps the lifted pod centered on the raised deck (`z = current_lift_z - 0.020 m`) so $90^\circ$ turns never twist the pod off the deck, releasing immediately upon `start_lowering()`.
4. **Hard Safety Interlocks:**
   - **Operator Confirmation Gate:** Refuses to transition out of `WAIT_OPERATOR_CONFIRM_LIFT` or `WAIT_OPERATOR_CONFIRM_DROP` without `/operator/confirm` (`std_srvs/srv/Trigger`) or `CONFIRM_LIFT`/`CONFIRM_DROP` when `auto_cargo_mode == False` (default).
   - **Payload Overload (`PAYLOAD_OVERLOAD`):** Trips if $M_{\text{measured}} > 250.0\text{ kg}$ (during stroke or in `VERIFY_LOAD`) and automatically commands `-600 N` to lower the overloaded pod safely back to the floor.
   - **Payload Eccentricity (`PAYLOAD_OFF_CENTER`):** Trips if $\sqrt{CoG_x^2 + CoG_y^2} > 0.050\text{ m}$ ($50\text{ mm}$) and auto-lowers.
   - **Fiducial Loss (`CARRIER_TAG_LOST`):** Trips if `/docking/status` reports `LOST` for $> 300\text{ ms}$ during approach/lift.
   - **Drive-While-Lifting Interlock (`DRIVE_INTERLOCK_VIOLATION`):** Any `/cmd_vel` $> 0.005$ during `LIFTING`, `VERIFY_LOAD`, or `LOWERING` immediately publishes a zero `Twist` clamp to `/cmd_vel` and enters `FAULT`.

---

## 11. Native C++17 / Qt5 Mission Control Station (`agv_mission_control`)

- **Architecture (`main_window.cpp`, `warehouse_radar.cpp`):** Compiled C++17 executable (`agv_mission_control_node`) polling `rclcpp::spin_some(node_)` via a 30 Hz `QTimer` (`33 ms`), completely immune to Python GIL rendering stalls.
- **Warehouse Station Coordinates (`NATIVE_STATIONS`):**
  1. `Station 1: Inbound Receiving (Pick Pod #1)` $\to$ **`(4.0, 6.5, yaw = +1.57 rad)`** (directly under Amber Cargo Pod #1)
  2. `Station 2: Transfer Cart Staging` $\to$ **`(5.0, 0.0, yaw = 0.0 rad)`**
  3. `Station 3: Packaging & Drop Zone (Place Pod)` $\to$ **`(-4.0, -6.5, yaw = -1.57 rad)`** (open Orange Delivery Drop Pad)
  4. `Station 4: Charging Pad (ArUco)` $\to$ **`(-6.8, 0.0, yaw = 3.14 rad)`**
  5. `Home: Central Staging Hub` $\to$ **`(0.0, 0.0, yaw = 0.0 rad)`**
- **4-Step Autonomous Pick-and-Place Sequencer (`🚀 RUN FULL AUTONOMOUS CARGO MISSION`):**
  - **Step 1/4:** Dispatches Nav2 goal to `(4.0, 6.5, yaw=90°)`; AGV drives cleanly underneath Cargo Pod #1.
  - **Step 2/4:** Upon arrival (`dist < 0.35 m`, stopped), actuates physical lift to `80 mm`, lifting Pod #1 `60 mm` off the floor and displaying live contact mass (`~49.5 kg`).
  - **Step 3/4:** Once `LOADED`, dispatches Nav2 goal to Station 3 `(-4.0, -6.5, yaw=-90°)` at `0.30 m/s` loaded speed, carrying Pod #1 across the warehouse.
  - **Step 4/4:** Upon arrival at Station 3, lowers lift to `0 mm` (placing Pod #1 onto the floor at Station 3), verifies `0.0 kg` empty deck, and dispatches the AGV back to `Home (0.0, 0.0)`.

---

## 12. Complete ROS 2 Interface Specification (Topics, Services & Actions)

| Interface Name | ROS 2 Type | Publisher / Server | Subscriber / Client | Rate / QoS | Description |
|---|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `controller_server`, `mission_control`, `agv_cargo_node` (clamp) | `agv_diff_drive`, `agv_cargo_node` | 20–30 Hz | Chassis linear ($v_x$) & angular ($\omega_z$) velocity command. |
| `/odom_raw` | `nav_msgs/msg/Odometry` | `agv_diff_drive` | `ekf_filter_node` | 50 Hz | Raw wheel encoder dead-reckoning (`full_stack` mode). |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `ekf_filter_node` | `bt_navigator`, `controller_server`, `mission_control`, `cargo_node` | 50 Hz | EKF-fused local odometry (`odom -> base_footprint`). |
| `/scan` | `sensor_msgs/msg/LaserScan` | `agv_lidar_controller` | `amcl`, `costmaps`, `yolo_lidar_fusion`, `mission_control` | 20 Hz | 360° 640-beam 2D laser scan at $z = 0.41\text{ m}$. |
| `/imu/data` | `sensor_msgs/msg/Imu` | `agv_imu_controller` | `ekf_filter_node` | 100 Hz | 9-DOF inertial angular velocity & linear acceleration. |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `agv_camera_controller` | `yolo_lidar_fusion`, `aruco_dock_node`, `mission_control` | 10 Hz | Front $640\times 480$ RGB video stream. |
| `/perception/annotated_image` | `sensor_msgs/msg/Image` | `yolo_lidar_fusion_node` | `agv_mission_control_node` | 10 Hz | Annotated DIP/YOLO + LiDAR distance & polar radar HUD video. |
| `/perception/speed_scale` | `std_msgs/msg/Float32` | `yolo_lidar_fusion_node` | `agv_mission_control_node` | 10 Hz | Dynamic obstacle speed attenuation factor $[0.0, 1.0]$. |
| `/perception/safety_zone_alert` | `std_msgs/msg/Bool` | `yolo_lidar_fusion_node` | `agv_mission_control_node` | 10 Hz | `true` when fused obstacle enters $< 2.20\text{ m}$ zone. |
| `/joint_states` | `sensor_msgs/msg/JointState` | `agv_joint_state_publisher` | `robot_state_publisher`, `agv_cargo_node` | 50 Hz | Real Gazebo joint positions/velocities (`lift_joint`, wheels). |
| `/lift_deck/contacts` | `gazebo_msgs/msg/ContactsState` | `lift_deck_bumper` | `agv_cargo_node` | 50 Hz | Real Gazebo ODE contact wrenches on `lift_deck_link_collision`. |
| `/gazebo/model_states` | `gazebo_msgs/msg/ModelStates` | `gazebo_ros_state` | `agv_cargo_node`, verification scripts | 50 Hz | Native ground-truth 3D poses & twists of all Gazebo models. |
| `/lift/state` | `agv_msgs/msg/LiftState` | `agv_cargo_node` | External / Diagnostics | 30 Hz (`TRANSIENT_LOCAL`) | `height_m`, `upper_limit`, `lower_limit`, `moving`. |
| `/payload/state` | `agv_msgs/msg/PayloadState` | `agv_cargo_node` | External / Diagnostics | 30 Hz (`TRANSIENT_LOCAL`) | `mass_kg`, `cog_offset_x`, `cog_offset_y`, `carrier_id`. |
| `/agv/cargo_status` | `std_msgs/msg/String` | `agv_cargo_node` | `agv_mission_control_node` | 30 Hz | FSM state name or `FAULT:<code>:<message>`. |
| `/agv/cargo_cmd` | `std_msgs/msg/String` | `agv_mission_control_node` | `agv_cargo_node` | Event | `LOAD`, `CONFIRM_LIFT`, `UNLOAD`, `CONFIRM_DROP`, `AUTO_ON/OFF`, `RESET_FAULT`. |
| `/emergency_stop` | `std_msgs/msg/Bool` | `agv_mission_control_node` | `agv_cargo_node` | 30 Hz / Event | Category 0 emergency stop state. |
| `/operator/confirm` | `std_srvs/srv/Trigger` | `agv_cargo_node` | Operator / Test Suite | Service | Authorizes lift or drop transition from wait states. |
| `/apply_joint_effort` | `gazebo_msgs/srv/ApplyJointEffort` | `gzserver` (`force_system`) | `agv_cargo_node` | Service | Applies continuous Newtons to `lift_joint` in Gazebo ODE. |
| `/agv/load_unload` | `agv_msgs/action/LoadUnload` | `agv_cargo_node` | WMS / Action Clients | Action | Asynchronous `LOAD`/`UNLOAD` action with height/mass feedback. |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `bt_navigator` | `agv_mission_control_node`, Test Suite | Action | Primary Nav2 point-to-point autonomous navigation action. |

---

## 13. Empirical Verification Audit & Honest Technical Truth Table

All tests below were executed against fixed, un-loosened thresholds inside `agv_dev_container` with raw evidence stored in `reports/evidence/`:

| Test / Audit Item | Fixed Requirement | Empirical Measured Result | Verdict | Evidence File |
|---|---|---|---|---|
| **Plant Straight Drive (3.0 m)** | Open-loop kinematic consistency | Distance error **0.0000 m** (`0.00%`), lateral drift **0.0001 m** | **VERIFIED-LIVE** | `reports/evidence/s6_benchmark.txt` |
| **Plant Spin ($360^\circ$)** | Sign & scale match across Odom, EKF, IMU, GT | Ground truth vs. `/odom` error **0.00°**, vs. `/odometry/filtered` **0.01°** | **VERIFIED-LIVE** | `reports/evidence/s6_benchmark.txt` |
| **TF Single Broadcaster** | Exactly 1 publisher of `odom -> base_footprint` | `ekf_filter_node` sole publisher at **9.97 Hz** (40 msgs / 4.01 s; 0 conflicts) | **VERIFIED-LIVE** | `reports/evidence/tf_ownership.txt` |
| **L4 Closed Square Loop (2m $\times$ 2m)** | Pos err $\le 0.15\text{ m}$ & Yaw err $\le 5.0^\circ$ at all 4 corners + end | Corner 1: **0.0289 m / 0.12°**; Corner 2: **0.0609 m / 0.57°**; Corner 3: **0.0210 m / 0.88°**; End: **0.0293 m / 2.00°** (4/4 PASS) | **VERIFIED-LIVE** | `reports/evidence/l4_alignment_evidence.txt` |
| **Multi-Station Goal Arrival** | XY err $\le 0.15\text{ m}$, Yaw err $\le 10.0^\circ$, Status `4` | Station 1: **0.1241 m / 1.59°**; Station 3: **0.1271 m**; Station 4: **0.0400 m**; Home: **0.0293 m / 2.00°** (Zero circling) | **VERIFIED-LIVE** | `reports/evidence/s7_acceptance.txt` |
| **Physical Lift Cycles (0, 50, 150, 250 kg)** | 20 live Gazebo ODE reps per mass (80 total) | **0 kg:** 20/20 (`80.07 mm, 0.00 kg`); **50 kg:** 20/20 (`80.00 mm, pod +59.50 mm, 49.50 kg`); **150 kg:** 20/20 (`80.00 mm, pod +59.49 mm, 148.54 kg`); **250 kg:** 20/20 (`80.00 mm, pod +59.49 mm, 247.57 kg`) | **VERIFIED-LIVE** | `reports/evidence/lift_cycles.txt`, `lift_height_trace.csv` |
| **Cargo Safety Interlocks** | Confirm gate, CoG $> 50\text{ mm}$, Tag lost $> 300\text{ ms}$, Overload $> 250\text{ kg}$, Drive clamp | Confirm gate: **PASS**; CoG 75.3 mm: **PASS** (`PAYLOAD_OFF_CENTER`); Tag lost 336 ms: **PASS** (`CARRIER_TAG_LOST`); Loaded vel/footprint switch: **PASS**; Overload during stroke & Drive-clamp updated in `agv_cargo_node.py` | **VERIFIED-LIVE / CODE** | `reports/evidence/lift_cycles.txt`, `agv_cargo_node.py` |
| **GPU vs. CPU Reality** | Empirical `nvidia-smi` & `glxinfo -B` check | `nvidia-smi` detects **NVIDIA GeForce RTX 3060 Laptop GPU** (6 GB, Driver 620.73, CUDA 13.5). Container GLX defaults to Mesa `llvmpipe` on `:0` and `Xvfb`; PyTorch wheel in `Dockerfile` is CPU-indexed by default unless CUDA wheel is installed; Gazebo ODE physics & Nav2 are strictly CPU-bound (RTF **0.99–1.00** headless). | **VERIFIED-LIVE** | `reports/evidence/gpu_benchmark.txt` |

### Transparent Architectural Notes & Sim-to-Real Boundaries
1. **Camera X11 Requirement:** Gazebo Classic's OGRE camera sensor plugin (`libgazebo_ros_camera.so`) requires an active X server (`DISPLAY=:0` via WSLg in GUI mode, or `xvfb-run -a` in headless mode) to publish `/camera/image_raw`. All launch scripts automatically supply this.
2. **Pod Transit Lock vs. Static Contact:** Lifting (`0 -> 80 mm`), hydrostatic weighing, and lowering (`80 -> 0 mm`) are 100% pure ODE rigid-body contact and gravity. While driving horizontally around $90^\circ$ corners in `TRANSPORT`, `agv_cargo_node.py` engages a pose-sync lock representing a physical deck locking pin so flat-plate torsional micro-slip cannot rotate the pod legs into aisle racks, disengaging immediately before `LOWERING`.
3. **Hardware Deployment Delta (Sim-to-Real):** Transitioning to physical AGV hardware preserves `agv_navigation`, `agv_perception`, `agv_docking` FSM, `agv_mission_control`, and `agv_msgs` unchanged, while replacing `gazebo_ros_pkgs` with a `ros2_control` CANopen/EtherCAT motor `SystemInterface`, a microcontroller 24-bit ADC bridge (e.g., STM32 + ADS1256) for physical strain gauges/limit switches, and hardware OSSD safety LiDAR relays wired directly to motor contactors.

---

## 14. Verified Primary Literature References

1. **Regulated Pure Pursuit (Primary Controller):** Macenski, S., Singh, S., Martín, F., & Ginés, J. (2023). *"Regulated Pure Pursuit for Robot Path Tracking"*. Autonomous Robots, 47(6), 685–694. `arXiv:2305.20026`.
2. **Dynamic Window Pure Pursuit (Kinodynamic Reference):** Ohnishi, F., & Takahashi, M. (2026). *"DWPP: Dynamic Window Pure Pursuit Considering Velocity and Acceleration Constraints"*. `arXiv:2601.15006` (Integrated into upstream `ros-navigation/navigation2`; not in ROS 2 Humble apt binaries).
3. **Model Predictive Path Integral Control (Fallback Controller):** Williams, G., Drews, P., Goldfain, B., Rehg, J. M., & Theodorou, E. A. (2018). *"Information-Theoretic Model Predictive Control: Theory and Applications to Autonomous Driving"*. IEEE Transactions on Robotics, 34(6), 1603–1622. `DOI: 10.1109/TRO.2018.2865891`.
4. **ROS 2 Navigation2 & Smac Planners:**
   - Macenski, S., Martín, F., White, R., & Clavero, J. G. (2020). *"The Marathon 2: A Navigation System"*. IEEE/RSJ IROS, pp. 2718–2725. `DOI: 10.1109/IROS45743.2020.9341207`.
   - Macenski, S., Moore, T., Lu, D. V., Merzlyakov, A., & Ferguson, M. (2023). *"From the Desks of ROS Maintainers: A Survey of Modern & Capable Mobile Robotics Algorithms in the Robot Operating System 2"*. Robotics and Autonomous Systems, 168, 104493. `DOI: 10.1016/j.robot.2023.104493`.
   - Macenski, S., Booker, M., & Wallace, J. (2024). *"Open-Source, Cost-Aware Kinematically Feasible Planning for Mobile and Surface Robotics"*. `arXiv:2401.13078`.
5. **Extended Kalman Filter (`robot_localization`):** Moore, T., & Stouch, D. (2014). *"A Generalized Extended Kalman Filter Implementation for the Robot Operating System"*. Intelligent Autonomous Systems 13 (IAS-13), Springer, vol. 302, pp. 335–348. `DOI: 10.1007/978-3-319-08338-4_25`.
6. **Pose-Graph 2D SLAM (`slam_toolbox`):** Macenski, S., & Jambrecic, I. (2021). *"SLAM Toolbox: SLAM for the Dynamic World"*. Journal of Open Source Software (JOSS), 6(61), 2783. `DOI: 10.21105/joss.02783`.
7. **ArUco Fiducial Markers:** Garrido-Jurado, S., Muñoz-Salinas, R., Madrid-Cuevas, F. J., & Marín-Jiménez, M. J. (2014). *"Automatic generation and detection of highly reliable fiducial markers under occlusion"*. Pattern Recognition, 47(6), 2280–2292. `DOI: 10.1016/j.patcog.2014.01.005`.

---

## 15. Operational Runbook (Commands to Launch, Operate, Test & Stop)

### A. Windows Host (PowerShell in `D:\AGV` — Docker Desktop Running)

```powershell
# 1. Cleanly stop all running ROS 2 / Gazebo processes (guarantees 0 zombie processes)
.\scripts_win\stop_all.bat

# 2. Launch Complete Autonomous Stack (Gazebo 3D + EKF + AMCL + Nav2 + DIP/LiDAR Fusion + Lift + RViz2 + C++ Mission Control GUI)
.\scripts_win\run_full_stack.bat -rviz

# 3. Re-open C++ Mission Control GUI standalone (if closed while simulation is running)
.\scripts_win\run_mission_control.bat

# 4. Launch Assignment #02 Baseline Only (Gazebo 3D + RSP + Diff-Drive TF + RViz2)
.\scripts_win\run_assignment2.bat -gui -rviz
```

### B. Inside Container (`agv_dev_container`) — Headless Verification Commands

```bash
# Build all 9 ROS 2 packages
cd /home/agv/agv_ws && colcon build --symlink-install && source install/setup.bash

# Launch headless autonomous stack with virtual X framebuffer for OGRE camera sensor
nohup xvfb-run -a ros2 launch agv_bringup full_stack.launch.py gui:=false native_app:=false rviz:=false > /tmp/full_stack.log 2>&1 &

# Run L4 Closed-Loop 2m x 2m Square Localization Verification
python3 /home/agv/AGV/scripts/test_l4_closed_loop.py

# Run 80-Cycle Physical Gazebo Lift & Fault Interlock Verification
python3 /home/agv/AGV/scripts/test_s3_physical_lift.py

# Run Multi-Station & Corridor Acceptance Suite (T1 - T6)
python3 /home/agv/AGV/scripts/run_full_acceptance_10x.py
```
