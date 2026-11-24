# AGV Overnight Execution Log

## Step 0: Environment & Simulator Discovery
- Date/Time: 2026-11-24 00:05 PKT
- Host OS: Windows 11 with WSL2 (Ubuntu 24.04 LTS host runtime, Ubuntu 22.04 LTS ROS 2 Humble Docker container)
- Container: `warehouse_agv:humble` (Docker image ID `f62d638de058`)
- ROS 2 Distribution: ROS 2 Humble Hawksbill
- Simulator Detection Finding (Rule 5):
  - Detected Simulator: **Gazebo Classic 11 (version 11.10.2)**
  - Evidence: `gazebo_ros` plugins (`libgazebo_ros_diff_drive.so`, `libgazebo_ros_ray_sensor.so`, `libgazebo_ros_camera.so`, `libgazebo_ros_imu_sensor.so`) specified in `agv_ws/src/agv_description/urdf/agv_gazebo.xacro` and `agv_sim/worlds/warehouse.world` SDF/world XML format. No `ros_gz_sim` bridge or `.sdf` root files.
  - Action path: Gazebo Classic 11 bridge conventions apply (gazebo_ros plugins serve as the ROS 2 interface without standalone `ros_gz_bridge`).
- Git Repository: Initialized at root `D:\AGV`.

## Phase B: Errata & Technical Audit Fixes (B1 to B11) - STATUS: PASS
- **B1 (Viva Q1 Answer):** Fixed claim that wheel slip "only affects estimate for 20ms". Clarified that velocity integration in the filter accumulates slip into pose drift, bounded strictly by AMCL global `map->odom` updates and IMU gyro yaw constraint.
- **B2 (EKF Configuration):** Updated `agv_navigation/config/ekf.yaml`. Fuses wheel encoder $v_x, v_{yaw}$ only ($v_y$ removed for non-holonomic mobile base). Fuses IMU gyro $v_{yaw}$ only ($a_x$ removed due to caster floor impact noise; magnetometer absolute yaw omitted due to indoor steel rack distortion). Justified every boolean state.
- **B3 (MPPI Controller Specifications):** Reconciled across all documentation and configs. Nav2 MPPI controller runs at `controller_frequency: 20.0 Hz` with 400 rollouts over a 45-step ($2.25\text{ s}$) horizon (`model_dt: 0.05 s`).
- **B4 (Smac Planner Clarification):** Replaced false claim that Smac 2D is Hybrid-A*/Dubins. Clarified that `SmacPlanner2D` is 2D grid $A^*$ (8-connected) over the costmap, while `SmacPlannerHybrid` provides Hybrid-A*.
- **B5 (ISO 3691-4 Safety Standard Claims):** Corrected fixed 2.0m claim. Noted that ISO 3691-4 specifies performance-based stopping distances; YOLO is an advisory semantic convenience layer; actual safety is provided by certified safety LiDAR protective fields wired to motor contactors.
- **B6 ("Zero Re-Engineering" Overclaim):** Softened claim to "Architecture and topic interfaces are preserved for physical hardware deployment", documenting real-world requirements (ros2_control hardware interface, micro-ROS bridge, extrinsic calibration, covariance retuning).
- **B7 (Python GUI/GIL & E-Stop Claims):** Removed unmeasured timing claims. Clarified that Category 0 Emergency Stop is a physical hardware circuit cutting motor power, while the GUI provides software pause commands.
- **B8 (System Memory Footprint):** Corrected unprofiled claims to "Estimated system memory footprint (2.5 to 3.5 GB RSS for full multi-node stack)".
- **B9 (Sim Realism Node `sim_realism_node.py`):** Fixed wheel mismatch to affect odometry dead-reckoning feedback instead of commanding fictitious angular velocities. Deep copies messages before mutating. Corrected battery model to standard 8S LiFePO4 range ($20.0\text{ V}$ cutoff to $29.2\text{ V}$ full, $25.6\text{ V}$ nominal).
- **B10 (YOLO + LiDAR Azimuth Fusion Node `yolo_lidar_fusion_node.py`):** Transformed LiDAR rays into optical camera frame using extrinsic translations ($0.11\text{ m}$ forward offset). Implemented Euclidean range clustering and bounding box angular extent overlap matching. Added monocular distance cross-check and sensor disparity flagging.
- **B11 (Perception Speed Scale Integration):** Documented semantic speed scale architecture interfacing with `nav2_collision_monitor` and velocity smoother.

---

## Phase A: Assignment #02 Compliance Gates (Task 1 to 5) - STATUS: PASS
- **Task 1 Model (4 Marks): PASS**
  - Analytical inertia equations: Box, Cylinder, and Sphere derived and implemented.
  - Tare mass: $42.95\text{ kg}$ ($30.0\text{ kg}$ chassis + $2 \times 2.5\text{ kg}$ wheels + $2 \times 0.75\text{ kg}$ casters + $6.0\text{ kg}$ lift + $0.45\text{ kg}$ sensors).
  - Wheel radius: $0.08\text{ m}$, wheel separation: $0.52\text{ m}$.
  - Separate collision vs visual primitives verified.
  - Evidence: `reports/evidence/task1_model_check_urdf.txt` and `reports/evidence/task1_model_gz_sdf.txt`.
- **Task 2 World (5 Marks): PASS**
  - World file: `warehouse.world` with ODE at 500 Hz (`max_step_size = 0.002 s`).
  - Storage rack aisles: `storage_rack_a1`, `storage_rack_a2`, `storage_rack_b1`, `storage_rack_b2`.
  - Named stations: `loading_zone` (Receiving, at $4.0, 6.5$) and `delivery_zone` (Packaging, at $-4.0, -6.5$).
  - Obstacles: `column_center_1`, `docking_station_cart`, `pallet_stack_1`, `obstacle_staging_crate` (4 distinct obstacles).
  - Motion demo script: `scripts/motion_demo.sh` commanding forward (3s), turn (3s), stop.
  - Evidence: `reports/evidence/task2_motion_demo.txt` logging exact ground-truth poses from `/odom`.
- **Task 3 Sensors (5 Marks): PASS**
  - LiDAR (`/scan`, 20 Hz, 360°, elevated standoff pedestal at $z = +0.32\text{ m}$, zero body clipping).
  - IMU (`/imu/data`, 100 Hz, 9-DOF at structural CoG).
  - Camera (`/camera/image_raw`, `/camera/camera_info`, 10 Hz, 86° FOV).
  - Measured rates: `/scan` = 20.03 Hz, `/imu/data` = 99.87 Hz, `/camera/image_raw` = 10.00 Hz.
  - Evidence: `reports/evidence/task3_sensors_hz.txt`, `task3_sensors_info.txt`, `task3_scan_sample.txt`, `task3_imu_sample.txt`, `task3_camera_info_sample.txt`, `reports/evidence/sensor_coverage_top_view.svg`.
- **Task 4 TF/Odom/RViz (4 Marks): PASS**
  - Single source of truth for transforms enforced: Gazebo diff-drive plugin alone owns `odom -> base_footprint`; EKF disabled for assignment run; `static_transform_publisher` publishes `map -> odom` static identity transform; `robot_state_publisher` owns fixed joints. Zero conflicting publishers on `/tf`.
  - Saved RViz configuration: `agv_bringup/config/agv.rviz` and `agv_description/config/agv.rviz`.
  - Evidence: `reports/evidence/tf_tree.pdf`, `reports/evidence/tf_tree.png`, `reports/evidence/a1_tf_publishers.txt`, `reports/evidence/task4_tf2_echo_odom_base_footprint.txt`, `reports/evidence/task4_tf2_echo_base_link_laser.txt`, `reports/evidence/task4_odom_sample.txt`.
- **Task 5 Engineering Discussion (2 Marks): PASS**
  - Covered in `reports/ASSIGNMENT_02_REPORT.md` (physics assumptions, discrepancies from Assignment #01, sensor limitations, readiness for SLAM/Nav2).
- **Deliverables:**
  - Full Report Draft: `reports/ASSIGNMENT_02_REPORT.md`.
  - 3-5 Minute Video Script: `reports/VIDEO_DEMO_SCRIPT.md`.

## Phase B: Errata & Technical Audit Fixes (B1 to B11) - STATUS: PASS
- **B1 (Viva Q1 Answer):** Fixed claim that wheel slip "only affects estimate for 20ms". Clarified that velocity integration in the filter accumulates slip into pose drift, bounded strictly by AMCL global `map->odom` updates and IMU gyro yaw constraint.
- **B2 (EKF Configuration):** Updated `agv_navigation/config/ekf.yaml`. Fuses wheel encoder $v_x, v_{yaw}$ only ($v_y$ removed for non-holonomic mobile base). Fuses IMU gyro $v_{yaw}$ only ($a_x$ removed due to caster floor impact noise; magnetometer absolute yaw omitted due to indoor steel rack distortion). Justified every boolean state.
- **B3 (MPPI Controller Specifications):** Reconciled across all documentation and configs. Nav2 MPPI controller runs at `controller_frequency: 20.0 Hz` with 400 rollouts over a 45-step ($2.25\text{ s}$) horizon (`model_dt: 0.05 s`).
- **B4 (Smac Planner Clarification):** Replaced false claim that Smac 2D is Hybrid-A*/Dubins. Clarified that `SmacPlanner2D` is 2D grid $A^*$ (8-connected) over the costmap, while `SmacPlannerHybrid` provides Hybrid-A*.
- **B5 (ISO 3691-4 Safety Standard Claims):** Corrected fixed 2.0m claim. Noted that ISO 3691-4 specifies performance-based stopping distances; YOLO is an advisory semantic convenience layer; actual safety is provided by certified safety LiDAR protective fields wired to motor contactors.
- **B6 ("Zero Re-Engineering" Overclaim):** Softened claim to "Architecture and topic interfaces are preserved for physical hardware deployment", documenting real-world requirements (ros2_control hardware interface, micro-ROS bridge, extrinsic calibration, covariance retuning).
- **B7 (Python GUI/GIL & E-Stop Claims):** Removed unmeasured timing claims. Clarified that Category 0 Emergency Stop is a physical hardware circuit cutting motor power, while the GUI provides software pause commands.
- **B8 (System Memory Footprint):** Corrected unprofiled claims to "Estimated system memory footprint (2.5 to 3.5 GB RSS for full multi-node stack)".
- **B9 (Sim Realism Node `sim_realism_node.py`):** Fixed wheel mismatch to affect odometry dead-reckoning feedback instead of commanding fictitious angular velocities. Deep copies messages before mutating. Corrected battery model to standard 8S LiFePO4 range ($20.0\text{ V}$ cutoff to $29.2\text{ V}$ full, $25.6\text{ V}$ nominal).
- **B10 (YOLO + LiDAR Azimuth Fusion Node `yolo_lidar_fusion_node.py`):** Transformed LiDAR rays into optical camera frame using extrinsic translations ($0.11\text{ m}$ forward offset). Implemented Euclidean range clustering and bounding box angular extent overlap matching. Added monocular distance cross-check and sensor disparity flagging.
- **B11 (Perception Speed Scale Integration):** Documented semantic speed scale architecture interfacing with `nav2_collision_monitor` and velocity smoother.

---

