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

---

