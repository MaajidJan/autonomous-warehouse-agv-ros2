# System Architecture, Topics, TF2 Tree, Controllers & Algorithms

Complete developer reference for the **Autonomous Warehouse AGV** ROS 2 stack (`master` branch — verified Single-AGV system).

---

## 1. High-Level Node & Dataflow Graph

```text
[Gazebo 11 Physics (warehouse.world)]
   ├── /odom_raw (50 Hz) ──────────────────┐
   ├── /imu/data (100 Hz) ─────────────────┼──► [ekf_filter_node] ──► /odometry/filtered (50 Hz)
   │                                       │                       └── TF: odom -> base_footprint
   ├── /scan (20 Hz, 360° 2D LiDAR) ───────┼──► [amcl] ──────────────► TF: map -> odom, /amcl_pose
   │                                       ├──► [nav2_container] ────► /plan, /cmd_vel (20 Hz)
   │                                       └──► [yolo_lidar_fusion] ─► /perception/annotated_image
   ├── /camera/image_raw (10 Hz) ──────────────►   (OpenCV DIP +       /perception/lidar_rays
   │                                                YOLOv8 + LiDAR)    /perception/speed_scale
   ├── /joint_states (50 Hz) ──────────────────► [robot_state_publisher] ──► TF: chassis & sensors
   └── /lift_deck/contacts (50 Hz) ────────────► [agv_cargo_node] ───► /apply_joint_effort
                                                                       /agv/cargo_status
                                                                       /agv/payload_mass
                                                                       /agv/lift_height

[agv_mission_control_node (C++17 / Qt5)]
   ├── Subscribes: /map, /scan, /plan, /amcl_pose, /odometry/filtered, /tf,
   │               /perception/annotated_image, /perception/safety_zone_alert,
   │               /agv/cargo_status, /agv/payload_mass, /agv/lift_height
   └── Publishes / Actions: /cmd_vel, /initialpose, /emergency_stop, /agv/cargo_cmd,
                            Action /navigate_to_pose (Nav2)
```

---

## 2. ROS 2 Topics, Publishers & Subscribers

| Topic | Message Type | Rate | Publisher(s) | Subscriber(s) | Purpose |
|---|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | 20 Hz | `controller_server`, `agv_mission_control_node` | `agv_diff_drive` (Gazebo) | Body linear (`v`) & angular (`w`) velocity commands |
| `/odom_raw` | `nav_msgs/Odometry` | 50 Hz | `agv_diff_drive` (Gazebo) | `ekf_filter_node` | Raw wheel-encoder dead-reckoning odometry |
| `/imu/data` | `sensor_msgs/Imu` | 100 Hz | `agv_imu_controller` (Gazebo) | `ekf_filter_node` | 9-DOF angular velocity & linear acceleration |
| `/odometry/filtered` | `nav_msgs/Odometry` | 50 Hz | `ekf_filter_node` | `bt_navigator`, `controller_server`, `agv_mission_control_node` | EKF-fused low-drift odometry |
| `/scan` | `sensor_msgs/LaserScan` | 20 Hz | `agv_lidar_controller` (Gazebo) | `amcl`, `local_costmap`, `global_costmap`, `yolo_lidar_fusion_node`, `agv_mission_control_node`, `rviz2` | 360° 2D laser scan (`0.06–30.0 m`) |
| `/camera/image_raw` | `sensor_msgs/Image` | 10 Hz | `agv_camera_controller` (Gazebo) | `yolo_lidar_fusion_node`, `aruco_dock_node` | Front wide-angle RGB stream (`640×480`) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | 10 Hz | `agv_camera_controller` (Gazebo) | `yolo_lidar_fusion_node`, `aruco_dock_node` | Camera intrinsics (`fx, fy, cx, cy`) |
| `/map` | `nav_msgs/OccupancyGrid` | Latched | `map_server` | `amcl`, `global_costmap`, `agv_mission_control_node`, `rviz2` | Static warehouse map (`480×480 @ 0.05 m`) |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | ~1–2 Hz | `amcl` | `agv_mission_control_node` | Global map-frame pose estimate |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | Event | `agv_mission_control_node`, `rviz2` | `amcl` | Seeds AMCL particle filter at `(0, 0, 0)` |
| `/plan` | `nav_msgs/Path` | ~1 Hz | `planner_server` (Smac2D) | `controller_server`, `agv_mission_control_node`, `rviz2` | Collision-free global path |
| `/transformed_global_plan` | `nav_msgs/Path` | 20 Hz | `controller_server` | `rviz2` | Local pruned path segment |
| `/perception/annotated_image` | `sensor_msgs/Image` | 10 Hz | `yolo_lidar_fusion_node` | `agv_mission_control_node` | Camera feed with DIP/YOLO boxes & projected LiDAR points |
| `/perception/lidar_rays` | `visualization_msgs/Marker` | ~12 Hz | `yolo_lidar_fusion_node` | `rviz2` | 360° 3D `LINE_LIST` laser beam visualization |
| `/perception/speed_scale` | `std_msgs/Float32` | 10 Hz | `yolo_lidar_fusion_node` | `agv_mission_control_node` | Dynamic proximity speed scale (`0.0–1.0`) |
| `/perception/safety_zone_alert` | `std_msgs/Bool` | 10 Hz | `yolo_lidar_fusion_node` | `agv_mission_control_node` | Obstacle slowdown/brake alert flag |
| `/lift_deck/contacts` | `gazebo_msgs/ContactsState` | 50 Hz | `lift_deck_bumper` (Gazebo) | `agv_cargo_node` | Physical normal contact force load cell (`F_z / g`) |
| `/joint_states` | `sensor_msgs/JointState` | 50 Hz | `agv_joint_state_publisher` | `robot_state_publisher` | `lift_joint`, `left_wheel_joint`, `right_wheel_joint` positions |
| `/agv/cargo_cmd` | `std_msgs/String` | Event | `agv_mission_control_node` | `agv_cargo_node` | `LOAD`, `UNLOAD`, `CONFIRM_LIFT`, `CONFIRM_DROP`, `RESET_FAULT` |
| `/agv/cargo_status` | `std_msgs/String` | 10 Hz | `agv_cargo_node` | `agv_mission_control_node` | `IDLE`, `LIFTING`, `LOADED`, `LOWERING`, `FAULT` |
| `/agv/payload_mass` | `std_msgs/Float32` | 10 Hz | `agv_cargo_node` | `agv_mission_control_node` | Measured cargo mass in kg (`0–250 kg`) |
| `/agv/lift_height` | `std_msgs/Float32` | 10 Hz | `agv_cargo_node` | `agv_mission_control_node` | Prismatic lift stroke (`0.00 – 0.08 m`) |
| `/emergency_stop` | `std_msgs/Bool` | Event/30 Hz | `agv_mission_control_node` | `agv_mission_control_node` | Hard E-stop actuator isolation |

### ROS 2 Actions & Services
- **Action `/navigate_to_pose`** (`nav2_msgs/action/NavigateToPose`): Server = `bt_navigator`, Client = `agv_mission_control_node`, `cep_evaluator.py`.
- **Service `/apply_joint_effort`** (`gazebo_msgs/srv/ApplyJointEffort`): Used by `agv_cargo_node` to physically actuate `lift_joint`.
- **Service `/gazebo/model_states`** / **`/spawn_entity`**: Used for ground-truth evaluation and Task 4 dynamic unmapped obstacle injection.

---

## 3. REP-105 TF2 Transform Tree

Every transform has a **single authoritative broadcaster** (no dual-TF fighting):

```text
map
 └── odom                      (Broadcaster: amcl)
      └── base_footprint       (Broadcaster: ekf_filter_node; Gazebo publish_odom_tf=false)
           └── base_link       (Fixed: z = +0.08 m, wheel axis center)
                ├── left_wheel_link      (Continuous joint: y = +0.26 m)
                ├── right_wheel_link     (Continuous joint: y = -0.26 m)
                ├── lift_deck_link       (Prismatic joint: z = 0.20..0.28 m)
                ├── laser_link           (Fixed: x = +0.28 m, z = +0.33 m -> 0.41 m above floor)
                │    └── laser_frame     (Fixed: z = +0.02 m)
                ├── imu_link -> imu_frame (Fixed: z = +0.04 m)
                └── camera_link          (Fixed: x = +0.39 m, z = +0.10 m)
                     └── camera_optical_frame (Fixed: RPY = -pi/2, 0, -pi/2)
```

---

## 4. Controllers & Core Algorithms

| Subsystem | Package / Node | Algorithm & Key Parameters |
|---|---|---|
| **Kinematics** | `agv_description` / `libgazebo_ros_diff_drive.so` | Differential-drive model: $r = 0.08\text{ m}$, $L = 0.52\text{ m}$, $v = \frac{r}{2}(\omega_R + \omega_L)$, $\omega = \frac{r}{L}(\omega_R - \omega_L)$, max torque `25 N·m`, max accel `2.5 rad/s²`. |
| **State Estimation** | `robot_localization` (`ekf_filter_node`) | 2D Extended Kalman Filter (`50 Hz`) fusing `/odom_raw` (`vx, vy, vyaw`) + `/imu/data` (`yaw, vyaw, ax`). |
| **Global Localization** | `nav2_amcl` (`amcl`) | Adaptive Monte Carlo Localization (particle filter, `500–3000` particles, `likelihood_field` model, `max_beams=180`). |
| **Global Path Planner** | `nav2_smac_planner` (`SmacPlanner2D`) | 2D A* / Smac grid search over static + obstacle + inflation costmap (`inflation_radius = 0.55 m`, `cost_scaling_factor = 3.0`). |
| **Local Trajectory Controller** | `nav2_regulated_pure_pursuit_controller` (`FollowPath`) | Regulated Pure Pursuit at `20 Hz`: curvature $\kappa = 2 y_L / L_d^2$ with curvature-based linear slowdown and obstacle proximity scaling. |
| **Behavior Tree Executive** | `nav2_bt_navigator` | Coordinates `ComputePathToPose` → `FollowPath` with replanning and recovery behaviors. |
| **Vision + LiDAR Sensor Fusion** | `agv_perception` (`yolo_lidar_fusion_node`) | OpenCV HSV segmentation + morphological contour filtering + optional YOLOv8n (`ultralytics`), projected into camera optical frame and fused with 1D range-clustered `/scan` LiDAR azimuths (`< 1.5 ms/frame`). |
| **Physical Cargo Lift** | `agv_docking` (`agv_cargo_node`) | Closed-loop prismatic force control on `lift_joint` (`0–80 mm`) with Gazebo contact force load-cell verification (`0–250 kg`, overload & off-center CoG safety interlocks). |
| **Operator HMI** | `agv_mission_control` (`agv_mission_control_node`) | Native C++17/Qt5 GUI with dedicated `tf2_ros::Buffer` / `TransformListener` rendering 640-ray 360° LiDAR sweep, SLAM map, Nav2 paths, camera stream, and station dispatch at `30 Hz`. |
