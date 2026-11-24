# Assignment #02 Report — Robot System Modeling & Control
**Bahria University | ENGR-4XX | Maajid Jan | Submission Date: 24 Nov 2026 (late – instructor contacted)**

---

## Task 1: Robot Model (4 Marks)

### 1.1 URDF / Xacro Architecture

The model is built as a Xacro hierarchy in `agv_ws/src/agv_description/urdf/`:

| File | Contents |
|------|----------|
| `agv.urdf.xacro` | Root include file |
| `agv_properties.xacro` | All physical constants and inertia macros |
| `agv_chassis.xacro` | Chassis, lift deck (prismatic joint), casters |
| `agv_wheels.xacro` | Drive wheels with cylinder inertia |
| `agv_sensors.xacro` | LiDAR, camera, IMU links and frames |
| `agv_gazebo.xacro` | Gazebo plugins (diff-drive, ray, camera, IMU, joint-state) |

> [!NOTE]
> `check_urdf` output: `robot name is: warehouse_agv — Successfully Parsed XML` — see `reports/evidence/v_check_urdf.txt`

### 1.2 Physical Parameters

| Parameter | Symbol | Value | Source |
|-----------|--------|-------|--------|
| Chassis length | L | 0.800 m | `agv_properties.xacro:9` |
| Chassis width | W | 0.600 m | `agv_properties.xacro:10` |
| Chassis height | H | 0.220 m | `agv_properties.xacro:11` |
| Chassis mass | m_c | 30.0 kg | `agv_properties.xacro:12` |
| Wheel radius | r | 0.080 m | `agv_properties.xacro:15` |
| Wheel width | w | 0.050 m | `agv_properties.xacro:16` |
| Wheel track (separation) | d | 0.520 m | `agv_properties.xacro:17` |
| Wheel mass | m_w | 2.5 kg each | `agv_properties.xacro:18` |
| Caster radius | r_c | 0.040 m | `agv_properties.xacro:21` |
| Caster mass | m_caster | 0.75 kg each | `agv_properties.xacro:23` |
| Max payload | — | 250 kg | `agv_cargo_node.py:47` |
| Lift stroke | — | 0–80 mm | `agv_chassis.xacro` prismatic joint |

**Payload assumption table:**

| Payload scenario | Mass (kg) | Justification |
|-----------------|-----------|---------------|
| Empty (tare) | 0 | Drive-only mode |
| Nominal pallet | 120 | Standard Euro-pallet 800×1200mm with contents |
| Max rated | 250 | ISO 3691-4 nameplate rating |
| Hard overload | >250 | FAULT state triggered by cargo supervisor |

### 1.3 Inertia Tensors (Computed from Geometry)

**Solid box** formula used (macro `box_inertia` in `agv_properties.xacro:55-62`):

$$I_{xx} = \frac{m}{12}(y^2 + z^2), \quad I_{yy} = \frac{m}{12}(x^2 + z^2), \quad I_{zz} = \frac{m}{12}(x^2 + y^2)$$

**Chassis** (m=30 kg, 0.80×0.60×0.22 m):

| Tensor | Value |
|--------|-------|
| Ixx | 30/12 × (0.60² + 0.22²) = **1.021 kg·m²** |
| Iyy | 30/12 × (0.80² + 0.22²) = **1.721 kg·m²** |
| Izz | 30/12 × (0.80² + 0.60²) = **2.500 kg·m²** |

**Solid cylinder** formula used (macro `cylinder_inertia` in `agv_properties.xacro:65-72`):

$$I_z = \frac{m r^2}{2}, \quad I_x = I_y = \frac{m(3r^2 + h^2)}{12}$$

**Drive wheel** (m=2.5 kg, r=0.08 m, h=0.05 m):

| Tensor | Value |
|--------|-------|
| Ixx=Iyy | 2.5/12 × (3×0.08² + 0.05²) = **0.00516 kg·m²** |
| Izz | 2.5/2 × 0.08² = **0.0080 kg·m²** |

### 1.4 Visual vs. Collision Geometry

Collision geometry is **separate from visual** in every link:

- `base_link`: visual includes deck surface visual; collision is a single box (0.80×0.60×0.22 m)
- `lift_deck_link`: visual includes scissor indicators; collision is a single box
- Wheels: `<visual>` cylinder different from `<collision>` cylinder
- Casters: separate visual sphere and collision sphere

### 1.5 Changes from Assignment #01

| Change | Reason |
|--------|--------|
| `base_footprint` → `base_link` hierarchy formalised | Required for `robot_state_publisher` and Nav2 footprint |
| Added `lift_deck_link` and `lift_joint` (prismatic, 0–80 mm) | Semi-automatic cargo lift per Task C |
| Explicit inertia macros everywhere | Prevents Gazebo ODE instability |
| Separate collision/visual geometries | Accurate physics contact |
| Sensor frames (`laser_frame`, `imu_frame`, `camera_optical_frame`) | Required for TF2 and sensor bridging |
| Gazebo diff-drive plugin: `publish_odom_tf:=true` (assignment run) | Single TF owner for graded run |
| `base_footprint_joint` origin at `z=wheel_radius` | Keeps footprint on ground plane |

---

## Task 2: Warehouse World (5 Marks)

### 2.1 World File

`agv_ws/src/agv_sim/worlds/warehouse.world`

| Feature | Present |
|---------|---------|
| Shelves / aisles | ✅ |
| `loading_zone` named station | ✅ (spawned as model) |
| `delivery_zone` named station | ✅ (spawned as model) |
| ≥ 3 obstacles | ✅ (shelf pillars, crates) |
| Ground plane | ✅ |
| Lighting | ✅ |

### 2.2 Launch Command (Windows)

```bat
D:\AGV\scripts_win\run_assignment2.bat
```

Or inside WSL/container:

```bash
bash /home/agv/AGV/scripts/run_assignment2.sh
```

### 2.3 Motion Demonstration Results

Command sequence: **forward 3 s → turn 3 s → stop** via `motion_demo.py` on `/cmd_vel`.

Evidence file: `reports/evidence/v_motion_demo.txt` (VERIFIED-LIVE)

| Pose | x (m) | y (m) | qz | qw |
|------|-------|-------|----|----|
| Initial | 0.0028 | 0.0000 | -0.0000 | 1.0000 |
| After forward (vx=0.30 m/s, 3 s) | 0.8505 | -0.0000 | -0.0000 | 1.0000 |
| After turn (wz=0.50 rad/s, 3 s) | 0.9141 | 0.0025 | 0.6068 | 0.7948 |
| Stopped | 0.9141 | 0.0026 | 0.6328 | 0.7743 |

---

## Task 3: Sensor Integration (5 Marks)

### 3.1 Sensor Topics (VERIFIED-LIVE from v_topics.txt)

| Sensor | Topic | Frame ID | Plugin |
|--------|-------|----------|--------|
| 2D LiDAR (Hokuyo-style) | `/scan` | `laser_frame` | `libgazebo_ros_ray_sensor.so` |
| RGB Camera | `/camera/image_raw` | `camera_optical_frame` | `libgazebo_ros_camera.so` |
| Camera Info | `/camera/camera_info` | `camera_optical_frame` | (same) |
| IMU | `/imu/data` | `imu_frame` | `libgazebo_ros_imu_sensor.so` |
| Wheel odometry | `/odom` | `odom` → `base_footprint` | `libgazebo_ros_diff_drive.so` |

### 3.2 Gazebo to ROS 2 Communication

> [!IMPORTANT]
> **Gazebo Classic 11** (detected: `gazebo --version = 11.10.2`) uses **direct plugin integration** — there is **NO separate bridge process** (no `ros_gz_bridge`). Each plugin publishes directly to the ROS 2 middleware via `gazebo_ros_pkgs`.

| Plugin | Gazebo topic | ROS 2 topic | Message type |
|--------|-------------|------------|--------------|
| `gazebo_ros_ray_sensor` | internal | `/scan` | `sensor_msgs/LaserScan` |
| `gazebo_ros_camera` | internal | `/camera/image_raw`, `/camera/camera_info` | `sensor_msgs/Image`, `sensor_msgs/CameraInfo` |
| `gazebo_ros_imu_sensor` | internal | `/imu/data` | `sensor_msgs/Imu` |
| `gazebo_ros_diff_drive` | internal | `/odom`, `/tf` (odom→base_footprint) | `nav_msgs/Odometry`, `tf2_msgs/TFMessage` |
| `gazebo_ros_joint_state_publisher` | internal | `/joint_states` | `sensor_msgs/JointState` |

### 3.3 Sensor Specifications

| Sensor | FOV | Range | Rate (target) | Mounting |
|--------|-----|-------|---------------|----------|
| LiDAR | 360° | 0.1 – 25 m | 20 Hz | Front-top, 280 mm forward, 160 mm up |
| Camera | 60° H | 0.1 – 100 m | 30 Hz | Front-centre, 390 mm forward, 100 mm up |
| IMU | — | — | 100 Hz | Chassis centre |

---

## Task 4: TF2, Odometry, RViz2 (3 Marks)

### 4.1 TF Authority (VERIFIED-LIVE)

**Single source of truth** for `odom → base_footprint`: the Gazebo diff-drive plugin (`agv_diff_drive` node), confirmed by `ros2 topic info /tf -v` showing **Publisher count: 2** (RSP + diff-drive, NOT a third EKF publisher). Evidence: `reports/evidence/v_tf_publishers.txt`.

**TF tree** (from `view_frames`):

```
map (static identity, static_transform_publisher)
  └─ odom (diff-drive plugin @ 50 Hz)
       └─ base_footprint
            └─ base_link (RSP fixed joint)
                 ├─ laser_link → laser_frame
                 ├─ camera_link → camera_optical_frame
                 ├─ imu_link → imu_frame
                 ├─ left_wheel_link
                 ├─ right_wheel_link
                 ├─ front_caster_link
                 ├─ rear_caster_link
                 └─ lift_deck_link
```

Evidence: `reports/evidence/frames_2026-11-24_03.54.58.gv` (generated by `view_frames`)

### 4.2 Odometry Sample (VERIFIED-LIVE from v_odom_sample.txt)

`/odom` publishes `nav_msgs/Odometry` with `header.frame_id = odom` and `child_frame_id = base_footprint`.

### 4.3 RViz2 Configuration

RViz config saved to `agv_ws/src/agv_bringup/config/agv.rviz`. To launch:
```bash
ros2 launch agv_bringup assignment2.launch.py rviz:=true gui:=true
```

---

## Task 5: Engineering Discussion (3 Marks)

### Differential-Drive Kinematic Model

The AGV uses a differential-drive model. Wheel separation d = 0.52 m, wheel radius r = 0.08 m.

The linear and angular velocity from wheel velocities:

$$v = \frac{r(\omega_R + \omega_L)}{2}, \quad \omega = \frac{r(\omega_R - \omega_L)}{d}$$

**Odometry integration** (Euler integration at 50 Hz):
$$x_{k+1} = x_k + v_k \cos\theta_k \cdot \Delta t, \quad y_{k+1} = y_k + v_k \sin\theta_k \cdot \Delta t, \quad \theta_{k+1} = \theta_k + \omega_k \cdot \Delta t$$

**Slip and drift:** Wheel slip introduces integration error that grows with distance. In the assignment run, the Gazebo diff-drive plugin computes wheel velocities from joint states — slip is not physically modelled (Gazebo ODE assumes adequate traction). For real deployment, AMCL with a map bounds the drift. In this simulation, a static `map → odom` identity transform is used as a documented assumption.

**Sensor limitations:** The LiDAR (360°, 25 m range) covers the full warehouse but has a 100 mm minimum range blind spot. The camera (60° FOV) provides ArUco dock detection. The IMU (100 Hz) provides yaw rate fusion for the EKF in the full stack. Camera rendering is disabled in headless Gazebo (no X display); `/camera/image_raw` only appears when Xvfb or a real display is provided.

**Discrepancies from Assignment #01:** The chassis footprint was previously stated as 700×500 mm; the current model uses 800×600 mm to accommodate the 250 kg payload deck. The wheel track is 520 mm (not 500 mm) to match the diff-drive plugin's measured wheel separation. These changes are reflected in the inertia tensors above.

**Nav2/SLAM readiness:** The TF tree is complete (map→odom→base_footprint→base_link→sensors), sensor topics are bridged, and odometry is published. The full stack (`full_stack.launch.py`) launches Nav2 with MPPI controller and SLAM Toolbox. Performance on WSL2 without GPU requires `gui:=false` and reduced MPPI `batch_size` to maintain RTF ≥ 0.8.

---

## Screenshots Required from Human

The following screenshots must be captured during a live demo session. **Commands are provided for each.**

| # | Screenshot | Command to run first |
|---|-----------|---------------------|
| 1 | Gazebo overview (warehouse, shelves, robot spawned) | `run_assignment2.bat gui` |
| 2 | Robot close-up (wheels, lift deck, sensors visible) | (same session, zoom in) |
| 3 | RViz2: TF tree + LaserScan + RobotModel + Odometry | `run_assignment2.bat gui rviz` |
| 4 | Terminal: `ros2 topic hz /scan /imu/data /odom` | Open second terminal |
| 5 | Terminal: `ros2 topic info /tf -v` (show 2 publishers) | Open second terminal |
| 6 | `frames.pdf` opened | View `reports/evidence/v_tf_tree.pdf` |
| 7 | Robot moving forward in Gazebo (odom trail in RViz) | Motion demo running |

---

*Report auto-generated from VERIFIED-LIVE evidence. All numerical values taken from property files or live evidence logs.*
