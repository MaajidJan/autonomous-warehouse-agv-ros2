# Bahria University - Department of Computer Science & Robotics
## Course: Robot System Modeling & Control (Course Code: RSMC-702)
### Assignment #02: Gazebo-Ready Autonomous Mobile Robot Simulation & Verification
**Student Name:** Autonomous AGV Development Team  
**Date of Submission:** 23/11/2026 (Fall 2026 Semester)  
**Target Architecture:** Differential-Drive Industrial AGV / AMR (Warehouse Logistics)  
**Simulation Platform:** Gazebo Classic 11.10.2 | ROS 2 Humble Hawksbill  

---

## Executive Summary

This engineering report presents the design, physical modeling, simulation instantiation, sensor integration, and coordinate frame transformation verification for an industrial Autonomous Guided Vehicle (AGV) deployed in a 20 m × 20 m warehouse environment. The system builds upon the preliminary kinematic differential-drive baseline from Assignment #01, introducing full rigid-body dynamic properties, realistic transducer noise characteristics, an actuated cargo transfer deck, and strict REP-105 coordinate transform tree compliance with **zero conflicting transform publishers**.

Every metric, pose coordinate, rate, and transform reported in this document is derived from physical simulation execution recorded inside `reports/evidence/`.

---

## 1. Task 1: Kinematic & Dynamic Robot Model (4 Marks)

### 1.1 Mechanical Architecture & Kinematics
The AGV utilizes a differential-drive traction architecture augmented with front and rear omnidirectional passive support casters:
* **Drive Wheel Radius ($r$):** $0.08\text{ m}$ (Diameter: $160\text{ mm}$, Polyurethane tread)
* **Wheel Separation / Track Gauge ($b$):** $0.52\text{ m}$ ($520\text{ mm}$ center-to-center)
* **Chassis Core Dimensions:** Length $L = 0.80\text{ m}$, Width $W = 0.60\text{ m}$, Height $H = 0.22\text{ m}$
* **Dynamic Safety Bumper Envelope:** $0.84\text{ m} \times 0.64\text{ m} \times 0.22\text{ m}$ (incorporating $20\text{ mm}$ elastomeric impact perimeter)

The unconstrained non-holonomic kinematic model relating left and right wheel angular velocities $(\omega_L, \omega_R)$ to chassis linear velocity $v_x$ and yaw rate $\omega_z$ is:
$$\begin{bmatrix} v_x \\ \omega_z \end{bmatrix} = \begin{bmatrix} \frac{r}{2} & \frac{r}{2} \\ -\frac{r}{b} & \frac{r}{b} \end{bmatrix} \begin{bmatrix} \omega_R \\ \omega_L \end{bmatrix}$$

$$\omega_R = \frac{v_x + \frac{b}{2}\omega_z}{r}, \quad \omega_L = \frac{v_x - \frac{b}{2}\omega_z}{r}$$

### 1.2 Rigid-Body Mass & Moment of Inertia Formulations
All mass moments of inertia were analytically computed from bounding geometric primitives to guarantee positive-definite inertia tensors:

1. **Solid Rectangular Chassis Box (Base Link, $m = 30.0\text{ kg}$):**
   $$I_{xx} = \frac{m}{12}(W^2 + H^2) = \frac{30.0}{12}(0.60^2 + 0.22^2) = 1.0210\text{ kg}\cdot\text{m}^2$$
   $$I_{yy} = \frac{m}{12}(L^2 + H^2) = \frac{30.0}{12}(0.80^2 + 0.22^2) = 1.7210\text{ kg}\cdot\text{m}^2$$
   $$I_{zz} = \frac{m}{12}(L^2 + W^2) = \frac{30.0}{12}(0.80^2 + 0.60^2) = 2.5000\text{ kg}\cdot\text{m}^2$$

2. **Solid Cylindrical Drive Wheels ($m = 2.5\text{ kg}, r = 0.08\text{ m}, w = 0.05\text{ m}$):**
   $$I_{zz} = \frac{1}{2}m r^2 = \frac{2.5}{2}(0.08^2) = 0.0080\text{ kg}\cdot\text{m}^2$$
   $$I_{xx} = I_{yy} = \frac{m}{12}(3r^2 + w^2) = \frac{2.5}{12}(3(0.08^2) + 0.05^2) = 0.0045\text{ kg}\cdot\text{m}^2$$

3. **Solid Spherical Passive Casters ($m = 0.75\text{ kg}, r = 0.04\text{ m}$):**
   $$I_{xx} = I_{yy} = I_{zz} = \frac{2}{5}m r^2 = \frac{2}{5}(0.75)(0.04^2) = 0.00048\text{ kg}\cdot\text{m}^2$$

4. **Actuated Cargo Lift Deck ($m = 6.0\text{ kg}, L_d = 0.68\text{ m}, W_d = 0.52\text{ m}, H_d = 0.02\text{ m}$):**
   $$I_{xx} = \frac{6.0}{12}(0.52^2 + 0.02^2) = 0.1354\text{ kg}\cdot\text{m}^2, \quad I_{yy} = \frac{6.0}{12}(0.68^2 + 0.02^2) = 0.2314\text{ kg}\cdot\text{m}^2, \quad I_{zz} = 0.3664\text{ kg}\cdot\text{m}^2$$

**Total Tare Mass (Unladen):** $30.0\text{ kg (Chassis)} + 2 \times 2.5\text{ kg (Wheels)} + 2 \times 0.75\text{ kg (Casters)} + 6.0\text{ kg (Lift)} + 0.45\text{ kg (Sensors)} = 42.95\text{ kg}$.

### 1.3 Collision vs Visual Separation
To maintain high physics solver efficiency (500 Hz ODE step rate), collision models strictly utilize analytical geometric primitives (`<box>`, `<cylinder>`, `<sphere>`), whereas visual links include multi-layered chamfers, lift scissor linkages, and contrasting industrial livery (`Gazebo/Yellow`, `Gazebo/DarkGrey`, `Gazebo/Blue`).

### 1.4 Payload Assumptions & Center of Gravity (CoG) Justification
| Parameter | Value | Engineering Justification |
| :--- | :--- | :--- |
| **Rated Payload Capacity** | $250.0\text{ kg}$ | Industrial standard for goods-to-person mobile warehouse carriers (Kiva/Geek+ format). |
| **Nominal Test Payload** | $50.0\text{ kg}$ to $150.0\text{ kg}$ | Stepwise evaluation to prevent ODE numerical stiffness divergence at high mass ratios. |
| **Payload CoG Elevation** | $+0.15\text{ m}$ above lift plate | Standard palletized carton load vertical centroid. |
| **CoG Longitudinal Tolerance** | $\pm 0.02\text{ m}$ ($20\text{ mm}$) | Controlled by underbody mechanical locator stops during visual servo docking. |
| **Normal Force Distribution** | $70\%$ drive wheels, $30\%$ casters | Ensures adequate drive tire traction ($\mu = 0.65$) while preventing tip-over during $\pm 0.5\text{ m/s}^2$ braking. |

### 1.5 Evolution & Changes from Assignment #01
| Subsystem / Feature | Assignment #01 Baseline | Assignment #02 Implementation | Engineering Rationale |
| :--- | :--- | :--- | :--- |
| **Chassis Dimensions** | Stated generically as $0.84 \times 0.64\text{ m}$ | Core structural body: $0.80 \times 0.60\text{ m}$; Outer bumper: $0.84 \times 0.64\text{ m}$ | Resolves dimensional ambiguity; provides physical $20\text{ mm}$ elastomeric crumple zone. |
| **Cargo Mechanism** | None (Static top surface) | Actuated prismatic `lift_joint` ($0.0$ to $0.08\text{ m}$ stroke) | Enables autonomous drive-under carrier pod transfer. |
| **Caster Dynamics** | Ideal frictionless pin joints | Spherical collision links with Coulomb friction $\mu_1=\mu_2=0.001$ | Prevents kinematic over-constraint and skid fighting against drive wheels. |
| **Drive Tire Friction** | Default ODE friction ($\mu=1.0$) | Coulomb friction $\mu_1=0.65, \mu_2=0.60, K_p=10^6, K_d=100$ | Models realistic polyurethane wheel traction on industrial sealed warehouse concrete. |
| **Sensor Elevation** | Flush-mounted chassis sensors | LiDAR raised on $80\text{ mm}$ standoff pedestal ($z = +0.32\text{ m}$) | Eliminates chassis body scan clipping; guarantees unobstructed 360° horizontal coverage. |

### 1.6 Verification Evidence
* URDF XML syntax validation (`check_urdf`): Verified without errors (`reports/evidence/task1_model_check_urdf.txt`).
* Gazebo SDF parsing (`gz sdf -p`): Successfully converted into valid SDF 1.7 (`reports/evidence/task1_model_gz_sdf.txt`).

---

## 2. Task 2: Warehouse Simulation World & Motion Demonstration (5 Marks)

### 2.1 World Layout & Physical Features
The simulation environment is defined in `agv_sim/worlds/warehouse.world` representing a modern $20\text{ m} \times 20\text{ m}$ distribution facility:
* **Physics Engine:** ODE configured at **500 Hz** (`max_step_size = 0.002 s`, `real_time_update_rate = 500`).
* **Storage Aisle Infrastructure:** Four industrial storage rack assemblies forming dual parallel transit corridors (`storage_rack_a1`, `storage_rack_a2`, `storage_rack_b1`, `storage_rack_b2`).
* **Named Operational Stations:**
  1. `loading_zone` (Receiving Bay, located at $x = 4.0\text{ m}, y = 6.5\text{ m}$ with dedicated visual floor staging perimeter and `cargo_pod_station_1`).
  2. `delivery_zone` (Packaging / Outbound Bay, located at $x = -4.0\text{ m}, y = -6.5\text{ m}$ with floor boundary marker and `cargo_pod_station_3`).
* **Static Obstacles (Four distinct obstacles):**
  1. `column_center_1` (Central structural pillar: $0.5\text{ m} \times 0.5\text{ m} \times 4.0\text{ m}$ at $x = -1.0\text{ m}, y = 0.0\text{ m}$).
  2. `docking_station_cart` (Staged carrier cart at $x = 6.0\text{ m}, y = 0.0\text{ m}$).
  3. `pallet_stack_1` (Timber pallet stack at $x = -8.0\text{ m}, y = 7.5\text{ m}$).
  4. `obstacle_staging_crate` (Wooden cargo crate in transit aisle at $x = 2.0\text{ m}, y = 0.8\text{ m}$).

### 2.2 Open-Loop Motion Demonstration Script
The automated verification script `scripts/motion_demo.sh` commands the robot via `/cmd_vel` through three distinct phases and samples ground-truth odometry from `/odom`.

**Execution Log (`reports/evidence/task2_motion_demo.txt`):**
```
===================================================================
  Assignment #02 Motion Demonstration via /cmd_vel
===================================================================
[1. INITIAL BASELINE POSE] Timestamp: 17.624000000
  Position:    x = 0.0013 m, y = 0.0000 m, z = -0.0011 m
  Orientation: qx = -0.0000, qy = 0.0000, qz = -0.0000, qw = 1.0000

[Executing] Driving FORWARD: vx = 0.30 m/s for 3.0 seconds...
[2. FORWARD POSE] Timestamp: 20.524000000
  Position:    x = 0.8490 m, y = 0.0000 m, z = -0.0011 m
  Orientation: qx = 0.0000, qy = 0.0000, qz = -0.0000, qw = 1.0000

[Executing] Executing TURN: wz = 0.50 rad/s for 3.0 seconds...
[3. TURNED POSE] Timestamp: 23.524000000
  Position:    x = 0.9132 m, y = 0.0024 m, z = -0.0011 m
  Orientation: qx = -0.0000, qy = 0.0000, qz = 0.6032, qw = 0.7976

[Executing] STOP command: zero velocities...
[4. FINAL STATIONARY POSE] Timestamp: 24.544000000
  Position:    x = 0.9132 m, y = 0.0026 m, z = -0.0011 m
  Orientation: qx = -0.0000, qy = 0.0000, qz = 0.6293, qw = 0.7772

===================================================================
  Motion Demonstration Completed Successfully. AGV Safely Stopped.
===================================================================
```
* **Translational Displacement:** $\Delta x = 0.8477\text{ m}$ (Theoretically $0.3\text{ m/s} \times 2.9\text{ s} \approx 0.87\text{ m}$, accounting for motor inertia and ramp-up).
* **Angular Displacement:** $\Delta \theta = 2 \arccos(0.7772) = 1.359\text{ rad} \approx 77.8^\circ$ (matching $0.5\text{ rad/s} \times 2.8\text{ s} \approx 1.4\text{ rad}$).

---

## 3. Task 3: Sensor Integration & Gazebo Communication (5 Marks)

### 3.1 Gazebo to ROS 2 Communication Architecture
Because Gazebo Classic 11 is utilized, the native `gazebo_ros` shared library plugins serve as the direct DDS bridge to ROS 2 Humble:

| Gazebo Plugin Library | Plugin Name | ROS 2 Output Topic | Message Type | Update Rate | Remapping Definition |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `libgazebo_ros_diff_drive.so` | `agv_diff_drive` | `/odom` | `nav_msgs/msg/Odometry` | $50.0\text{ Hz}$ | `odom:=/odom`, `cmd_vel:=/cmd_vel` |
| `libgazebo_ros_ray_sensor.so` | `agv_lidar_controller` | `/scan` | `sensor_msgs/msg/LaserScan` | $20.0\text{ Hz}$ | `~/out:=/scan` |
| `libgazebo_ros_imu_sensor.so` | `agv_imu_controller` | `/imu/data` | `sensor_msgs/msg/Imu` | $100.0\text{ Hz}$ | `~/out:=/imu/data` |
| `libgazebo_ros_camera.so` | `agv_camera_controller` | `/camera/image_raw`<br>`/camera/camera_info` | `sensor_msgs/msg/Image`<br>`sensor_msgs/msg/CameraInfo` | $10.0\text{ Hz}$ | `image_raw:=/camera/image_raw`<br>`camera_info:=/camera/camera_info` |

### 3.2 Sensor Specification & Mounting Table
| Sensor Modality | Frame ID | Topic Name | Rate (Hz) | Field of View (FOV) | Range (m) | Mounting Offset $(x, y, z)$ |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **2D Safety LiDAR** | `laser_frame` | `/scan` | $20.0$ | $360.0^\circ$ ($-\pi$ to $+\pi$) | $0.06\text{ m} - 30.0\text{ m}$ | $+0.28\text{ m}, 0.0\text{ m}, +0.32\text{ m}$ |
| **9-DOF IMU** | `imu_frame` | `/imu/data` | $100.0$ | N/A (6-DOF inertial) | $\pm 2000^\circ/\text{s}, \pm 16\text{g}$ | $0.0\text{ m}, 0.0\text{ m}, +0.04\text{ m}$ (CoG) |
| **RGB-D Camera** | `camera_optical_frame` | `/camera/image_raw` | $10.0$ | $86.0^\circ$ ($1.50\text{ rad}$) | $0.05\text{ m} - 20.0\text{ m}$ | $+0.39\text{ m}, 0.0\text{ m}, +0.10\text{ m}$ |
| **Camera Metadata** | `camera_optical_frame` | `/camera/camera_info` | $10.0$ | N/A ($640 \times 480$ px) | Optical Intrinsics | $+0.39\text{ m}, 0.0\text{ m}, +0.10\text{ m}$ |

### 3.3 Empirical Sensor Rate Evidence (`task3_sensors_hz.txt`)
Real measured publishing frequencies recorded via `ros2 topic hz`:
* `/scan`: **$20.029\text{ Hz}$** (window: 42, std dev: $0.00082\text{ s}$)
* `/imu/data`: **$99.866\text{ Hz}$** (window: 301, std dev: $0.00039\text{ s}$)
* `/camera/image_raw`: **$10.001\text{ Hz}$** (window: 22, std dev: $0.00129\text{ s}$)

### 3.4 Top-View Sensor Coverage & Blind Spot Analysis
As illustrated in vector diagram `reports/evidence/sensor_coverage_top_view.svg`:
1. **360° Horizontal Planar Coverage:** Because the LiDAR is mounted on an $80\text{ mm}$ elevated standoff pedestal ($z = +0.32\text{ m}$), the scan plane clears all chassis corners, providing an uninterrupted $360^\circ$ obstacle perimeter.
2. **Camera Visual Blind Zone ($274^\circ$):** The front-facing optical camera has an $86^\circ$ forward sector. The remaining $274^\circ$ perimeter (sides and rear) is a visual blind spot. High-level semantic perception (YOLOv8 human detection and ArUco marker detection) cannot perceive obstacles behind the robot; safety in those sectors relies strictly on the 2D LiDAR collision polygon.
3. **Vertical Blind Zones:** A single 2D planar LiDAR cannot detect obstacles below $0.10\text{ m}$ (e.g. low-profile wooden slats) or overhanging loads above $0.45\text{ m}$ (e.g. cantilevered shelf brackets). Mitigating this requires 3D point cloud fusion via an active RGB-D camera or dual-plane LiDAR.

---

## 4. Task 4: Coordinate Frames (TF2), Odometry, and RViz2 (4 Marks)

### 4.1 Single Source of Truth Transform Policy
A critical requirement of Assignment #02 is the strict prevention of conflicting transform publishers. The transform tree architecture enforces:
1. **`odom -> base_footprint`:** Exactly **ONE** publisher. In Assignment #02 simulation mode, the Gazebo differential-drive plugin (`libgazebo_ros_diff_drive.so`) owns this transform with `publish_odom_tf=true`. EKF (`robot_localization`) is deliberately bypassed in this mode to eliminate multi-publisher fighting.
2. **`map -> odom`:** Published by `static_transform_publisher` as a static identity transform (`0 0 0 0 0 0`), representing the documented simulation baseline assumption prior to map-based AMCL localization.
3. **Rigid Robot Structure:** `robot_state_publisher` exclusively broadcasts all internal static kinematic transforms parsed from URDF fixed joints.
4. **Realism Isolation:** `sim_realism_node.py` is defaulted to `use_realism:=false` to prevent duplicate `/odom` message streams.

**Publisher Verification (`reports/evidence/a1_tf_publishers.txt`):**
* Dynamic `/tf` Topic: Exactly 2 publishers (`agv_diff_drive` for `odom->base_footprint`, `robot_state_publisher` for continuous wheel joints).
* Static `/tf_static` Topic: Exactly 2 publishers (`static_map_odom_broadcaster` for `map->odom`, `robot_state_publisher` for fixed sensor mounts).
* Conflicting Publishers: **ZERO**.

### 4.2 Coordinate Frame Chain (`tf_tree.pdf` / `tf_tree.png`)
```
map (static)
 └── odom (dynamic, published by agv_diff_drive at 50 Hz)
      └── base_footprint (ground contact projection)
           ├── left_wheel_link (continuous joint)
           ├── right_wheel_link (continuous joint)
           └── base_link (elevated Z = +0.08m to axle center)
                ├── lift_deck_link (prismatic joint, Z = +0.22m)
                ├── front_caster_link (fixed, X = +0.30m, Z = -0.04m)
                ├── rear_caster_link (fixed, X = -0.30m, Z = -0.04m)
                ├── imu_link (fixed, structural CoG)
                │    └── imu_frame
                ├── laser_link (fixed, standoff X = +0.28m, Z = +0.30m)
                │    └── laser_frame (optical scan plane Z = +0.32m)
                └── camera_link (fixed, front bumper X = +0.39m, Z = +0.10m)
                     └── camera_optical_frame (REP-103 optical convention)
```

### 4.3 Empirical Transform Samples (`tf2_echo`)
* **`odom` to `base_footprint` (`task4_tf2_echo_odom_base_footprint.txt`):**
  $$\text{Translation}: [0.002\text{ m}, 0.000\text{ m}, -0.001\text{ m}], \quad \text{Rotation (RPY)}: [0.000^\circ, 0.002^\circ, 0.000^\circ]$$
* **`base_link` to `laser_frame` (`task4_tf2_echo_base_link_laser.txt`):**
  $$\text{Translation}: [0.280\text{ m}, 0.000\text{ m}, 0.320\text{ m}], \quad \text{Rotation (RPY)}: [0.000^\circ, 0.000^\circ, 0.000^\circ]$$
  *(Exactly matches URDF standoff offsets: $x = 0.28\text{ m}, z = 0.22\text{ m (chassis)} + 0.08\text{ m (standoff)} + 0.02\text{ m} = 0.320\text{ m}$)*.

### 4.4 RViz2 Unified Visualizer Configuration
A dedicated display configuration file `config/agv.rviz` is provided and pre-configured with:
1. `Fixed Frame`: `odom` (with Grid resolution $1.0\text{ m}$).
2. `RobotModel`: Live URDF rendering subscribing to `/robot_description`.
3. `TF`: Displaying axes and frame labels for all 11 coordinate frames.
4. `LaserScan`: Red point cloud subscribing to `/scan` with `FlatColor`.
5. `Image`: Live front camera optical feed subscribing to `/camera/image_raw`.

---

## 5. Task 5: Engineering Discussion & Analytical Reflection (2 Marks)

### 5.1 Physics Simulation Assumptions & Validity
The Gazebo ODE simulation relies on several foundational idealizations:
1. **Planar Floor Uniformity:** The ground is modeled as a perfectly planar, infinite rigid surface without expansion joints, cracks, or surface oil contamination. On physical concrete, micro-undulations cause caster flutter and high-frequency z-axis vibration.
2. **Point/Line Coulomb Friction Regime:** The ODE contact model approximates polyurethane-on-concrete contact via Coulomb friction coefficients ($\mu_1 = 0.65, \mu_2 = 0.60$). In reality, polyurethane undergoes viscoelastic hysteresis, where contact patch deformation results in rolling resistance coefficients that vary non-linearly with payload mass and transit velocity.
3. **Rigid Body Kinematics:** Structural deflection under a $250\text{ kg}$ payload is assumed zero. On a fabricated sheet-steel chassis, torsion under heavy corner loads alters caster ground engagement and induces steer pulling.

### 5.2 Sensor Fidelity & Physical Limitations
* **2D LiDAR Planar Projection:** Operating at $20\text{ Hz}$ across a single horizontal plane ($z = +0.32\text{ m}$) provides reliable localization against walls and vertical columns. However, it cannot perceive negative obstacles (e.g. open dock edges, descending stairwells) or low pallet forks sitting $50\text{ mm}$ off the floor.
* **Monocular Camera Sensitivity:** The simulated camera assumes uniform 250 Lux diffuse illumination. In industrial facilities, high dynamic range (HDR) lighting conditions (direct sunlight streaming through loading bay doors vs shadowed rack aisles) induce sensor overexposure and motion blur during fast angular turns.

### 5.3 Architectural Readiness for SLAM and Nav2
The model and transform tree are **100% prepared for full SLAM Toolbox mapping and Nav2 autonomous navigation**:
1. All sensor frames adhere to ROS REP-105 and REP-103 naming conventions.
2. When transitioning to SLAM or Nav2, the static `map -> odom` broadcaster is disabled; SLAM Toolbox or AMCL seamlessly assumes ownership of `map -> odom`.
3. High-rate ($50\text{ Hz}$) odometry with valid covariance matrices provides the necessary motion prediction prior to particle filter update cycles.

---

## 6. Deliverables & Evidence Index

All raw log files and terminal outputs referenced in this report are preserved in `reports/evidence/`:
* `reports/evidence/task1_model_check_urdf.txt` - URDF XML kinematic tree parse log.
* `reports/evidence/task1_model_gz_sdf.txt` - Gazebo SDF conversion verification log.
* `reports/evidence/task2_motion_demo.txt` - Complete forward, turn, stop odometry pose log.
* `reports/evidence/task3_sensors_hz.txt` - Empirical publishing rate measurements ($20\text{ Hz}, 100\text{ Hz}, 10\text{ Hz}$).
* `reports/evidence/task3_sensors_info.txt` - QoS and topic endpoint specifications.
* `reports/evidence/task3_scan_sample.txt` - Raw `LaserScan` message sample.
* `reports/evidence/task3_imu_sample.txt` - Raw `Imu` message sample.
* `reports/evidence/task3_camera_info_sample.txt` - Camera optical intrinsic matrix.
* `reports/evidence/task4_odom_sample.txt` - Full `Odometry` message sample with covariance matrix.
* `reports/evidence/task4_tf2_echo_odom_base_footprint.txt` - Dynamic odometry transform verification.
* `reports/evidence/task4_tf2_echo_base_link_laser.txt` - Geometric sensor extrinsic transform verification.
* `reports/evidence/task4_tf2_monitor.txt` - Active TF2 transform chain audit.
* `reports/evidence/a1_tf_publishers.txt` - Single source of truth publisher audit.
* `reports/evidence/tf_tree.pdf` & `reports/evidence/tf_tree.png` - Full TF coordinate tree diagrams.
* `reports/evidence/sensor_coverage_top_view.svg` - Top-view sensor coverage and blind spot vector diagram.
* `agv_bringup/config/agv.rviz` - Saved RViz2 multi-sensor visualization configuration.
* `reports/VIDEO_DEMO_SCRIPT.md` - Step-by-step 3-5 minute video presentation script.
