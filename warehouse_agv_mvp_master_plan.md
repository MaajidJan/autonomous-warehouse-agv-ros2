# Autonomous Warehouse AGV MVP: End-to-End Engineering Directive & Master Plan

**Document Version:** 1.1.0  
**Target Platform:** Differential-Drive Industrial AGV / AMR (Automated Guided Vehicle / Autonomous Mobile Robot)  
**Primary Execution Engine:** ROS 2 Humble Hawksbill on Linux (Ubuntu 22.04 LTS / WSL2 / Docker Container)  
**Simulation Platform:** Gazebo (Fortress / Garden / Classic 11)  
**Core Capabilities:** Line-free autonomous transport, dynamic obstacle avoidance, flexible docking without dedicated mechanical dockers, and semantic perception  

---

## Executive Summary & System Philosophy

Traditional Automated Guided Vehicles (AGVs) relied on physical lines (magnetic tape, reflective strips, or inductive floor wires) and rigid mechanical docking funnels. Modern AGVs and Autonomous Mobile Robots (AMRs) operate **entirely line-free and dock without dedicated mechanical dockers** by combining:
1. **Global Virtual Paths:** Collision-free 2D paths generated over an occupancy grid using the Nav2 Smac Planner 2D (8-connected grid A* search without kinematic constraints; kinematic and dynamic constraints are enforced downstream by the MPPI controller).
2. **Local Dynamic Trajectory Optimization:** Nav2 Model Predictive Path Integral (MPPI / MPC) controller that continuously optimizes wheel velocities across open spaces while respecting dynamic vehicle constraints and clearing obstacles.
3. **Multi-Rate Sensor Fusion:** Extended Kalman Filter (`robot_localization`) fusing high-frequency wheel encoders and 9-DOF IMU to maintain clean odometry despite wheel slippage and uneven concrete.
4. **Perception-Driven Safety & Semantic Costmaps:** Pre-trained edge AI (YOLOv8/v11) for real-time person/forklift detection feeding dynamic safety slow-down zones alongside 2D LiDAR costmaps.
5. **Flexible Multi-Scenario Docking:** Closed-loop visual and laser servoing (ArUco markers, 2D LiDAR shape matching, and 3D point cloud alignment) allowing the robot to dock with bare pallets, mobile shelf carts, roller conveyors, and low-profile floor charging pads without needing physical alignment funnels or fixed mechanical docking bays.

---

## 1. System Architecture & Tech Stack

```
+---------------------------------------------------------------------------------------+
|                                High-Level Applications                                |
|    +----------------------+  +-------------------------+  +----------------------+    |
|    |  Fleet / Task Queue  |  | Flexible Docking Server |  |  YOLO Perception     |    |
|    |                      |  | (ArUco / LiDAR PnP)     |  | (Safety Slowdown)    |    |
|    +----------+-----------+  +------------+------------+  +----------+-----------+    |
+---------------|---------------------------|--------------------------|----------------+
                |                           |                          |
+---------------v---------------------------v--------------------------v----------------+
|                             Nav2 Navigation Framework                                 |
|  +---------------------------------------------------------------------------------+  |
|  | Behavior Trees (NavigateToPose, DockUnderCart, DockConveyor, EmergencyRecovery) |  |
|  +---------------------------------------------------------------------------------+  |
|  | Global Planner: Smac Planner 2D (2D kinematic path over global costmap)         |  |
|  +---------------------------------------------------------------------------------+  |
|  | Local Controller: Nav2 MPPI / MPC Controller (Sampled trajectory optimization)  |  |
|  +---------------------------------------------------------------------------------+  |
|  | Costmap 2D (Global & Local): Static Map, Obstacle Layer, Inflation Layer        |  |
|  +---------------------------------------------------------------------------------+  |
|  | Localization: AMCL (Particle Filter) / SLAM Toolbox (Mapping mode)               |  |
+-------------------------------------------+-------------------------------------------+
                                            | /cmd_vel
+-------------------------------------------v-------------------------------------------+
|                             Sensor Fusion & State Estimation                           |
|  +---------------------------------------------------------------------------------+  |
|  | robot_localization (EKF): Fuses Wheel Odometry + 9-DOF IMU (/odom -> /base)     |  |
+-------------------------------------------+-------------------------------------------+
                                            | Micro-ROS / Serial / CAN
+-------------------------------------------v-------------------------------------------+
|                        Hardware & Microcontroller Interface                            |
|  +--------------------+  +--------------------------+  +--------------------------+   |
|  | Motor Controller   |  | Safety Hardware Relays   |  | BMS & Power Distribution |   |
|  | (PID Closed-Loop)  |  | (Dual-Channel E-Stop)    |  | (LiFePO4, Isolated Regs) |   |
+---------------------------------------------------------------------------------------+
```

### 1.1 Core Software Matrix
* **Host OS:** Windows 11 WSL2 (Ubuntu 22.04 LTS with WSLg enabled for GUI passthrough) or native Ubuntu 22.04.
* **Containerization:** Docker Engine 24.0+ with NVIDIA Container Toolkit for GPU acceleration.
* **Middleware:** ROS 2 Humble Hawksbill (DDS: CycloneDDS for deterministic local communication).
* **Simulation:** Gazebo Simulator (Fortress / Garden / Classic 11) using `ros_gz_sim` / `gazebo_ros2_control`.
* **Perception:** OpenCV 4.x (`cv2.aruco`), Ultralytics YOLOv8/v11 (ONNX Runtime / TensorRT backend).

---

## 2. Flexible Docking Architecture: Operating Without Dedicated Dockers

A major bottleneck in legacy warehouse automation was requiring proprietary, rigid mechanical docking stations with funnels and locking clamps. Modern AMRs (e.g., Amazon/Kiva, MiR, Fetch, Geek+, Quicktron, Otto Motors) dock flexibly against existing warehouse infrastructure.

### 2.1 The Four Real-World Flexible Docking Modalities

```
[Scenario A: Under-Cart / Under-Rack]      [Scenario B: In-Aisle Conveyor Transfer]
          +---------------+                         +-------------------+
          |  Mobile Rack  |                         | Automated Roller  |
          |  (Legs & Tag) |                         | Conveyor Station  |
          +---+-------+---+                         +---------+---------+
              |  Tag  |                                       | ArUco / Break-Beam
              |   v   |                                       v
         +----+-------+----+                             +----+----+
         |   AGV (Lift)    |                             |   AGV   | (Side Roller)
         +-----------------+                             +---------+

[Scenario C: Open Floor Pallet Drop]      [Scenario D: Flush-Mount Floor Charging]
          +---------------+
          |  Euro Pallet  |
          |  (Direct Floor|                               =========== Floor Level
          +---+-------+---+                              ---[ Copper Pad ]---
              ^       ^                                       ^
         LiDAR fork-pocket detect                             | Spring Pin Plunge
         +----+-------+----+                             +----+----+
         |   AGV / Forks   |                             |   AGV   |
         +-----------------+                             +---------+
```

#### Modality 1: Under-Cart / Under-Rack Drive-In & Lift (Amazon / Kiva / Geek+ Style)
* **Real-World Use Case:** Mobile shelving units, kitting carts, or modular tote racks stationed throughout the warehouse.
* **Hardware on the Target:** Standard 4-legged steel cart with an downward-facing or crossbar-mounted ArUco fiducial tag (or AprilTag). No mechanical funnels or tracks on the floor.
* **Docking Procedure:**
  1. Nav2 navigates the AGV to a virtual staging pose ~0.8 m in front of the cart opening.
  2. The forward/upward camera identifies the marker ID and computes the relative 3D pose (`x, y, yaw`).
  3. The docking controller drives the low-profile AGV directly between the cart legs ($< 25\text{ mm}$ side clearance).
  4. An onboard electric screw or scissor lift raises the top plate by 50 mm, lifting the entire rack off the ground.

#### Modality 2: Conveyor & Roller Transfer Station Alignment (MiR / Fetch Style)
* **Real-World Use Case:** Transferring totes or cardboard cartons between the AGV and a fixed gravity/powered roller conveyor.
* **Hardware on the Target:** Standard conveyor table with an edge-mounted high-contrast optical marker or dual reflective tape targets.
* **Docking Procedure:**
  1. The AGV navigates alongside or perpendicular to the conveyor end.
  2. Visual servoing locks onto the target marker to achieve $\pm 3\text{ mm}$ lateral and height alignment.
  3. An optical handshaking beam (or wireless ROS 2 action call) verifies both AGV and conveyor rollers are synchronized before rolling the tote across.

#### Modality 3: Floor Pallet Staging / Marshalling Drop Zones
* **Real-World Use Case:** Buffer lanes and inbound receiving docks where wooden pallets (Euro-pallet 1200x800 mm or US GMA 48x40 in) sit directly on the floor.
* **Hardware on the Target:** Zero hardware. Pure geometric recognition.
* **Docking Procedure:**
  1. AGV approaches the staging lane using the global map.
  2. The 2D safety LiDAR or front 3D depth camera scans the front face of the pallet.
  3. A template-matching / point-cloud algorithm detects the two fork pocket voids.
  4. The local planner aligns the AGV normal to the center stringer and drives the low-profile forks or cart hitch into position.

#### Modality 4: Low-Profile Floor Contact Charging (Pad Docking)
* **Real-World Use Case:** Opportunity charging during idle times without an enclosed garage or mechanical arm.
* **Hardware on the Target:** Beveled copper contact plates mounted flat on the floor (thickness $< 12\text{ mm}$) with a wall or floor-mounted ArUco visual marker.
* **Docking Procedure:**
  1. AGV navigates into the charging zone.
  2. Visual servoing centers the AGV over the plate coordinate.
  3. Underside spring-loaded brass brush contacts plunge onto the floor plates, and a pilot resistor check confirms connection before the BMS requests charging current.

---

## 3. Warehouse Environmental Layout & Architectural Specifications

For line-free navigation and flexible docking to function reliably, the physical warehouse environment must satisfy concrete architectural standards.

### 3.1 Aisle Clearances & Operational Zones

| Zone Type | Minimum Width | Recommended Width | Design Rationale |
| :--- | :--- | :--- | :--- |
| **Main Arterial Aisles (Two-Way)** | $2.2\text{ m}$ | $2.8\text{ m} - 3.2\text{ m}$ | Allows two $0.8\text{ m}$ wide AGVs to pass with $0.4\text{ m}$ safety envelope on each side and $0.4\text{ m}$ between vehicles. |
| **Secondary Picking Aisles (One-Way)** | $1.4\text{ m}$ | $1.6\text{ m} - 1.8\text{ m}$ | Accommodates single AGV plus clear walking buffer for pedestrian warehouse staff. |
| **Cart / Staging Docking Bays** | Cart width $+ 0.5\text{ m}$ | Cart width $+ 0.8\text{ m}$ | Provides approach turning radius for differential-drive rotation before entering under-cart envelope. |
| **Conveyor Transfer Areas** | $2.0\text{ m}$ clear apron | $2.5\text{ m}$ clear apron | Prevents queueing AGVs from blocking arterial traffic during tote transfer operations. |

### 3.2 Floor Quality & Surface Characteristics
* **Flatness & Levelness:** Concrete slab meeting **DIN 18202 Group 3** or **ASTM E1155** ($F_F \ge 35$ floor flatness, $F_L \ge 25$ floor levelness). Excessive waviness causes IMU pitch spikes and vertical camera vibration that disrupts ArUco detection.
* **Surface Coating:** Low-sheen, matte epoxy or polished concrete. Avoid high-gloss specular epoxy finishes, which produce mirror-like laser bounces and blinding light reflections on LiDAR and depth sensors.
* **Coefficient of Friction:** Clean, dry floor with dynamic friction $\mu \ge 0.5$ to ensure wheel encoder accuracy and prevent differential drive slippage during high-torque deceleration.

### 3.3 LiDAR Feature Density & Mitigating the "Infinite Hallway" Problem
2D LiDAR SLAM and AMCL rely on horizontal geometric variations. In long, uniform corridors with smooth racking on both sides, LiDAR scans degenerate into parallel lines, causing catastrophic longitudinal localization drift ($x$-axis slipping).
* **Remediation Techniques:**
  1. **Aisle End Reflector Posts:** Install retro-reflective posts or cylindrical bollards at aisle intersections.
  2. **Structural Column Exposure:** Leave facility I-beams or concrete pillars exposed and visible in scan planes at intervals not exceeding $15\text{ m}$.
  3. **Variable Racking Facades:** Ensure pallet loads create distinct depth variations along rack faces rather than continuous flush sheets.
  4. **Dynamic Obstacle Ratio:** Structure traffic flows so moving obstacles (humans, forklifts) occupy $< 30\%$ of the instantaneous 360° LiDAR field of view.

### 3.4 Lighting & Visual Sensing Environment
* **Ambient Illumination:** Stable lighting between **150 lux and 300 lux** across all navigation paths (industrial warehouse standard).
* **Sunlight Glare Mitigation:** Ensure docking zones and ArUco markers are positioned away from open loading-dock bay doors to prevent direct sunlight saturation (> 10,000 lux) from blinding optical cameras.
* **Marker Presentation:** Matte laminate or non-reflective dibond backing for all ArUco/AprilTag fiducials to eliminate specular reflection hot spots.

---

## 4. Pre-Built Gazebo Environments: Installation & Asset Management

To build and test without designing worlds from scratch, integrate standardized open-source warehouse simulation worlds into your ROS 2 / Gazebo workspace.

### 4.1 Recommended Standard Pre-Built Environments
1. **AWS RoboMaker Small Warehouse World (`aws-robomaker-small-warehouse-world`):**
   * Industry-standard environment containing high-density racking, drop boxes, pallets, concrete floor textures, and clear aisle layouts.
   * Repository: `https://github.com/aws-robotics/aws-robomaker-small-warehouse-world`
2. **Clearpath Robotics Warehouse World (`cpr_office_gazebo` / `cpr_inspection_gazebo`):**
   * Features industrial storage bays, narrow aisles, and open staging zones.
3. **Gazebo Fuel Official Warehouse Assets:**
   * Fuel URI: `model://Warehouse_Large`, `model://Pallet`, `model://EuroPallet`, `model://Warehouse_Shelf`.

### 4.2 How to Import and Launch Pre-Built Environments in ROS 2

#### Step 1: Clone and Build Asset Packages
Inside your ROS 2 workspace (`~/agv_ws/src`):
```bash
cd ~/agv_ws/src
git clone -b ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone -b ros2 https://github.com/aws-robotics/aws-robomaker-warehouse-world.git
cd ~/agv_ws
colcon build --symlink-install
source install/setup.bash
```

#### Step 2: Environment Variable Configuration
Gazebo requires environment paths to resolve mesh files (`.dae`, `.stl`) and textures. Set these in your container entrypoint or `~/.bashrc`:
```bash
# For Gazebo Classic (11):
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:~/agv_ws/src/aws-robomaker-small-warehouse-world/models:/usr/share/gazebo-11/models
export GAZEBO_RESOURCE_PATH=$GAZEBO_RESOURCE_PATH:~/agv_ws/src/aws-robomaker-small-warehouse-world/worlds

# For Modern Gazebo (Ignition / Gazebo Fortress / Garden):
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:~/agv_ws/src/aws-robomaker-small-warehouse-world/models:~/agv_ws/src/aws-robomaker-small-warehouse-world/worlds
```

#### Step 3: Launching the Simulation via ROS 2 Launch File
Create `agv_sim/launch/simulation.launch.py`:
```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_aws_warehouse = get_package_share_directory('aws_robomaker_small_warehouse_world')
    pkg_agv_bringup = get_package_share_directory('agv_bringup')

    world_path = os.path.join(pkg_aws_warehouse, 'worlds', 'no_roof_small_warehouse.world')

    # Start Gazebo Server & Client
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_path, 'verbose': 'true'}.items()
    )

    # Spawn Robot URDF
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'warehouse_agv', '-x', '0.0', '-y', '0.0', '-z', '0.1'],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        spawn_robot
    ])
```

---

## 5. Hardware Architecture & Electrical Safety Specifications

### 5.1 Compute & Low-Level Control
1. **Onboard Mission Computer:**
   * Primary: NVIDIA Jetson Orin Nano (8GB) / Orin NX, or Intel N100 / Core i3/i5 Industrial Fanless x86 Mini PC.
   * Interfaces: Gigabit Ethernet (LiDAR), USB 3.0 (RGB-D Camera), isolated USB-to-CAN / USB-to-UART (Microcontroller).
2. **Real-Time Actuation Controller:**
   * MCU: STM32F407 / ESP32 running micro-ROS (FreeRTOS) or dedicated hardware serial driver node.
   * Tasks: Quadrature encoder counting (hardware timer interrupts at 100 Hz), closed-loop wheel velocity PID control, E-Stop limit sensing, battery voltage reporting.

### 5.2 Sensors
* **Primary Navigation & Safety:** 360° 2D LiDAR (e.g., Slamtec RPLIDAR S2 / S3 or LD06 / Camsense for bench testing). 10–20 Hz scan rate, 0.05–30 m range.
* **Inertial Measurement:** 9-DOF or 6-DOF IMU (BNO085, BNO055, or MPU6050 with hardware DMP) sampled at 50–100 Hz.
* **Perception & Docking Camera:** Global shutter or high-framerate USB 3.0 / MIPI camera (e.g., Intel RealSense D435i / D405 or high-FOV 1080p wide-angle camera with calibrated intrinsic matrix).
* **Wheel Encoders:** Optical or magnetic incremental encoders on motor shafts (>= 1024 pulses per revolution post-gearbox resolution).

### 5.3 Power Management & Distribution Board (PDB)
* **Battery Pack:** 24V or 48V LiFePO4 (Lithium Iron Phosphate) pack (15Ah–30Ah) equipped with a Smart BMS supporting CAN or RS485 communication.
* **Transient Isolation:**
   * Motors cause severe voltage sag and inductive back-EMF spikes during rapid acceleration and braking.
   * Use an isolated DC-DC converter (e.g., 24V to 12V/19V for Mini PC / Jetson and 24V to 5V for MCU/sensors) with LC filtering and TVS diodes.
   * Dedicated motor bus with high-current MOSFET reverse-polarity and overcurrent protection.

### 5.4 Safety Emergency Stop (E-Stop) Dual-Loop Architecture
* **Hardware E-Stop (Category 0 Stop):** Physical red mushroom latching switch wired directly to a safety relay (or high-amperage contactor) that physically cuts power to the motor drivers while **maintaining continuous power to the onboard computer, sensors, and MCU**.
* **Software E-Stop Watchdog:**
   * Microcontroller monitors a dedicated hardware input pin from the E-Stop circuit.
   * ROS 2 publishes a heartbeat on `/heartbeat` at 20 Hz. If the heartbeat times out (> 200 ms) or `/safety/estop` is asserted, the MCU immediately clamps motor PWM to zero.
   * Software limits max acceleration to prevent tipping or sliding.

---

## 6. Work Breakdown Structure & Implementation Milestones

This project is organized into nine sequential phases. Each phase contains clear deliverables, configuration files, and validation commands.

---

### Phase 1: Environment & Containerized Workspace Setup

**Objective:** Establish a reproducible, containerized development environment running on WSL2 with full GUI support (RViz2, Gazebo) and GPU acceleration.

#### Key Tasks:
1. Configure WSL2 with Ubuntu 22.04 LTS and enable GPU passthrough via `wslg`.
2. Write a production-ready `Dockerfile` containing:
   * Base image: `osrf/ros:humble-desktop-full`.
   * Essential ROS 2 packages: `navigation2`, `nav2-bringup`, `slam-toolbox`, `robot-localization`, `ros2-control`, `ros2-controllers`.
   * Python dependencies: `opencv-python`, `torch`, `torchvision`, `ultralytics`, `onnxruntime-gpu`.
3. Create `docker-compose.yml` mounting local repository folders, mapping `/dev/ttyUSB*` / `/dev/ttyACM*` serial devices, and configuring display variables (`DISPLAY=:0`, `/tmp/.X11-unix`).

#### Phase 1 Verification:
```bash
# Verify GUI passthrough inside container
ros2 run turtlesim turtlesim_node
# Verify GPU acceleration
python3 -c "import torch; print('CUDA Available:', torch.cuda.is_available())"
```

---

### Phase 2: Robot Kinematics, URDF/Xacro & Gazebo Simulation

**Objective:** Create a fully modeled differential-drive AGV with authentic physics, collision geometries, and realistic sensor plugins.

#### Key Tasks:
1. Develop the `robot_description` package with parameterized Xacro:
   * Base chassis link (`base_footprint` at ground level, `base_link` at geometric center).
   * Left and right drive wheels with continuous joints, friction coefficients (`mu1`, `mu2`), and mass inertia matrices.
   * Dual passive caster wheels (front and rear) with low friction to prevent kinematic overconstraint.
   * Proper mounting frames for LiDAR (`laser_frame`), IMU (`imu_frame`), and camera (`camera_link` / `camera_optical_frame`).
2. Integrate Gazebo ROS plugins:
   * `gazebo_ros_diff_drive` or `gazebo_ros2_control` listening to `/cmd_vel` and publishing `/odom` (raw wheel odometry) and joint states (`/joint_states`).
   * `gazebo_ros_ray_sensor` publishing 2D scan data on `/scan`.
   * `gazebo_ros_imu_sensor` publishing orientation and angular velocity on `/imu/data`.
3. Build or import a simulated warehouse world (`aws_robomaker_small_warehouse_world` or custom `warehouse.world`) featuring storage racks, pallet drop zones, walls, and dynamic obstacles.

#### Phase 2 Verification:
```bash
ros2 launch agv_sim warehouse_simulation.launch.py
ros2 topic echo /scan --once
ros2 topic echo /odom --once
# Verify TF tree has base_footprint -> base_link -> laser_frame, imu_frame
ros2 run tf2_tools view_frames
```

---

### Phase 3: Sensor Fusion via Extended Kalman Filter (`robot_localization`)

**Objective:** Fuse wheel odometry and IMU data to produce a drift-resistant, high-frequency `/odometry/filtered` transform and prevent wheel slip localization errors.

#### Key Tasks:
1. Configure `ekf_node` (`ekf.yaml`) from `robot_localization`:
   * Set `frequency`: 50.0 Hz.
   * `two_d_mode`: true (constrains pitch, roll, and z-drift).
   * Frame configuration: `odom_frame: odom`, `base_link_frame: base_footprint`, `world_frame: odom`.
   * Fused sensors:
     * `odom0` (`/odom`): fuse x, y velocities (`vx`, `vy`) and yaw velocity (`v_yaw`). Do NOT fuse raw x, y absolute positions if wheel slip is prevalent.
     * `imu0` (`/imu/data`): fuse yaw angular velocity (`v_yaw`) and linear acceleration (`ax`).
2. Verify that `robot_localization` broadcasts the `odom -> base_footprint` TF transform smoothly without jumping.

#### Phase 3 Verification:
```bash
ros2 launch agv_navigation ekf.launch.py
# Verify published filtered odometry
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo odom base_footprint
```

---

### Phase 4: Mapping (SLAM Toolbox) & Localization (AMCL)

**Objective:** Generate a precise 2D occupancy grid map of the warehouse facility and establish global probabilistic localization.

#### Key Tasks:
1. **Mapping with SLAM Toolbox:**
   * Configure `slam_toolbox` in synchronous online mapping mode (`online_sync`).
   * Drive the robot through the simulated warehouse (using teleop or frontier exploration) until loop closures are detected and finalized.
   * Save the occupancy grid map (`ros2 run nav2_map_server map_saver_cli -f warehouse_map`).
2. **Localization with AMCL:**
   * Load the saved map using `nav2_map_server`.
   * Configure `amcl.yaml` (particle filter: min particles = 500, max particles = 3000, laser model = `likelihood_field`).
   * Set AMCL to publish the `map -> odom` transform.

#### Phase 4 Verification:
```bash
# Verify full TF chain: map -> odom -> base_footprint -> base_link -> laser_frame
ros2 run tf2_ros tf2_echo map base_footprint
# Confirm particle convergence in RViz2 when publishing a 2D Pose Estimate
```

---

### Phase 5: Autonomous Navigation (Nav2 with Smac 2D & MPC/MPPI)

**Objective:** Implement virtual path planning and smooth trajectory following without physical lines, validating dynamic obstacle clearance and kinematic constraints.

#### Key Tasks:
1. **Costmap 2D Configuration:**
   * **Global Costmap:** Static layer (from map server), obstacle layer (LiDAR `/scan`), and inflation layer (decay radius tuned to AGV footprint).
   * **Local Costmap:** Rolling window (e.g., 3.0 m x 3.0 m), dynamic voxel/obstacle layer, rapid inflation decay for agile clearance.
2. **Global Planner — Smac Planner 2D (`nav2_smac_planner`):**
   * Computes collision-free kinematically smooth virtual paths across the global costmap.
   * Cost penalty tuning: high penalty for traveling near inflation zones; smooth A* search heuristic.
3. **Local Controller — Model Predictive Path Integral (MPPI / MPC Controller):**
   * Replaces legacy DWA (Dynamic Window Approach).
   * Evaluates thousands of sampled kinematic rollouts per cycle (50 Hz).
   * Optimization criteria: path alignment cost, goal distance cost, obstacle proximity penalty, velocity smoothness (limiting jerk and wheel slippage).
4. **Behavior Tree Orchestration:**
   * Standard navigation XML (`navigate_to_pose_w_replanning_and_recovery.xml`) with recovery behaviors: wait, clear costmaps, spin in place.

#### Phase 5 Verification:
```bash
ros2 launch agv_navigation navigation.launch.py map:=warehouse_map.yaml
# Send virtual goal pose via Action Client
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

---

### Phase 6: Perception & Dynamic Safety (Pre-Trained YOLO)

**Objective:** Add semantic awareness to detect personnel, forklifts, and fallen cargo using an open-source, pre-trained model (YOLOv8/v11) without training from scratch.

#### Key Tasks:
1. Implement a ROS 2 node (`yolo_perception_node.py`):
   * Subscribes to `/camera/image_raw`.
   * Runs inference using pre-trained weights (`yolov8n.pt` or `yolov8s.pt` on COCO classes: person = class 0, forklift/truck = class 7).
   * Computes 3D bounding box centroids using camera depth data or camera intrinsics.
2. Feed semantic detections into the navigation stack:
   * **Direct Safety Slowdown:** If a person is detected within the forward safety cone (< 2.5 m), dynamically clamp max linear velocity on `/cmd_vel` or trigger Nav2 dynamic speed scaling.
   * **Costmap Injection:** Publish detected 3D obstacles as a PointCloud2 on `/perception/dynamic_obstacles`, ingested directly by the local costmap obstacle layer.

#### Phase 6 Verification:
```bash
ros2 launch agv_perception perception.launch.py
# Verify published detection bounding boxes and safety trigger
ros2 topic echo /perception/safety_zone_alert
```

---

### Phase 7: Flexible Visual Servoing Docking (ArUco Markers & Laser Alignment)

**Objective:** Transition from Nav2's meter-level global navigation to millimeter-precision docking against mobile carts, conveyor tables, and charging pads without physical dockers.

#### Key Tasks:
1. **ArUco Detector Node (`aruco_detector_node.py`):**
   * Uses OpenCV `cv2.aruco` with dictionary `DICT_5X5_100` or `DICT_6X6_250`.
   * Computes the 6-DOF transformation matrix of the marker frame (`aruco_dock_frame`) relative to `camera_optical_frame` using `cv2.solvePnP`.
   * Broadcasts TF frame: `camera_link -> aruco_dock_frame`.
2. **Visual Servoing Docking Controller (`docking_controller_node.py`):**
   * Actuates once Nav2 reaches the pre-docking approach waypoint (~1.0 m in front of the target cart/station).
   * Handover protocol: Nav2 controller pauses; docking controller takes control of `/cmd_vel`.
   * Closed-loop alignment control:
     * Lateral error ($e_y \to 0$): corrects steering angle.
     * Heading error ($e_\theta \to 0$): aligns robot normal to the marker.
     * Longitudinal approach ($e_x \to d_{target}$): decrements forward velocity smoothly until reaching docking target distance (e.g. 0.20 m for lift engagement or contact closure).
3. Integration with the Nav2 Docking Server or custom Behavior Tree action.

#### Phase 7 Verification:
```bash
ros2 launch agv_docking docking.launch.py marker_id:=42 target_distance:=0.20
# Verify final pose error < 5 mm laterally and < 1.0 degree in yaw
```

---

### Phase 8: Physical Hardware Bringup & Real-World Validation

**Objective:** Transition the proven simulation stack onto physical embedded hardware.

#### Key Tasks:
1. **Low-Level Micro-ROS Actuation:**
   * Flash STM32/ESP32 firmware with micro-ROS agent communication over UART/USB.
   * Verify hardware PID wheel velocity tuning (Zeigler-Nichols or step response tuning on test stand with wheels elevated).
2. **Extrinsic & Intrinsic Sensor Calibration:**
   * Calibrate camera intrinsics using a 9x6 checkerboard pattern.
   * Measure physical sensor offsets with a laser measure and update URDF transform origins.
3. **Electrical & E-Stop Validation:**
   * Trigger physical E-Stop switch at full speed (1.2 m/s) with full payload; verify deceleration stopping distance and verify that compute never resets.
   * Monitor battery telemetry via BMS over CAN bus.

---

## 7. AI Execution Directive (Iterative Loop Protocol)

When an AI agent or automated engineering loop executes this master plan, it must adhere to the following strict feedback loop protocol.

### 7.1 Execution Rules for the AI Agent
1. **Step-by-Step Isolation:** Implement and test exactly one subsystem at a time. Never advance to Phase $N+1$ until Phase $N$ verification commands pass cleanly.
2. **Automated Error Triage Protocol:**
   * If a build fails (`colcon build --symlink-install`): Inspect missing CMake/package.xml dependencies first.
   * If a transform fails (`tf2_echo` timeout): Verify timestamps, frame names, and parent-child hierarchy in URDF/Xacro.
   * If navigation oscillates: Tune MPPI trajectory rollouts, reduce acceleration limits, and increase inflation layer decay cost.
3. **Zero Placeholder Rule:** Provide complete, runnable code files (launch files, parameter YAMLs, URDF/Xacro models, Python ROS 2 nodes).

### 7.2 Standard Task Template for AI Agent
```markdown
### Task ID: [e.g., AGV-TASK-03.1]
**Subsystem:** State Estimation (robot_localization)
**Inputs:** /odom (wheel encoders, 50Hz), /imu/data (9-DOF IMU, 100Hz)
**Action:** Author config/ekf.yaml and launch/ekf.launch.py
**Verification Command:**
  1. colcon build --packages-select agv_bringup
  2. ros2 launch agv_bringup ekf.launch.py
  3. ros2 topic echo /odometry/filtered --once
**Exit Criteria:**
  - Topic /odometry/filtered publishes at 50 Hz +/- 2 Hz
  - TF frame 'odom' to 'base_footprint' is broadcast with zero dropped frames
```

---

## 8. Ready-to-Use Reference Configurations

### 8.1 `robot_localization` EKF Configuration (`ekf.yaml`)
```yaml
### /config/ekf.yaml
ekf_filter_node:
  ros__parameters:
    frequency: 50.0
    two_d_mode: true
    publish_tf: true
    map_frame: map
    odom_frame: odom
    base_link_frame: base_footprint
    world_frame: odom

    # Wheel Odometry Input
    odom0: /odom
    odom0_config: [false, false, false,   # x, y, z position (ignore to avoid drift)
                   false, false, false,   # roll, pitch, yaw orientation
                   true,  true,  false,   # vx, vy velocity (fused)
                   false, false, true,    # vroll, vpitch, vyaw (fused)
                   false, false, false]   # ax, ay, az
    odom0_queue_size: 10
    odom0_differential: false

    # IMU Input
    imu0: /imu/data
    imu0_config: [false, false, false,
                  false, false, true,    # absolute yaw (fused if magnetometer calibrated)
                  false, false, false,
                  false, false, true,    # vyaw angular velocity (fused)
                  true,  false, false]   # ax linear acceleration (fused)
    imu0_queue_size: 10
    imu0_differential: false
    imu0_remove_gravitational_acceleration: true
```

### 8.2 Nav2 MPPI Controller Configuration Snippet (`nav2_params.yaml`)
```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      time_steps: 40
      model_dt: 0.05
      batch_size: 1500
      vx_max: 1.0
      vx_min: -0.2
      wz_max: 1.2
      iteration_count: 1
      temperature: 0.3
      gamma: 0.015
      motion_model: "DiffDrive"
      visualize: false
      critics: ["ConstraintCritic", "GoalCritic", "GoalAngleCritic", "PathAlignCritic", "PathAngleCritic", "ObstaclesCritic"]
      ObstaclesCritic:
        cost_power: 1
        repulsion_weight: 1.5
        critical_cost: 300.0
        collision_cost: 100000.0
```

### 8.3 ArUco Visual Servoing Docking Node (`aruco_dock_node.py`)
```python
#!/usr/bin/env python3
"""
ArUco Visual Servoing Docking Node
Closed-loop alignment to target docking marker with millimeter precision.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np

class ArucoDockingNode(Node):
    def __init__(self):
        super().__init__('aruco_docking_node')
        self.bridge = CvBridge()
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.img_sub = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.info_sub = self.create_subscription(CameraInfo, '/camera/camera_info', self.info_callback, 10)
        
        self.camera_matrix = None
        self.dist_coeffs = None
        self.target_marker_id = 42
        self.target_dist_m = 0.20  # Stop 20 cm from marker
        
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        self.get_logger().info("ArUco Docking Node Initialized.")

    def info_callback(self, msg: CameraInfo):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape((3, 3))
            self.dist_coeffs = np.array(msg.d)

    def image_callback(self, msg: Image):
        if self.camera_matrix is None:
            return
        
        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        
        cmd = Twist()
        if ids is not None and self.target_marker_id in ids:
            idx = np.where(ids == self.target_marker_id)[0][0]
            marker_corners = corners[idx]
            
            # Solve PnP for 6-DOF relative pose (marker size = 0.10 m)
            marker_size = 0.10
            obj_points = np.array([
                [-marker_size/2,  marker_size/2, 0],
                [ marker_size/2,  marker_size/2, 0],
                [ marker_size/2, -marker_size/2, 0],
                [-marker_size/2, -marker_size/2, 0]
            ], dtype=np.float32)
            
            _, rvec, tvec = cv2.solvePnP(obj_points, marker_corners, self.camera_matrix, self.dist_coeffs)
            x_offset = tvec[0][0] # Lateral error (m)
            z_dist   = tvec[2][0] # Forward distance (m)
            
            # Closed-loop proportional visual servoing
            kp_angular = 1.2
            kp_linear = 0.4
            
            dist_err = z_dist - self.target_dist_m
            if dist_err > 0.02: # Tolerated distance window
                cmd.linear.x = float(np.clip(kp_linear * dist_err, 0.03, 0.25))
                cmd.angular.z = float(np.clip(-kp_angular * x_offset, -0.4, 0.4))
            else:
                self.get_logger().info("Docking complete within tolerance.")
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
        else:
            # Marker lost: hold position
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoDockingNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

---

## 9. Verification Checklist & Success Criteria

Before signing off on the MVP, execute the following operational test battery:

| Test Case | Scenario / Operational Condition | Pass Criteria |
| :--- | :--- | :--- |
| **TC-01: Odometry Drift** | Manual teleoperation over a 20 m square loop in simulation and reality. | Position return error $< 2.5\%$ of distance traveled without SLAM/AMCL. |
| **TC-02: AMCL Convergence** | Robot spawned with unknown initial pose; triggered via global localization. | Particles converge within 2.0 m of travel; covariance $< 0.05\text{ m}^2$. |
| **TC-03: Virtual Line Tracking** | Autonomous transit along a straight 15 m corridor without physical lines. | Cross-track path deviation $< 30\text{ mm}$ via Nav2 MPPI controller. |
| **TC-04: Dynamic Obstacle** | Sudden pedestrian entry intersecting robot's path at 1.5 m distance. | AGV decelerates to complete stop or reroutes without physical contact. |
| **TC-05: Flexible Docking** | Approach from arbitrary offset ($\pm 20^\circ$ yaw, $\pm 0.5\text{ m}$ lateral). | Terminal connection error $< 5\text{ mm}$ lateral, $< 1^\circ$ heading without physical guide rails. |
| **TC-06: E-Stop Resilience** | Physical E-Stop depressed at max speed under load. | Drive power cut instantly; compute and telemetry maintain 100% uptime. |
