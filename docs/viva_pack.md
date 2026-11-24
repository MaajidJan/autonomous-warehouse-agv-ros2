# Autonomous Warehouse AGV - Rigorous Viva Defense Guide

This document contains 15 demanding viva examination questions paired with evidence-backed, mathematically grounded answers. Every response cites exact repository source files, real measured test artifacts from `reports/evidence/`, or peer-reviewed literature from `docs/literature_review.md`.

---

### Question 1: "If the AGV's drive wheels slip on an oil patch for 0.5 seconds, does the resulting error disappear once traction is recovered, or does it persist? How does your system bound this drift?"

**Direct Technical Answer**:
The error **persists permanently** in kinematic odometry dead-reckoning. 
- In `agv_navigation/config/ekf.yaml` and `sim_to_real_and_viva_defense_guide.md`, wheel encoders measure rotational velocity ($\omega_{wheel}$). The filter integrates wheel velocity numerically over time ($\mathbf{p}_k = \mathbf{p}_{k-1} + \mathbf{v}_k \Delta t$). During slippage, fictitious velocity is integrated into the position state vector. Once traction is regained, the velocity returns to true ground velocity, but the integrated displacement error remains in the cumulative state $\mathbf{p}$.
- In our system, this drift is bounded through two distinct mechanisms:
  1. **Short-Term Heading Constraint**: The MEMS gyroscope in the IMU measures actual vehicle angular velocity ($v_{yaw}$) via Coriolis forces, which are independent of wheel-to-ground traction, preventing the AGV from curling during asymmetric wheel slip (`reports/evidence/d6_gyro_bias_comparison.txt`).
  2. **Long-Term Metric Correction**: Fusion Point F2 (AMCL, `agv_navigation/launch/navigation.launch.py`) continually resamples particles against static LiDAR reflections of warehouse racks. AMCL broadcasts discrete pose corrections on the `map -> odom` transform, realigning the robot within millimeters of ground truth (`docs/sensor_fusion_architecture.md`, Section 1).

---

### Question 2: "Examiners often hear candidates say 'we fused our sensors'. Your documentation claims 5 distinct fusion points. Defend this architecture: why not use a single centralized Kalman filter?"

**Direct Technical Answer**:
A centralized monolithic Kalman filter combining camera images, 2D LiDAR scans, wheel encoders, load cells, and IMU data is mathematically intractable, violates REP-105 standards, and creates catastrophic failure coupling. As documented in `docs/sensor_fusion_architecture.md` (Section 1 and 2):
1. **F1: Odometry Fusion (50 Hz, EKF, `odom` frame)**: Fuses high-frequency kinematic wheel ticks and IMU gyro rates to produce a smooth, continuous, locally drift-free `odom -> base_footprint` transform without jump discontinuities that would break local controller derivative terms.
2. **F2: Global Localization (Event-driven, AMCL Particle Filter, `map` frame)**: Solves the multi-modal global kidnapping problem via non-Gaussian particle distribution. An EKF cannot handle multi-modal hypothesis distributions across symmetrical warehouse aisles.
3. **F3: Obstacle Costmaps (10–20 Hz, Nav2 Costmap2D, `map`/`odom`)**: Ray-traces LiDAR range returns into an occupancy grid with exponential inflation decay, generating non-differentiable cost penalties for path planning.
4. **F4: Semantic Safety (10 Hz, Azimuth Gating, `base_link`)**: Fuses YOLOv8 camera bounding boxes with 2D LiDAR range clusters to resolve monocular scale ambiguity and 2D LiDAR semantic blindness (`reports/evidence/d5_sensor_disparity.txt`).
5. **F5: Precision Docking (20–30 Hz, EMA Filter + solvePnP, `camera_optical_frame`)**: Computes 6-DOF relative poses to carrier fiducials via IPPE-Square algorithms, isolated from global localization jumps (`agv_docking/agv_docking/aruco_dock_node.py`).

Decoupling into 5 discrete estimators ensures that if an optical camera becomes obscured by dust, local kinematic navigation and LiDAR collision stops remain 100% operational.

---

### Question 3: "Why did you select the MPPI controller instead of traditional DWA or TEB, and what is the exact role separation between SmacPlanner and MPPI?"

**Direct Technical Answer**:
- **Role Separation**: `SmacPlanner2D` (`agv_navigation/config/nav2_params.yaml`, lines 40–80) is a global topological guide. It executes an 8-connected grid $A^*$ search over the global static costmap to produce an optimal geometric path from the current pose to the goal station. It has zero concept of time, motor dynamics, or acceleration limits.
- **MPPI Controller**: `nav2_mppi_controller::MPPIController` (`nav2_params.yaml`, lines 120–185) is the local dynamic execution engine. It tracks the global path while actively satisfying vehicle dynamics and dodging local dynamic obstacles.
- **Why MPPI over DWA/TEB**:
  1. *Dynamic Window Approach (DWA)* evaluates only constant-curvature circular arcs over a very short horizon (0.5–1.0s), causing severe oscillations and entrapment in narrow $1.8\text{ m}$ warehouse aisles.
  2. *Timed Elastic Band (TEB)* relies on gradient descent optimization over non-linear obstacle deformation graphs, which frequently falls into local minima and spikes CPU utilization when multiple dynamic obstacles enter the corridor.
  3. *MPPI* generates **400 sample trajectories** over a **$2.25\text{ s}$ predictive horizon** (`time_steps: 45`, `model_dt: 0.05s`, `controller_frequency: 20.0 Hz`). Because MPPI is a sampling-based stochastic optimizer, it handles non-differentiable cost functions (such as sharp inflation boundaries) and seamlessly navigates around unexpected obstacles without re-linearizing the plant (Williams et al., 2017; Macenski et al., 2023).

---

### Question 4: "Your AGV uses a 2D planar LiDAR mounted at $z = +0.32\text{ m}$. What physical blind spots does this create, and how are they mitigated?"

**Direct Technical Answer**:
- A 2D LiDAR sweeps an infinitesimally thin optical disc ($1.5\text{ mm}$ beam divergence) parallel to the floor at $z = +0.32\text{ m}$ (`agv_description/urdf/agv_sensors.xacro`, line 42).
- **Physical Blind Spots**:
  1. *Below the plane ($z < 0.25\text{ m}$)*: Low-lying objects on the floor (dropped tools, cables, flat pallets $<150\text{ mm}$ height, human feet).
  2. *Above the plane ($z > 0.38\text{ m}$)*: Overhanging shelf cantilevers, forklift forks protruding at chest height ($1.0\text{ m}$), and open-framed warehouse carts where the laser beam passes harmlessly between support posts.
- **Mitigation Architecture**:
  1. Standoff pedestal elevation ($z = +0.32\text{ m}$, verified in `reports/evidence/sensor_coverage_top_view.svg`) eliminates vehicle self-occlusion from the chassis body and wheels, ensuring an unobstructed $360^\circ$ sweep.
  2. Multi-modal camera fusion (Fusion Point F4, `yolo_lidar_fusion_node.py`): The wide-angle RGB camera ($86^\circ$ FOV) captures the 3D vertical envelope, identifying human bodies and pallet stands that are geometrically discontinuous in the LiDAR plane.
  3. Conservative inflation radius in Nav2 local costmap (`inflation_radius: 0.55\text{ m}`) creates an invisible geometric buffer preventing the chassis from encroaching into unobserved peripheral margins.

---

### Question 5: "Why did you implement a semi-automatic, operator-confirmed loading/unloading system rather than fully autonomous cargo transfer?"

**Direct Technical Answer**:
Fully autonomous, unconfirmed cargo lifting in a mixed human-robot warehouse environment is a severe violation of industrial safety norms (ISO 3691-4:2023, Section 5.2):
1. **Mechanical & Crushing Hazards**: An AGV driving underneath a 4-legged carrier and raising an electric scissor lift with $4000\text{ N}$ force can crush human limbs, topple uninspected top-heavy cargo, or damage rack legs if the carrier was improperly placed by manual forklift operators.
2. **Sensory Verification Gaps**: Automated sensors can verify marker alignment and gross weight, but cannot assess structural container damage, shifting loose cargo, or improper strapping.
3. **Architecture Implementation**: In `agv_docking/agv_docking/agv_cargo_node.py` (lines 110–145), the AGV autonomously performs precision Nav2 approach and closed-loop visual servoing alignment under the carrier within a tight $10\text{ mm}$ tolerance. However, once in position, the FSM transitions to `WAIT_OPERATOR_CONFIRM_LIFT` (and `WAIT_OPERATOR_CONFIRM_DROP` upon delivery).
4. Physical motion is hardware- and software-interlocked: the lift actuator will **refuse to energize** until an authorized operator inspects the setup and issues a dedicated confirmation via `/operator/confirm` (verified in `reports/evidence/c_lift_cycles.txt`, Test 2 & 5). Unconfirmed auto-cargo mode is relegated strictly to an explicitly labeled simulation demo mode (`agv_mission_control/src/main_window.cpp`).

---

### Question 6: "In your perception pipeline, what is the functional safety integrity level of YOLOv8 object detection versus the 2D LiDAR? Can YOLO be used to trigger an Emergency Stop?"

**Direct Technical Answer**:
- **Legally and architecturally, NO**: YOLOv8 (and any deep convolutional neural network running on non-safety-rated OS/GPU hardware) **cannot** be certified as a safety function under IEC 61508 (SIL) or ISO 13849-1 (Performance Level PL). YOLO is subject to stochastic inference failure, adversarial lighting artifacts, false negatives under occlusion, and non-deterministic execution jitter.
- In `TECHNICAL_ANALYSIS_AND_REALITY_AUDIT.md` (Errata B5) and `docs/sensor_fusion_architecture.md`:
  1. **YOLOv8** acts as a **Level 1 Convenience / Semantic Advisory Layer**: It publishes `/perception/speed_scale` to smoothly attenuate vehicle speed ($0.40\times$) when pedestrians or forklifts enter the staging corridor, reducing wear on mechanical brakes.
  2. **The Real Safety Function**: Primary personnel protection is governed by a **Safety-Rated 2D LiDAR** (e.g. SICK S300 / microScan3, PL d / Category 3 certified). Its internal optical safe-field logic directly de-energizes dual redundant safety contactors cutting power to the motor drives (Category 0 Emergency Stop), completely bypassing the ROS 2 computational stack, Linux kernel, and Python interpreter.

---

### Question 7: "Task 4 of Assignment #02 penalizes conflicting transform publishers. How did you ensure a single source of truth for all transforms in your TF tree?"

**Direct Technical Answer**:
Conflicting publishers on `/tf` cause frame jitter, timestamp oscillation, and catastrophic costmap invalidation. In our verified launch architecture (`agv_bringup/launch/assignment2.launch.py`):
1. **`odom -> base_footprint`**: The Gazebo differential-drive plugin (`libgazebo_ros_diff_drive.so`) alone owns this transform (`publish_odom_tf = true`). The secondary EKF node and `sim_realism_node.py` are explicitly configured with TF publishing disabled (`publish_tf: false` and `use_realism:=false`).
2. **Fixed Joint Transforms**: All chassis-to-sensor transforms (`base_link -> laser_frame`, `base_link -> camera_link`, etc.) are owned exclusively by `robot_state_publisher` parsing the validated URDF.
3. **`map -> odom`**: Owned by a single `static_transform_publisher` emitting an identity transform for simulation baseline testing (or AMCL during global navigation).
- Verified via `ros2 run tf2_ros tf2_monitor` and logged in `reports/evidence/a1_tf_publishers.txt`: exactly **one** publisher exists per coordinate frame link, verified with zero dropped frames and zero authority flapping.

---

### Question 8: "Explain the exact numerical principles behind tuning Process Noise Covariance $Q$ versus Measurement Noise Covariance $R$ in your EKF."

**Direct Technical Answer**:
In `agv_navigation/config/ekf.yaml`, the Kalman filter state update balances prediction confidence against measurement innovation:
$$\mathbf{K}_k = \mathbf{P}_{k|k-1} \mathbf{H}^T (\mathbf{H} \mathbf{P}_{k|k-1} \mathbf{H}^T + \mathbf{R})^{-1}$$
1. **Measurement Covariance ($R$)**: Represents raw physical sensor uncertainty, calibrated from static empirical noise logs:
   - Wheel Encoder Velocity: Optical encoders provide deterministic wheel rotation, but minor surface micro-slip introduces variance. Set to $\sigma_{vx}^2 = 0.001\text{ (m/s)}^2$, $\sigma_{vyaw}^2 = 0.002\text{ (rad/s)}^2$.
   - MEMS Gyroscope: Angular velocity noise density from datasheet and static variance testing is $\sigma_{gyro}^2 = 0.0004\text{ (rad/s)}^2$. The filter heavily trusts the gyro for rapid yaw rotations.
2. **Process Noise ($Q$)**: Represents kinematic model uncertainty (unmodeled caster drag, frame deflection, floor irregularities).
   - Pose process noise is kept low ($Q_x = Q_y = 0.01$) because kinematics govern short intervals ($20\text{ ms}$).
   - Velocity process noise is set substantially higher ($Q_{vx} = 0.05, Q_{vyaw} = 0.03$) to allow the filter state to rapidly adapt during sharp braking or turning transients without lagging true physical motion.

---

### Question 9: "Why is fusing absolute yaw from a 9-DOF IMU's magnetometer a catastrophic mistake in an indoor warehouse, and what did you configure instead?"

**Direct Technical Answer**:
- A 9-DOF IMU utilizes a 3-axis magnetometer to estimate magnetic North and calculate absolute orientation (yaw).
- In an industrial warehouse, structural environments are saturated with ferromagnetic materials: structural steel columns, reinforced concrete floor rebar, high-bay metal shelving carrying metric tons of inventory, and electrical busbars.
- As an AGV travels past a metal rack or column, local magnetic field vectors warp unpredictably, inducing localized compass heading deviations exceeding **$30^\circ$ to $50^\circ$**. Fusing this reading into an EKF injects violent yaw discontinuities into the state estimate, throwing costmap orientations into chaos.
- **Our Configuration**: In `agv_navigation/config/ekf.yaml`, absolute yaw from `imu0_config` is set to `false`. We fuse **only angular velocity $v_{yaw}$ (gyroscope)** at 100 Hz (`reports/evidence/d6_gyro_bias_comparison.txt`). Absolute orientation is resolved optically and geometrically by AMCL (F2) matching LiDAR scan beams against the static floor plan.

---

### Question 10: "When the AGV picks up a carrier cart, how does the navigation system account for the increased vehicle footprint to prevent snagging warehouse racks?"

**Direct Technical Answer**:
- The unloaded AGV chassis measures $0.80\text{ m} \times 0.60\text{ m}$ (with $20\text{ mm}$ safety bumper: $0.84\text{ m} \times 0.64\text{ m}$). However, standard warehouse pallet carriers measure $1.05\text{ m} \times 0.85\text{ m}$. If the costmap maintained the unloaded footprint during transport, the carrier's protruding corners would snag storage racks during turns.
- In `agv_docking/agv_docking/agv_cargo_node.py` (lines 560–580) and `agv_msgs`:
  1. The node publishes dynamic footprint geometry on `/footprint` (`geometry_msgs/msg/PolygonStamped`).
  2. While in `IDLE`, `APPROACH`, or `ALIGN`, it publishes the unloaded rectangle: $[(\pm 0.42, \pm 0.32)]$.
  3. Once the cargo FSM verifies the load and enters `LOADED` / `TRANSPORT`, it immediately broadcasts the expanded carrier polygon: $[(\pm 0.525, \pm 0.425)]$.
  4. Nav2's `global_costmap` and `local_costmap` subscribe to `/footprint` via `footprint_topic`. The costmap inflation layer instantly re-expands the obstacle clearance buffer, and the MPPI trajectory rollout critic recalculates collision polygons with the larger envelope (`reports/evidence/c_lift_cycles.txt`, Test 2 & 5).

---

### Question 11: "In your ArUco docking pipeline, how do you handle concrete floor joint vibrations and camera optical flicker without losing tracking?"

**Direct Technical Answer**:
In `agv_docking/agv_docking/aruco_dock_node.py` (lines 45–60 & 130–150):
1. **Adaptive Thresholding Window Tuning**: High-bay industrial LED and metal-halide lighting produce 100 Hz optical flicker. We tune ArUco detector parameters (`adaptiveThreshWinSizeMin: 3`, `adaptiveThreshWinSizeMax: 23`, `adaptiveThreshWinSizeStep: 10`), preventing binarization breakdown under uneven lighting.
2. **PnP Solver Selection**: We utilize `cv2.solvePnP` with the `cv2.SOLVEPNP_IPPE_SQUARE` flag. Infinitesimal Plane-based Pose Estimation (IPPE) specifically exploits coplanar square marker geometries, resolving the pose ambiguity problem inherent to generic PnP algorithms.
3. **EMA Low-Pass Filtering**: As dual solid-polyurethane drive wheels roll over saw-cut expansion joints in concrete warehouse floors, mechanical shock causes rapid, single-frame angular spikes. We apply an Exponential Moving Average (EMA) low-pass filter ($\alpha = 0.35$):
   $$\mathbf{t}_{filtered, k} = \alpha \mathbf{t}_{raw, k} + (1 - \alpha) \mathbf{t}_{filtered, k-1}$$
   This smooths lateral offset estimation ($x_{lat}$) and heading error ($\theta_{yaw}$), preventing jitter in visual servoing velocity commands while keeping phase lag below $40\text{ ms}$.

---

### Question 12: "Why does the distinction between Gazebo Classic (11) and Gazebo Sim (Ignition/Gz) fundamentally alter your ROS 2 bridge architecture?"

**Direct Technical Answer**:
- **Gazebo Classic 11** (detected in our environment, `reports/overnight_log.md` Step 0) communicates via direct C++ shared-library plugin hooks (`gazebo_ros_pkgs`). Plugins such as `libgazebo_ros_diff_drive.so` and `libgazebo_ros_ray_sensor.so` compile directly against the ROS 2 C++ client library (`rclcpp`). They instantiate native ROS 2 publishers inside the Gazebo process space. There is **no separate bridge process**; the plugins are the bridge (`reports/ASSIGNMENT_02_REPORT.md`, Section 3).
- **Gazebo Sim (formerly Ignition)** uses an entirely decoupled transport architecture based on Google Protocol Buffers (`gz-transport`). It possesses zero native awareness of ROS 2. Deploying on Gazebo Sim requires launching a dedicated standalone bridge node (`ros_gz_bridge`) with an explicit topic-and-type translation configuration mapping every Gazebo Protobuf type to its ROS 2 counterpart.
- In our **Gazebo Classic 11** implementation (`agv_sim/worlds/warehouse.world`), no separate bridge node is required: the `gazebo_ros_pkgs` plugins embed the ROS 2 executor directly into the simulation process. Attempting to launch `ros_gz_bridge` on a Gazebo Classic world setup results in immediate failure due to the absence of the `gz-transport` middleware.

---

### Question 13: "How does the simulated 4-load-cell bridge determine both total payload mass and Center-of-Gravity (CoG) offset, and what safety thresholds trip a fault?"

**Direct Technical Answer**:
- In `agv_docking/agv_docking/agv_cargo_node.py` (lines 420–465), 4 strain-gauge shear beam load cells are positioned at the structural corners of the lift deck: Front-Left ($FL$), Front-Right ($FR$), Rear-Left ($RL$), Rear-Right ($RR$), spanning longitudinal separation $L = 0.60\text{ m}$ and transverse separation $W = 0.40\text{ m}$.
- **Mass Calculation**: Total gross payload is the sum of the four calibrated bridge outputs:
  $$M_{total} = F_{FL} + F_{FR} + F_{RL} + F_{RR}$$
  Simulated with 24-bit ADC noise ($\sigma = 0.05\text{ kg}$).
- **Center-of-Gravity (CoG) Offset**:
  $$CoG_x = \frac{(F_{FL} + F_{FR}) - (F_{RL} + F_{RR})}{M_{total}} \cdot \frac{L}{2}$$
  $$CoG_y = \frac{(F_{FL} + F_{RL}) - (F_{FR} + F_{RR})}{M_{total}} \cdot \frac{W}{2}$$
- **Safety Interlock Thresholds**:
  1. *Overload Threshold*: If $M_{total} > 250.0\text{ kg}$, the FSM immediately trips into `FAULT` (`PAYLOAD_OVERLOAD`) and refuses to drive.
  2. *Off-Center Threshold*: If $\sqrt{CoG_x^2 + CoG_y^2} > 0.050\text{ m}$ ($50\text{ mm}$ eccentricity limit), the FSM trips into `FAULT` (`PAYLOAD_OFF_CENTER`), preventing vehicle tip-over under centrifugal forces during turns. Verified empirically in `reports/evidence/c_lift_cycles.txt` (Test 4.1 & 4.2).

---

### Question 14: "Why is linear velocity $v_y$ strictly omitted from your Extended Kalman Filter configuration for this differential-drive AGV?"

**Direct Technical Answer**:
- A differential-drive AGV is subject to a non-holonomic velocity constraint: assuming ideal rolling contact without lateral skidding, the instantaneous linear velocity orthogonal to the drive wheel plane is identically zero:
  $$\dot{y}_{base} \equiv 0$$
- If $v_y$ is included in the EKF measurement vector (`odom0_config` or `imu0_config` in `ekf.yaml`):
  1. Wheel encoder odometry does not actually measure $v_y$; it merely asserts $v_y = 0$.
  2. When the vehicle executes a turn or experiences minor floor slip, any cross-axis accelerometer reading or numerical derivation is interpreted by the filter as a real measurement.
  3. Fusing a fictitious measurement causes the Kalman filter's innovation covariance $\mathbf{S}_k = \mathbf{H} \mathbf{P} \mathbf{H}^T + \mathbf{R}$ to become ill-conditioned. It artificially inflates cross-track certainty and leads to filter divergence and trajectory oscillation.
- By omitting $v_y$ completely, the filter state allows lateral position uncertainty to grow realistically during turns, which AMCL's likelihood field particle filter readily corrects upon observing static landmarks.

---

### Question 15: "What exact components of your software stack are preserved with zero re-engineering when transitioning from Gazebo simulation to physical AGV hardware, and what specific interfaces must be developed?"

**Direct Technical Answer**:
In `TECHNICAL_ANALYSIS_AND_REALITY_AUDIT.md` (Errata B6), claiming "zero re-engineering" is an overclaim that will fail an industrial reality audit. The precise division is:
1. **Preserved With Zero Modification (100% Reusable)**:
   - Complete Nav2 stack (`nav2_params.yaml`), MPPI controller plugins, and costmap inflation layers.
   - Behavior tree logic, action servers, and station mission dispatcher.
   - Cargo Handling Finite State Machine (`agv_cargo_node.py`) and ROS 2 custom interfaces (`agv_msgs/action/LoadUnload`, `/lift/state`, `/payload/state`).
   - ArUco visual servoing detection pipeline (`aruco_dock_node.py`).
   - Mission Control Qt Dashboard (`agv_mission_control`).
   - Coordinate transform tree hierarchy and REP-105 frame naming (`map -> odom -> base_footprint -> base_link`).
2. **Specific Hardware Interfaces Required for Physical Deployment**:
   - **`ros2_control` Hardware Interface**: A custom C++ `hardware_interface::SystemInterface` communicating over CANopen / EtherCAT to physical motor servo drives (e.g. Roboteq, Curtis, or Elmo drives), replacing `libgazebo_ros_diff_drive.so`.
   - **Micro-ROS / Serial Firmware Bridge**: Embedded firmware running on an STM32 or ESP32 microcontroller reading 24-bit ADCs (ADS1256) for load-cell strain gauges and microswitch limit switches, publishing to `/lift/state` and `/payload/state`.
   - **Optical & Extrinsic Calibration**: Physical calibration of camera intrinsic matrix ($\mathbf{K}, \mathbf{D}$) using a 9x6 checkerboard pattern, plus laser-to-camera optical extrinsics verified via target calibration.
   - **Safety Hardware Contactor Circuit**: Wiring the physical safety-rated LiDAR's PNP OSSDs through a Category 0 safety relay circuit to the main battery contactor, isolating software from physical e-stop enforcement.
