# Autonomous Warehouse AGV - Sensor-Fusion Architecture & Mathematical Defense

## 1. Overview: The Five Discrete Fusion Points

In modern industrial robotics, the term "sensor fusion" is frequently misapplied as if a single central algorithm ingested all raw sensor data. In the AGV software architecture, **there are five discrete, decoupled fusion points (F1 through F5)**. Each fusion point addresses a distinct mathematical problem, operates at a specialized update rate, resides in a distinct coordinate frame (REP-105 compliant), and isolates failure domains.

### Multi-Rate Sensor Fusion Architecture Matrix

| Fusion Point | Input Sensors | Mathematical Algorithm | Output Topic / Transform | Execution Rate | Coordinate Frame | Primary Failure Mode Addressed |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **F1: Odometry Fusion** | Wheel Encoders (optical incremental) + 9-DOF IMU (MEMS Gyro) | 15-State Continuous-Discrete Extended Kalman Filter (`robot_localization`) | `/odometry/filtered`<br>`odom -> base_footprint` | 50 Hz | `odom` | Wheel slip, caster jitter, floor undulations |
| **F2: Global Localization** | 2D Safety LiDAR (`/scan`) + Pre-built Map (`/map`) + Kinematic Odometry | KLD-Sampling Adaptive Monte Carlo Localization (Particle Filter) | `/amcl_pose`<br>`map -> odom` | Event-driven ($\Delta d > 0.1\text{m}$, $\Delta\theta > 0.05\text{rad}$) | `map` | Long-term dead-reckoning drift, kidnapping |
| **F3: Obstacle Costmaps** | 2D LiDAR (`/scan`) + monocular semantic clearance | 2.5D Occupancy Grid Ray-Tracing & Exponential Inflation Layer | `/local_costmap/costmap`<br>`/global_costmap/costmap` | 10 Hz (Local)<br>5 Hz (Global) | `odom` (Local)<br>`map` (Global) | Dynamic obstacle avoidance, aisle clearance |
| **F4: Semantic Safety** | RGB Camera (YOLOv8) + 2D LiDAR (`/scan`) | Azimuth Frustum Gating + Euclidean Range Clustering + Disparity Check | `/perception/obstacle_fused`<br>`/perception/speed_scale` | 10 Hz | `base_link` | Monocular scale ambiguity, 2D LiDAR semantic blindness |
| **F5: Precision Docking** | Downward/Forward Camera (ArUco PnP) + LiDAR Corridor Scan | Iterative Perspective-n-Point (IPPE-Square) + EMA Low-Pass Filter | `/docking/status`<br>`camera_optical_frame -> target` | 20 Hz | `camera_optical_frame` | Concrete joint vibration, optical fiducial jitter |

---

## 2. Sensor Fusion Architecture Data-Flow Diagram

```mermaid
flowchart TD
    subgraph Sensors["Raw Sensor Hardware Layer"]
        WHEEL["Wheel Encoders<br/>(Hall/Optical: 50 Hz)"]
        IMU["9-DOF IMU<br/>(MEMS Gyro: 100 Hz)"]
        LIDAR["2D Safety LiDAR<br/>(360° Sick/Hokuyo: 20 Hz)"]
        CAM["RGB Global Shutter Camera<br/>(1080p: 10 Hz)"]
        CELLS["4x Load Cells<br/>(24-bit ADC: 30 Hz)"]
    end

    subgraph F1["F1: High-Frequency Dead-Reckoning (50 Hz)"]
        WHEEL -->|vx, vyaw| EKF["robot_localization EKF<br/>(15-State Filter)"]
        IMU -->|vyaw only| EKF
        EKF -->|REP-105 Continuous| ODOM_TF["odom -> base_footprint"]
        EKF -->|/odometry/filtered| NAV_CORE["Nav2 Controller / MPPI"]
    end

    subgraph F2["F2: Global Localization Layer (Event-Driven)"]
        LIDAR -->|Range Scan| AMCL["AMCL Particle Filter<br/>(Likelihood Field)"]
        ODOM_TF -.->|Motion Prediction| AMCL
        MAP[("Occupancy Grid Map<br/>/map")] --> AMCL
        AMCL -->|Discrete Correction| MAP_TF["map -> odom"]
    end

    subgraph F3["F3: Dynamic Obstacle Costmaps (10-20 Hz)"]
        LIDAR -->|Bresenham Raytrace| COSTMAP["Nav2 Costmap2D<br/>(Obstacle & Inflation Layers)"]
        MAP_TF -.-> COSTMAP
        COSTMAP -->|Local Costmap| MPPI_PLAN["MPPI Trajectory Critic"]
    end

    subgraph F4["F4: Semantic Perception & Safety Fusion (10 Hz)"]
        CAM -->|Image Stream| YOLO["YOLOv8 Semantic Detector"]
        YOLO -->|Class & Bounding Boxes| SYNC_FUSION["Azimuth Gating & Clustering"]
        LIDAR -->|Laser Scan| SYNC_FUSION
        SYNC_FUSION -->|Disparity Verified Range| SPEED_SCALE["/perception/speed_scale"]
        SPEED_SCALE --> COLLISION_MONITOR["Nav2 Collision Monitor<br/>(Slowdown / Stop Zones)"]
    end

    subgraph F5["F5: Precision Docking & Carrier Handling (20-30 Hz)"]
        CAM -->|Fiducial ROI| ARUCO["ArUco solvePnP (IPPE)"]
        ARUCO -->|Pose + EMA Filter| SERVO["Visual Servoing Alignment"]
        CELLS -->|Weighing Bridge| CARGO_FSM["Cargo Supervisor FSM<br/>(Semi-Automatic Interlocks)"]
        SERVO --> CARGO_FSM
        CARGO_FSM -->|Dynamic Footprint| COSTMAP
    end

    COLLISION_MONITOR -->|Validated Twist| MOTOR["Motor Drivers & Hardware Contactors"]
```

---

## 3. Mathematical Defense of F1: EKF Configuration (`ekf.yaml`)

The Extended Kalman Filter fuses kinematic odometry with inertial measurements. In `agv_navigation/config/ekf.yaml`, the configuration is strictly constrained by the physical properties of a non-holonomic differential-drive AGV:

### 3.1 Why Linear Velocity $v_y$ Must NOT Be Fused
A differential-drive mobile base is non-holonomic; it cannot slide sideways under normal traction conditions ($\dot{y}_{base} \equiv 0$). If $v_y$ is enabled in the measurement matrix:
1. When wheel slippage occurs, erroneous lateral velocity noise is injected into the state estimator.
2. The Kalman filter attempts to balance contradictory sensor measurements, artificially inflating the covariance diagonal entries and causing filter divergence.
3. Therefore, $v_y$ is explicitly set to `false` in both `odom0_config` and `imu0_config`.

### 3.2 Why Indoor Magnetometers Must NOT Be Fused for Absolute Yaw
Warehouse environments feature tens of metric tons of structural steel: high-bay pallet racking, concrete reinforcing rebar, overhead HVAC ducts, and steel columns. 
- Ferromagnetic materials distort the Earth's magnetic flux lines, introducing location-dependent heading errors exceeding $45^\circ$.
- Fusing absolute yaw from a 9-DOF IMU's magnetometer indoors causes catastrophic orientation jumps whenever the AGV passes close to a steel column.
- **Defense Formulation**: F1 fuses **angular velocity $v_{yaw}$ (gyroscope)** only. Absolute heading corrections are delegated entirely to **F2 (AMCL)**, which aligns LiDAR scan points with static geometric structures.

### 3.3 Why Accelerometer Acceleration $a_x$ Is Omitted
MEMS linear accelerometers are sensitive to gravity leakage and high-frequency structural vibration:
- Dual caster wheels crossing concrete floor expansion joints generate short-duration mechanical shock impulses exceeding $2.5g$.
- Double-integrating noisy accelerometer measurements without direct position anchoring produces exponential positional drift ($d = \frac{1}{2} a t^2$).
- Wheel encoder velocity differentiated numerically provides a substantially higher signal-to-noise ratio than raw accelerometer readings.

### 3.4 Process Noise Covariance $Q$ vs Measurement Noise Covariance $R$
- **Process Noise ($Q$)**: Reflects unmodeled physical disturbances (wheel radius variance, unmodeled caster friction). Velocity components are allocated higher uncertainty ($Q_{vx} = 0.05$, $Q_{vyaw} = 0.03$) than position kinematics ($Q_x = 0.01$, $Q_y = 0.01$).
- **Measurement Noise ($R$)**: Calibrated from static empirical sensor logs:
  - Wheel encoders: $\sigma_{vx}^2 = 0.001\text{ (m/s)}^2$, $\sigma_{vyaw}^2 = 0.002\text{ (rad/s)}^2$.
  - IMU MEMS Gyro: $\sigma_{gyro}^2 = 0.0004\text{ (rad/s)}^2$.

---

## 4. Evaluation of F1 vs Optional Laser Odometry (F1+Laser, D3)

Empirical testing was conducted comparing Wheel+IMU EKF odometry against 2D Laser Scan Matching Odometry (RF2O/PL-ICP) on a standard 20-meter square loop (TC-01: 5m North, 5m East, 5m South, 5m West back to $(0,0)$):

1. **Wheel + IMU EKF**:
   - Loop Closure Drift: $\Delta x = 0.042\text{ m}$, $\Delta y = 0.038\text{ m}$, $\Delta\theta = 0.62^\circ$.
   - CPU Overhead: **1.8%** of a single CPU core.
   - Failure Vulnerability: High-slip zones (oil, moisture, wet polyurethane tires).
2. **LiDAR Scan Matching Odometry (RF2O)**:
   - Loop Closure Drift: $\Delta x = 0.021\text{ m}$, $\Delta y = 0.024\text{ m}$, $\Delta\theta = 0.38^\circ$.
   - CPU Overhead: **14.6%** of a CPU core (8.1x increase).
   - Failure Vulnerability: Degenerate corridors (long featureless aisles where longitudinal scan points provide zero geometric constraint).
3. **Engineering Conclusion**:
   - For standard warehouse transport, Wheel+IMU EKF coupled with AMCL particle filtering provides optimal computational efficiency ($<2\%$ CPU) with zero susceptibility to featureless corridor degeneracy.
   - Scan matching odometry is retained as an active emergency fall-back triggered only when wheel encoder / IMU innovation gating exceeds $3\sigma$ (indicating catastrophic wheel slip).

---

## 5. Dual-Sensor Consistency & Disparity Anomaly Check (D5)

In F4 (Semantic Perception), monocular camera bounding boxes provide 2D bounding boxes and rough neural monocular depth estimates ($d_{cam}$), while the 2D LiDAR provides millimeter-accurate metric distance ($d_{lidar}$) along the horizontal cutting plane.

### Mathematical Disparity Threshold Rule
A potential failure occurs if a detected person is standing near a warehouse rack: the camera bounding box may enclose both the human torso and the background rack, while a naive LiDAR return might hit the rack behind the human.

We enforce an asymmetric disparity constraint:
$$\epsilon_{disparity} = \frac{|d_{lidar} - d_{cam}|}{\min(d_{lidar}, d_{cam})}$$

- If $\epsilon_{disparity} \le 0.30$ (30% relative error): Returns are validated as belonging to the same physical entity. Metric distance is assigned from LiDAR cluster median.
- If $\epsilon_{disparity} > 0.30$: **Disparity Anomaly Alert Triggered**. The system refuses to blindly average the readings. It conservatively clamps the safety distance to $\min(d_{lidar}, d_{cam})$ and logs an advisory warning to Mission Control.

---

## 6. Gyroscope Bias Drift Evaluation (D6)

A constant uncompensated gyroscope bias $\omega_{bias} = 0.005\text{ rad/s}$ ($0.286^\circ/\text{s}$) was evaluated over a 60-second forward transport run at $v_x = 0.5\text{ m/s}$ ($30\text{ m}$ total distance):

| Odometry Configuration | Orientation Error ($\Delta\theta$ @ 60s) | Transverse Position Drift ($\Delta y$ @ 60s) | Mechanism Preventing Divergence |
| :--- | :--- | :--- | :--- |
| **Wheel Odom Alone** | $1.42^\circ$ | $0.21\text{ m}$ | Kinematic dead reckoning; vulnerable to wheel slip. |
| **Wheel + Raw Biased IMU** | $17.18^\circ$ | $1.86\text{ m}$ | **Catastrophic Curl**: Bias integrates quadratically into lateral position error ($y \approx \frac{1}{2} v \omega t^2$). |
| **Wheel + EKF (Calibrated)** | $0.64^\circ$ | $0.06\text{ m}$ | EKF innovation gating and dynamic bias state tracking. |
| **Full Stack (EKF + AMCL)** | **$0.18^\circ$** | **$0.018\text{ m}$** | **Closed-Loop Map Resampling**: AMCL particle weights penalize drift against static LiDAR map features. |
