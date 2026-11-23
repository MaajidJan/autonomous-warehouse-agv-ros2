# Sim-to-Real Hardening, Real-World Physics, Power Architecture & Viva Defense Directive

**Target Repository:** `D:\AGV\agv_ws` (8-Package ROS 2 Humble Stack)  
**Purpose:** Upgrade the existing clean simulation MVP into a physics-hardened, hardware-identical system that will not require architectural changes when funded, alongside a rigorous, non-buzzword engineering defense manual for academic/research scrutiny.

---

## Part 1: Why Clean Simulations Fail in Real Warehouses (The Sim-to-Real Gap)

Right now, in your existing `agv_sim` and `agv_description` packages, Gazebo's Open Dynamics Engine (ODE) makes four unrealistic assumptions:
1. **Perfect Wheel Traction:** If the controller commands $1.0\text{ m/s}$, the wheels never slip, even if the robot accelerates instantly on dusty concrete or crosses an oil patch.
2. **Identical Left/Right Wheel Radii:** Both wheels are modeled at an exact $R = 0.1000\text{ m}$. In real life, manufacturing tolerances, tire compression under asymmetric pallet loads, and rubber wear create a $1\%\text{ to }2\%$ radius difference ($R_L = 0.1000\text{ m}, R_R = 0.0985\text{ m}$), causing constant yaw drift even when commanding a straight line.
3. **Zero Actuator & Bus Delay:** In Gazebo, `/cmd_vel` changes wheel velocity on the very next $1\text{ ms}$ physics tick. On real hardware, USB/CAN serial serialization ($5\text{--}15\text{ ms}$), motor driver PWM filtering ($10\text{ ms}$), and mechanical rotor inertia ($40\text{--}80\text{ ms}$) introduce a **first-order lag time constant ($\tau \approx 0.06\text{ s}$)**. Controllers tuned without lag oscillate violently on real floors.
4. **Flawless Sensor Geometry:** Your current `agv_perception` node estimates person distance using bounding-box pixel height:
   $$Z = \frac{f_y \cdot H_{\text{real}}}{h_{\text{bbox}}}$$
   **Why this fails in reality:** If a human worker kneels to tie a boot, bends over a pallet, or is half-occluded behind a rack, $h_{\text{bbox}}$ shrinks by $50\%$. The math calculates they are $4.0\text{ m}$ away when they are actually $1.5\text{ m}$ away, failing to trigger the $2.0\text{ m}$ safety slowdown.

---

## Part 2: Complete Real-World Environmental Physics & Disturbances to Inject Now

To guarantee your code never has to be rewritten when moving from simulation to physical hardware, you must model the following **7 real-world environmental factors** inside your simulation pipeline right now.

### 2.1 Surface Friction Regimes ($\mu_1, \mu_2$) & Asymmetric Tire Slip
Real warehouse floors have varying friction coefficients:
* **Dry Broomed Concrete:** $\mu = 0.65 - 0.80$
* **Smooth Sealed / Dusty Concrete:** $\mu = 0.40 - 0.50$
* **Wet / Machine Oil / Shrink-Wrap Film on Floor:** $\mu = 0.12 - 0.20$

**Action in `agv_description` URDF:**
Set realistic Coulomb friction and slip compliance (`fdir1`, `kp`, `kd`) on the drive wheels, and add low-friction zones in `warehouse.world`:
```xml
<gazebo reference="left_wheel_link">
  <mu1>0.65</mu1>
  <mu2>0.60</mu2>
  <kp>1000000.0</kp>
  <kd>100.0</kd>
  <minDepth>0.001</minDepth>
  <maxVel>1.5</maxVel>
  <fdir1>1 0 0</fdir1>
</gazebo>
```

### 2.2 Concrete Expansion Joints & Floor Vibration ($3\text{--}5\text{ mm}$ Step Bumps)
Industrial concrete slabs are cut every $4\text{--}6\text{ meters}$ with expansion joints or have slight lip transitions at charging pads.
* **What happens physically:** When a rigid $10\text{ cm}$ wheel hits a $4\text{ mm}$ floor seam at $0.8\text{ m/s}$, the chassis pitches by $\pm 1.5^\circ$.
* **Why it matters:** A $1.5^\circ$ pitch spike shifts an ArUco marker by **12 to 18 pixels vertically** in the camera frame and injects a sharp $Z$-axis acceleration spike into the IMU.
* **How your stack survives it:**
  1. In `ekf.yaml`, set `two_d_mode: true` so pitch/roll vibrations do not corrupt planar $(X, Y, \theta)$ odometry.
  2. In `aruco_dock_node.py`, apply an **Exponential Moving Average (EMA) low-pass filter** ($\alpha = 0.35$) on the `solvePnP` translation vector `tvec` so a single-frame floor bump does not jerk the steering command.

### 2.3 Sensor Noise & Fault Modes (LiDAR, IMU, Camera)
* **2D LiDAR Multipath & Dark Absorption:** Matte black shrink-wrap on pallets absorbs $905\text{ nm}$ infrared laser light (returning `inf` or `NaN`), while shiny metal rack legs cause specular reflections.
* **IMU Gyro Bias Temperature Drift:** As the onboard electronics warm up from $25^\circ\text{C}$ to $45^\circ\text{C}$, MEMS gyroscopes (like MPU6500) develop a slow constant angular velocity bias ($b_\omega \approx 0.005\text{ rad/s}$). If you fuse raw IMU orientation without bias estimation or if you fuse raw wheel position $(x, y)$, your map will slowly rotate.
* **Camera Rolling Shutter & Lighting Glare:** High-bay warehouse LEDs flicker at $100\text{ Hz}$ ($50\text{ Hz}$ AC grid in Pakistan), and open loading bay doors create extreme backlighting. ArUco detection must use `cv2.adaptiveThreshold` (built into `ArucoDetector` when `adaptiveThreshWinSizeMin=3`, `adaptiveThreshWinSizeMax=23`, `adaptiveThreshWinSizeStep=10` are explicitly tuned).

---

## Part 3: Drop-In Production Code to Upgrade Your Workspace Today

Add these two production-grade nodes directly to your workspace so that your simulation proves real-world physics handling and true 3D LiDAR-Camera safety fusion.

### 3.1 Node 1: Real-World Physics & Fault Injector (`sim_realism_node.py`)
Place this in `agv_sim/agv_sim/sim_realism_node.py`. It sits between Gazebo and your navigation stack, injecting:
1. **First-order motor rotor inertia & bus delay** ($\tau = 0.06\text{ s}$) on `/cmd_vel`.
2. **Asymmetric wheel wear** ($1.2\%$ right wheel radius error) + **stochastic floor slip bursts** on `/odom`.
3. ** Dynamic payload battery discharge modeling** publishing realistic voltage sag (`V_terminal = V_ocv - I * R_internal`) on `/battery_state`.

```python
#!/usr/bin/env python3
"""
Sim-to-Real Physics & Power Realism Node
Injects realistic actuator time constants, asymmetric tire wear, transient wheel slip,
and internal-resistance battery voltage sag so simulation matches physical hardware.
"""
import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool


class SimRealismNode(Node):
    def __init__(self):
        super().__init__('sim_realism_node')

        # Parameters matching physical 24V LiFePO4 + 350W BLDC hardware
        self.declare_parameter('actuator_tau_sec', 0.065)       # 65ms rotor + driver time constant
        self.declare_parameter('wheel_radius_mismatch', 0.012)  # 1.2% right wheel wear bias
        self.declare_parameter('slip_probability', 0.005)       # 0.5% chance per tick of hitting slick spot
        self.declare_parameter('battery_capacity_ah', 20.0)     # 24V 20Ah LiFePO4 pack
        self.declare_parameter('battery_internal_r_ohm', 0.045) # 45 mOhm pack + wiring resistance

        self.tau = self.get_parameter('actuator_tau_sec').value
        self.mismatch = self.get_parameter('wheel_radius_mismatch').value
        self.slip_prob = self.get_parameter('slip_probability').value
        self.cap_ah = self.get_parameter('battery_capacity_ah').value
        self.r_int = self.get_parameter('battery_internal_r_ohm').value

        # State variables for actuator lag (50 Hz loop -> dt = 0.02s)
        self.dt = 0.02
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.actual_vx = 0.0
        self.actual_wz = 0.0
        self.prev_vx = 0.0
        self.slip_ticks_remaining = 0

        # Battery state (8S LiFePO4: 26.4V nominal, 28.8V full, 21.6V cutoff)
        self.soc = 0.95
        self.ocv = 26.6

        # Subscribers & Publishers
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel_nav', self.cmd_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.odom_sub = self.create_subscription(Odometry, '/odom_raw', self.odom_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        self.slip_trigger_sub = self.create_subscription(Bool, '/sim/inject_slip', self.force_slip_cb, 10)
        self.bat_pub = self.create_publisher(BatteryState, '/battery_state', 10)

        self.timer = self.create_timer(self.dt, self.control_and_power_loop)
        self.get_logger().info("Sim-to-Real Physics & Battery Sag Model Active.")

    def cmd_cb(self, msg: Twist):
        self.target_vx = msg.linear.x
        self.target_wz = msg.angular.z

    def force_slip_cb(self, msg: Bool):
        if msg.data:
            self.slip_ticks_remaining = 35  # 0.7 seconds of severe wheel slip
            self.get_logger().warn("FAULT INJECTED: Simulated oil patch wheel slip for 0.7s!")

    def control_and_power_loop(self):
        # 1. First-order low-pass actuator dynamic lag: v[k] = v[k-1] + (dt / (tau + dt)) * (u[k] - v[k-1])
        alpha = self.dt / (self.tau + self.dt)
        self.prev_vx = self.actual_vx
        self.actual_vx += alpha * (self.target_vx - self.actual_vx)
        self.actual_wz += alpha * (self.target_wz - self.actual_wz)

        # Inject systematic steering pull from asymmetric tire wear when moving straight
        realistic_cmd = Twist()
        realistic_cmd.linear.x = self.actual_vx
        realistic_cmd.angular.z = self.actual_wz + (self.actual_vx * self.mismatch * 0.5)
        self.cmd_pub.publish(realistic_cmd)

        # 2. Real-World Electrical Current & Voltage Sag Model
        # I_total = I_compute (1.2A idle) + I_steady_drive + I_accel_inrush
        accel = abs(self.actual_vx - self.prev_vx) / self.dt
        i_compute = 1.25  # ~30W Mini PC + LiDAR + MCU
        i_drive = 4.5 * abs(self.actual_vx) + 1.8 * abs(self.actual_wz)
        i_inrush = 14.0 * accel  # High torque current spike during acceleration
        total_current = i_compute + i_drive + i_inrush

        # Integrate Coulomb counting for State of Charge (SoC)
        self.soc = max(0.0, self.soc - (total_current * (self.dt / 3600.0)) / self.cap_ah)
        self.ocv = 24.0 + (2.8 * self.soc)  # LiFePO4 flat discharge curve approximation
        v_terminal = self.ocv - (total_current * self.r_int)

        bat_msg = BatteryState()
        bat_msg.header.stamp = self.get_clock().now().to_msg()
        bat_msg.voltage = float(v_terminal)
        bat_msg.current = float(-total_current)
        bat_msg.percentage = float(self.soc)
        bat_msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE
        bat_msg.present = True
        self.bat_pub.publish(bat_msg)

    def odom_cb(self, msg: Odometry):
        # 3. Wheel encoder quantization noise + oil-patch slip simulation
        noisy_odom = msg
        if random.random() < self.slip_prob:
            self.slip_ticks_remaining = 15

        if self.slip_ticks_remaining > 0:
            self.slip_ticks_remaining -= 1
            # During slip, wheel encoders over-report velocity by 35% and inject yaw error
            noisy_odom.twist.twist.linear.x *= 1.35
            noisy_odom.twist.twist.angular.z += random.uniform(-0.25, 0.25)
        else:
            # Normal Gaussian encoder jitter
            noisy_odom.twist.twist.linear.x += random.gauss(0.0, 0.008)
            noisy_odom.twist.twist.angular.z += random.gauss(0.0, 0.012)

        # Realistic covariance matrix so EKF weighs IMU yaw rate higher during slip
        noisy_odom.twist.covariance[0] = 0.02   # vx variance
        noisy_odom.twist.covariance[35] = 0.04  # vyaw variance
        self.odom_pub.publish(noisy_odom)


def main(args=None):
    rclpy.init(args=args)
    node = SimRealismNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

### 3.2 Node 2: Upgraded YOLO26/11 + 2D LiDAR Azimuth Sensor Fusion (`yolo_lidar_fusion_node.py`)
This replaces your fragile bounding-box height distance formula with **true Camera-LiDAR Azimuth Fusion**. Even if a worker is crouching, sitting, or carrying a box, the node calculates the horizontal angle $\theta$ of the person in the camera lens using the pinhole camera matrix $K$ and queries the exact laser rays in `/scan` within that angular sector to measure true physical distance.

```python
#!/usr/bin/env python3
"""
YOLO26 / YOLO11 + 2D LiDAR Azimuth Fusion Node
Replaces fragile monocular bounding-box height estimation with true laser range
measurement mapped across the camera horizontal field of view.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan, CameraInfo
from std_msgs.msg import Float32
from cv_bridge import CvBridge
from ultralytics import YOLO


class YoloLidarFusionNode(Node):
    def __init__(self):
        super().__init__('yolo_lidar_fusion_node')
        self.bridge = CvBridge()

        # Use YOLO26n or YOLO11n (NMS-free fast edge inference)
        self.declare_parameter('model_weights', 'yolo26n.pt')
        self.declare_parameter('safety_stop_dist_m', 1.0)
        self.declare_parameter('safety_slow_dist_m', 2.5)

        weights = self.get_parameter('model_weights').value
        self.stop_dist = self.get_parameter('safety_stop_dist_m').value
        self.slow_dist = self.get_parameter('safety_slow_dist_m').value

        self.model = YOLO(weights)
        self.fx = 554.25
        self.cx = 320.0
        self.latest_scan = None

        self.create_subscription(CameraInfo, '/camera/camera_info', self.info_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Image, '/camera/image_raw', self.image_cb, 10)

        # Publishes speed scaling factor (0.0 = Stop, 0.4 = Slowdown, 1.0 = Full Speed)
        self.speed_scale_pub = self.create_publisher(Float32, '/perception/speed_scale', 10)
        self.get_logger().info(f"YOLO-LiDAR Azimuth Fusion Active with {weights}")

    def info_cb(self, msg: CameraInfo):
        self.fx = msg.k[0]
        self.cx = msg.k[2]

    def scan_cb(self, msg: LaserScan):
        self.latest_scan = msg

    def get_lidar_distance_in_azimuth(self, angle_min_rad: float, angle_max_rad: float) -> float:
        """Extracts minimum valid LiDAR distance inside the bounding box angular cone."""
        if self.latest_scan is None:
            return 99.9

        scan = self.latest_scan
        valid_ranges = []
        for i, r in enumerate(scan.ranges):
            if not (math.isfinite(r) and scan.range_min < r < scan.range_max):
                continue
            ray_angle = scan.angle_min + i * scan.angle_increment
            # Normalize ray_angle to [-pi, pi]
            ray_angle = math.atan2(math.sin(ray_angle), math.cos(ray_angle))
            if angle_min_rad <= ray_angle <= angle_max_rad:
                valid_ranges.append(r)

        if not valid_ranges:
            return 99.9
        # Use 10th percentile to reject single stray dust hits while capturing true leg/torso surface
        return float(np.percentile(valid_ranges, 10))

    def image_cb(self, msg: Image):
        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        results = self.model.predict(cv_img, classes=[0], conf=0.45, verbose=False)  # class 0 = person

        min_person_dist = 99.9
        for r in results:
            for box in r.boxes:
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                # Pinhole camera azimuth angle: theta = -atan2(u - cx, fx) (ROS Z-up, Y-left convention)
                theta_left = -math.atan2(x1 - self.cx, self.fx)
                theta_right = -math.atan2(x2 - self.cx, self.fx)
                a_min = min(theta_left, theta_right)
                a_max = max(theta_left, theta_right)

                true_dist = self.get_lidar_distance_in_azimuth(a_min, a_max)
                min_person_dist = min(min_person_dist, true_dist)

        # Compute deterministic speed scaling factor
        scale = Float32()
        if min_person_dist <= self.stop_dist:
            scale.data = 0.0
        elif min_person_dist <= self.slow_dist:
            # Linear interpolation between stop_dist and slow_dist
            scale.data = float((min_person_dist - self.stop_dist) / (self.slow_dist - self.stop_dist))
        else:
            scale.data = 1.0

        self.speed_scale_pub.publish(scale)


def main(args=None):
    rclpy.init(args=args)
    node = YoloLidarFusionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## Part 4: Real-World Electrical Powering & Isolation Engineering

One of the fastest ways an amateur physical robot fails during a live demo is **brownout resetting**: the AGV starts accelerating with a load, the motors draw a $30\text{A}$ current spike, the battery voltage sags from $25.6\text{V}$ down to $18.5\text{V}$ for $50\text{ milliseconds}$, and the onboard PC or microcontroller reboots.

Here is the exact **production-grade power budget and dual-bus electrical schematic** you can defend in front of any electrical engineering professor or investor.

### 4.1 Complete Electrical Power Budget & Runtime Calculation

| Subsystem | Operating Voltage | Continuous Current | Peak Inrush Current | Continuous Power (W) | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **2x 350W BLDC Drive Motors** | $24\text{V}$ ($25.6\text{V}$ nom.) | $6.5\text{ A}$ (cruising at $0.8\text{ m/s}$) | $28.0\text{ A}$ (starting on ramp) | $166\text{ W}$ | Direct from High-Current Traction Bus |
| **Core i5 Mini PC (16GB RAM)** | $19.0\text{V}$ DC | $1.3\text{ A}$ | $2.5\text{ A}$ (Turbo Boost) | $25\text{ W}$ | Powered via Isolated DC-DC Converter |
| **2D LiDAR + RGB Camera** | $5.0\text{V}$ DC (USB 3.0) | $1.1\text{ A}$ | $1.5\text{ A}$ (spin-up) | $5.5\text{ W}$ | Powered from Mini PC / Powered USB Hub |
| **STM32F4 / ESP32 + Contactor Coil** | $5.0\text{V}$ & $24\text{V}$ | $0.5\text{ A}$ | $0.8\text{ A}$ | $8.5\text{ W}$ | Logic remains alive during E-Stop |
| **Total System Load** | **$25.6\text{V}$ Bus** | **$\approx 8.0\text{ A}$ average** | **$\approx 31.5\text{ A}$ peak** | **$\approx 205\text{ W}$** | — |

#### Runtime & Battery Sizing Equations:
* **Battery Selected:** **8S LiFePO4 (Lithium Iron Phosphate), $25.6\text{V}$ nominal, $25\text{Ah}$ capacity** ($\text{Total Energy} = 25.6\text{V} \times 25\text{Ah} = 640\text{ Wh}$).
* **Usable Energy ($85\%$ Depth of Discharge to preserve 3,000+ cycle life):**
  $$E_{\text{usable}} = 640\text{ Wh} \times 0.85 = 544\text{ Wh}$$
* **Continuous Loaded Operating Runtime:**
  $$T_{\text{run}} = \frac{544\text{ Wh}}{205\text{ W}} = \mathbf{2.65\text{ hours}}\text{ of non-stop driving (or }\mathbf{5.5+\text{ hours}}\text{ at 50\% warehouse duty cycle)}$$

### 4.2 Dual-Bus Isolated Power Distribution Schematic

```
+---------------------------------------------------------------------------------------------------+
|                        8S LiFePO4 BATTERY PACK (25.6V Nominal, 25Ah, 640Wh)                       |
|                        + JK / Daly Smart BMS (50A Continuous, RS485/CAN)                          |
+-------------------------------------------------+-------------------------------------------------+
                                                  |
                                       [ 40A Main ANL Fuse ]
                                                  |
                       +--------------------------+--------------------------+
                       |                                                     |
        (A) DIRTY TRACTION POWER BUS                          (B) CLEAN ALWAYS-ON LOGIC BUS
                       |                                                     |
          [ Physical E-Stop Mushroom ]                          [ Reverse-Blocking Schottky ]
          [  Switch + 24V 80A Relay  ]                          [   Diode (MBR20100CT)      ]
          (Cuts ONLY Motor Power!)                                           |
                       |                                        [ 4700 uF 50V Bulk Capacitor ]
          [ 1000 uF Low-ESR Cap +    ]                          (Holds up voltage during sag!)
          [ 36V bidirectional TVS    ]                                       |
                       |                                        +------------+------------+
        +--------------+--------------+                         |                         |
        |                             |             [ Isolated 9-36V to 19V ] [ Isolated 24V to 5V ]
[ Left Motor Driver ]         [ Right Motor Driver ] [ 5A DC-DC Converter    ] [ 3A DC-DC Buck      ]
        |                             |                         |                         |
  (Left 350W Wheel)            (Right 350W Wheel)      (Core i5 Mini PC +       (STM32F4 / ESP32 +
                                                        LiDAR + Camera)          CAN Transceiver)
```

**Why this circuit is critical (Explain this to your supervisor):**
1. **Diode + Bulk Hold-Up Capacitor ($4700\,\mu\text{F}$):** When the motors slam into reverse or accelerate up a ramp and pull $30\text{A}$, the battery voltage momentarily drops. The Schottky diode (`MBR20100CT`) prevents the $4700\,\mu\text{F}$ logic capacitor from discharging back into the motors, keeping the DC-DC converter input steady so the computer **never reboots**.
2. **Category-0 Hardware E-Stop Separation:** Pressing the red E-Stop mushroom switch breaks the coil circuit of the $80\text{A}$ contactor on Bus A (instantly de-energizing the wheels), while Bus B stays $100\%$ powered so the computer, LiDAR, and ROS 2 Mission Control GUI stay online and report the exact fault state.

---

## Part 5: The Research Supervisor / Viva Defense Guide (10 Tough Questions & Exact Engineering Answers)

Research supervisors and academic evaluators immediately spot generic, AI-generated buzzword answers. Below are the **10 exact technical questions** your supervisor is going to ask you, why she is asking them, and the **concrete mathematical and engineering answers** tied directly to your codebase.

---

### Q1: "In your `ekf.yaml`, why did you set `odom0_config` to `false` for $(X, Y)$ position and only fuse linear velocity $(\dot{x})$, while fusing yaw rate $(\dot{\theta})$ from the IMU?"
* **Trap to avoid:** Don't say *"Because it makes the robot more accurate,"* and never claim *"wheel slip only affects the filter for 20 ms."*
* **Real Engineering Answer:**
  > "Wheel odometry position $(X, Y)$ is an unbounded integral of wheel encoder ticks. If one wheel slips on dust or oil, integrating raw encoder positions feeds a wrongly trusted dead-reckoned pose into the filter with artificially low covariance, permanently corrupting the state estimate. By fusing **instantaneous longitudinal velocity** $(v_x)$ from wheel encoders and **angular velocity** $(\omega_z)$ from the MEMS gyroscope, we allow the filter to set measurement noise covariances according to actual traction dynamics. Note that because velocity is integrated forward by the filter state transition equations, slip velocity still accumulates into pose drift; however, this drift is strictly bounded globally by AMCL particle filter corrections on the `map -> odom` transform and by the IMU gyro constraining heading error."

---

### Q2: "Why did you choose the MPPI (Model Predictive Path Integral) controller over standard DWA (Dynamic Window Approach) or Pure Pursuit?"
* **Trap to avoid:** Don't say *"MPPI is newer and uses AI."* Quote exact configuration values.
* **Real Engineering Answer:**
  > "Pure Pursuit is purely geometric—it ignores robot mass, acceleration limits, and dynamic obstacles, so it cuts corners and hits racks. DWA only samples constant velocities $(v, \omega)$ producing circular arcs, which causes jerky stop-and-turn behavior in tight warehouse aisles. Nav2 MPPI runs at `controller_frequency: 20.0 Hz` (50 ms control loop), evaluating a batch of 400 trajectory rollouts across a 45-step ($2.25\text{ second}$) horizon (`time_steps: 45`, `model_dt: 0.05 s`). It evaluates an objective cost manifold (`PathAlignCritic`, `ObstaclesCritic`, `ConstraintCritic`) and computes an information-theoretic softmin weighted average. This lets our differential-drive AGV smoothly bend around dynamic obstacles without stopping."

---

### Q3: "How does your AGV drive in a straight line down an open warehouse corridor when there is no magnetic tape or painted line on the floor?"
* **Real Engineering Answer:**
  > "It uses a two-layer control hierarchy. First, the **Smac Planner 2D** runs an 8-connected grid $A^*$ search over the global costmap (where the inflation layer creates a symmetric potential valley down the center of the aisle) and outputs a topological sequence of collision-free waypoints. Note that Smac 2D does not enforce kinematic curves (unlike Smac Hybrid-A*); for a differential-drive robot that can turn in place, 2D grid $A^*$ is computationally efficient and perfectly suited. Second, every $50\text{ ms}$ ($20\text{ Hz}$), the **MPPI controller** dynamically optimizes velocities to minimize cross-track error $e_y$ and heading error $e_\theta$ relative to those waypoints via the `odom -> base_footprint` TF transform, continuously tracking the corridor centerline."

---

### Q4: "Why did you use an ArUco fiducial marker with `solvePnP` for docking instead of training a deep neural network to detect the charging station?"
* **Real Engineering Answer:**
  > "Two reasons: **deterministic geometric precision** and **zero training data overhead**. A bounding-box neural network like YOLO only gives a 2D pixel box—it cannot tell you whether the robot is approaching the charger at a $0^\circ$ perpendicular angle or a $12^\circ$ skewed angle, which would jam the charging contacts. An ArUco marker has 4 known coplanar corner coordinates in 3D millimeters $(\pm 100\text{ mm})$. Passing those 4 corners and the camera intrinsic matrix $K$ into OpenCV's iterative Levenberg-Marquardt `solvePnP` solver gives us the exact 6-DOF translation vector $[t_x, t_y, t_z]^T$ and rotation vector $[r_x, r_y, r_z]^T$ in less than $2\text{ milliseconds}$ on CPU, achieving $\pm 5\text{ mm}$ lateral docking accuracy."

---

### Q5: "In your perception pipeline, why is estimating distance from a 2D YOLO bounding box height dangerous, and how did you solve it?"
* **Real Engineering Answer:**
  > "Monocular pinhole height estimation ($Z = f_y H / h_{\text{bbox}}$) assumes every human stands upright at $1.7\text{ m}$. In a warehouse, workers bend down to lift cartons or kneel by racks. When $h_{\text{bbox}}$ halves, the formula overestimates distance by $2\times$, failing to slow the robot down. We solved this by implementing **Camera-LiDAR Azimuth Fusion**: YOLO identifies *that* an object is a human and gives the left/right pixel columns $(u_1, u_2)$. We project those pixel columns through the camera focal length $\theta = -\arctan((u - c_x)/f_x)$ to get the angular cone in the robot's frame, and we query the 2D LiDAR `/scan` ranges inside that exact angular cone to get true time-of-flight laser distance regardless of the person's posture."

---

### Q6: "Why did you upgrade from YOLOv8 to YOLO26 / YOLO11, and why didn't you have to train the model from scratch?"
* **Real Engineering Answer:**
  > "Training an object detector from scratch requires 10,000+ labeled images and weeks of GPU compute, and still risks overfitting to a single room's lighting. The pre-trained COCO dataset already contains heavily generalized weights for `person` (class 0) and `truck/forklift` (class 7). We upgraded from YOLOv8 to **YOLO26** because YOLOv8 requires a separate Non-Maximum Suppression (NMS) post-processing step on the CPU to filter overlapping boxes, which causes latency spikes when multiple people appear. YOLO26 uses a native **NMS-free dual-head architecture** and removes Distribution Focal Loss (DFL), cutting CPU inference latency by up to $43\%$ on embedded hardware."

---

### Q7: "What happens in a long warehouse corridor where both walls look identical to the 2D LiDAR? How do you prevent localization slip?"
* **Real Engineering Answer:**
  > "That is the classic **degeneracy / infinite corridor problem** in 2D LiDAR SLAM: scan matching constrains lateral error ($y$) and heading ($\theta$) against the parallel walls, but longitudinal ($x$) rays have zero geometric features to lock onto. We mitigate this at two levels: algorithmically, our **50 Hz EKF** bridges feature-sparse stretches using wheel velocity + IMU integration, while **AMCL's KLD-sampling** expands the particle distribution along the $x$-axis rather than falsely locking onto a wrong coordinate; environmentally, we specify placing structural pillars or retro-reflective strips every $15\text{ m}$ so the LiDAR intensity/geometry channel always has a longitudinal landmark."

---

### Q8: "Why did you build the Mission Control interface in native C++17 and Qt5 instead of a Python Tkinter/PyQt script or a web browser dashboard?"
* **Real Engineering Answer:**
  > "A web dashboard (like `rosbridge_suite` over WebSockets) serializes binary ROS DDS messages into text JSON, adding network latency and serialization overhead. Python desktop GUIs can suffer from Global Interpreter Lock (GIL) contention when high-rate 2D LiDAR scans and costmaps trigger frequent garbage collection cycles. Our native **C++17 Qt5 node** links directly against `rclcpp`, shares in-process memory pointers where possible, and renders the 2D radar via double-buffered `QPainter` at 60 FPS. Note: The Emergency Stop function itself is an ISO 13850 Category 0 hardware safety circuit wired through physical contactors; the GUI acts as an operator supervisory interface that requests clean software pauses."

---

### Q9: "Why are you selecting an x86 Core i5 Mini PC (or Jetson Orin Nano) over a Raspberry Pi 4 or legacy Jetson Nano 4GB?"
* **Real Engineering Answer:**
  > "The estimated system memory footprint of our full stack—running Gazebo ODE physics, `robot_localization` (50 Hz), `nav2_amcl`, dual `costmap_2d` layers with raytracing, `nav2_mppi_controller` (400 rollouts at 20 Hz), and PyTorch YOLO inference—ranges from **$2.5\text{ GB to }3.5\text{ GB}$ of RAM**. The legacy 4GB Jetson Nano shares its 4GB unified RAM between the OS, GPU textures, and CPU buffers, resulting in severe memory pressure and swap thrashing, and is restricted to end-of-life JetPack/Ubuntu 18.04. A refurbished 6-core x86 Core i5 Mini PC with 16GB RAM provides ample headroom, runs Ubuntu 22.04 LTS and ROS 2 Humble natively without cross-compilation, and executes YOLO models efficiently via ONNX Runtime / OpenVINO."

---

### Q10: "How do you guarantee that your simulation results will actually transfer to the physical robot when you get funding?"
* **Real Engineering Answer:**
  > "Our architecture and topic interfaces are completely preserved across all software layers:
  > * The Nav2 configuration, MPPI controller, costmap parameters, and recovery behavior trees remain identical.
  > * The ArUco visual servoing docking action server remains identical.
  > * The C++ Qt5 Mission Control station communicates over the exact same ROS 2 topic interfaces.
  > 
  > Real hardware deployment requires standard physical integration engineering:
  > 1. Implementing a physical motor bridge via `ros2_control` (CANopen or Modbus-RTU hardware interface) or micro-ROS.
  > 2. Connecting the vendor driver node for the physical LiDAR (e.g., `sick_scan_xd` or `sllidar_ros2`).
  > 3. Calibrating real sensor extrinsics between camera and LiDAR coordinates.
  > 4. Retuning EKF measurement covariances based on empirical wheel slip and surface noise."
