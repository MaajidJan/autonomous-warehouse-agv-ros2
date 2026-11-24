# Autonomous Warehouse AGV — Complete System Guide, Block Diagrams & Actual Truth Reference

> **Purpose of this file:** If you are new to this project or preparing for a demonstration / viva exam, read this single document. It explains **how every part of the AGV works in plain English**, provides **visual block diagrams and flowcharts**, and states the **100% honest technical truth** of what is running in the simulation.

---

## 1. The Big Picture (In Plain English)

Imagine an Amazon / Kiva warehouse robot. Its job is to:
1. **Know where it is** in a $20\text{ m} \times 20\text{ m}$ warehouse without GPS (**Sensor Fusion + Localization**).
2. **Plan a safe path and drive** around storage racks and obstacles without driving in circles (**Autonomous Navigation**).
3. **See obstacles and cargo pods** using its front camera and 2D laser scanner (**DIP + YOLOv8 + LiDAR Sensor Fusion**).
4. **Pick and Place Cargo Pods:** Drive directly underneath a 4-legged cargo stand at **Station 1 `(4.0, 6.5)`**, physically raise its electric scissor lift deck by **80 mm** to lift the cargo pod **60 mm off the floor**, weigh the payload (`kg`), carry it across the warehouse to the **Station 3 Drop Zone `(-4.0, -6.5)`**, lower the deck to place the pod on the floor, and return to **Home `(0.0, 0.0)`**.
5. **Be Controlled from a Custom Operator App:** A native C++ / Qt5 **Mission Control Station** shows a live 2D radar map, live annotated camera feed, battery/speed telemetry, lift height gauge, payload weight, safety interlocks, and one-click station dispatch.

---

## 2. Master System Block Diagram

```mermaid
flowchart TD
    subgraph SIM["1. GAZEBO CLASSIC 11 PHYSICS ENGINE (1000 Hz ODE Solver)"]
        WORLD["Warehouse World (20m x 20m)\n4 Storage Racks, Columns, Staging Crate\nCargo Pod #1 at Station 1 (4.0, 6.5)\nEmpty Drop Pad at Station 3 (-4.0, -6.5)"]
        CHASSIS["Differential-Drive AGV (0.80m x 0.60m)\n2 Drive Wheels + 2 Casters\nPrismatic Electric Lift Deck (0 to 80 mm)"]
    end

    subgraph SENSORS["2. ONBOARD VIRTUAL SENSORS"]
        ENC["Wheel Encoders\n/odom_raw (50 Hz)"]
        IMU["9-DOF MEMS IMU\n/imu/data (100 Hz)"]
        LIDAR["360° 2D Safety LiDAR (z = 0.41m)\n/scan (20 Hz, 640 rays)"]
        CAM["Front RGB Camera (640x480)\n/camera/image_raw (10 Hz)"]
        JOINTS["Gazebo Joint State Sensor\n/joint_states (50 Hz: lift_joint + wheels)"]
        LOADCELL["Gazebo Lift Deck Contact Sensor\n/lift_deck/contacts (50 Hz ODE Force)"]
    end

    subgraph FUSION["3. STATE ESTIMATION & LOCALIZATION"]
        RSP["robot_state_publisher\nFixed + Lift Deck TF Tree"]
        EKF["EKF Sensor Fusion (robot_localization)\nFuses /odom_raw + /imu/data\nPublishes /odometry/filtered & odom -> base_footprint"]
        AMCL["AMCL Particle Filter (or SLAM Toolbox)\nMatches /scan against warehouse_map.yaml\nPublishes map -> odom (2 to 6 cm accuracy)"]
    end

    subgraph NAV["4. AUTONOMOUS NAVIGATION (Nav2 Stack)"]
        COSTMAP["Global & Local 2D Costmaps\nStatic Map + Live LiDAR Obstacle Inflation"]
        SMAC["Global Planner: SmacPlanner2D\n8-Connected Cost-Aware A* Path (/plan)"]
        RPP["Local Controller: Regulated Pure Pursuit (20 Hz)\nRotate-to-Heading + Curvature/Cost Slowdown\nCommands /cmd_vel"]
    end

    subgraph PERCEPTION["5. CAMERA + LiDAR PERCEPTION & DOCKING"]
        DIP_YOLO["Hybrid DIP + YOLOv8 + LiDAR Fusion Node\nOpenCV HSV/Contour + Azimuth Laser Clustering\nPublishes /perception/annotated_image & /perception/speed_scale"]
        ARUCO["ArUco Fiducial Docking Node\n6-DOF solvePnP Marker Alignment\nPublishes /docking/status"]
    end

    subgraph CARGO["6. PHYSICAL PICK-AND-PLACE LIFT SUPERVISOR"]
        CARGO_FSM["AGV Cargo Node (13-State FSM)\nDrives Gazebo lift_joint via /apply_joint_effort (5500 N)\nReads Real Contact Weight (kg) & CoG Offset\nSwitches Loaded Footprint & Nav2 Speed (0.50 -> 0.30 m/s)"]
    end

    subgraph GUI["7. NATIVE C++ / QT5 MISSION CONTROL STATION"]
        UI["Interactive 2D Radar Map + Live Annotated Camera\nStation Dispatch + Autonomous Pick-and-Place Sequencer\nSemi-Auto CONFIRM LIFT / CONFIRM DROP + Fault Reset"]
    end

    SIM --> SENSORS
    JOINTS --> RSP
    ENC --> EKF
    IMU --> EKF
    EKF --> AMCL
    LIDAR --> AMCL
    LIDAR --> COSTMAP
    AMCL --> COSTMAP
    COSTMAP --> SMAC
    SMAC --> RPP
    RPP -->|"Velocity Commands (/cmd_vel)"| CHASSIS
    CAM --> DIP_YOLO
    LIDAR --> DIP_YOLO
    CAM --> ARUCO
    JOINTS --> CARGO_FSM
    LOADCELL --> CARGO_FSM
    ARUCO --> CARGO_FSM
    CARGO_FSM -->|"Physical Force (/apply_joint_effort)"| CHASSIS
    CARGO_FSM -->|"Dynamic Footprint & Speed"| NAV
    DIP_YOLO -->|"Annotated Video + Speed Scale"| UI
    CARGO_FSM <-->|"Cargo Commands & Telemetry"| UI
    NAV <-->|"NavigateToPose Action"| UI
```

---

## 3. Coordinate Frame (TF) Tree — Who Owns What?

In ROS 2, every part of the robot has a 3D coordinate frame. A critical rule in robotics is **Single Transform Ownership**: **only ONE node is allowed to publish each parent $\to$ child arrow**. If two nodes publish the same arrow, the robot jumps back and forth and drives in circles.

```mermaid
flowchart LR
    MAP["map\n(Global Warehouse Floor)"]
    ODOM["odom\n(Smooth Local Starting Point)"]
    BF["base_footprint\n(Point on Floor Under Robot Center)"]
    BL["base_link\n(Chassis Center, z = +0.08m)"]
    LIFT["lift_deck_link\n(Actuated Top Deck, z = +0.20m to +0.28m)"]
    LASER["laser_link / laser_frame\n(2D LiDAR Turret, x = +0.28m, z = +0.33m)"]
    CAMF["camera_link / camera_optical_frame\n(Front Camera, x = +0.39m, z = +0.10m)"]
    IMUF["imu_link / imu_frame\n(Center Gyro/Accel, z = +0.04m)"]
    WHEELS["left_wheel_link & right_wheel_link\n(Drive Wheels, y = +/-0.26m)"]

    MAP -->|"Owned ONLY by: amcl\n(or slam_toolbox in SLAM mode)"| ODOM
    ODOM -->|"Owned ONLY by: ekf_filter_node (9.97 Hz)\n(diff_drive publish_odom_tf = false)"| BF
    BF -->|"Owned by: robot_state_publisher"| BL
    BL -->|"Owned by: robot_state_publisher\n(Driven by Gazebo /joint_states at 50 Hz)"| LIFT
    BL -->|"Owned by: robot_state_publisher"| LASER
    BL -->|"Owned by: robot_state_publisher"| CAMF
    BL -->|"Owned by: robot_state_publisher"| IMUF
    BL -->|"Owned by: robot_state_publisher"| WHEELS
```

### Why the RViz `RobotModel` Error Happened Before (and How We Fixed It)
- **Before:** Gazebo's `diff_drive` plugin only published the wheel joints. Nothing in Gazebo published `lift_joint` to `/joint_states`. So `robot_state_publisher` didn't know what height `lift_deck_link` was at, causing RViz to show a red error: `No transform from [lift_deck_link] to [map]`.
- **The Fix:** We added `libgazebo_ros_joint_state_publisher.so` directly inside [agv_gazebo.xacro](file:///d:/AGV/agv_ws/src/agv_description/urdf/agv_gazebo.xacro). Now Gazebo continuously broadcasts the real physical height of `lift_joint` (`0.000 m` to `0.080 m`) at 50 Hz in every launch mode.

---

## 4. How the 3 Sensor Fusion Systems Work

Instead of trying to cram cameras, lasers, wheels, and load cells into one giant math equation, the AGV uses **three specialized sensor fusion loops**, each running at its own natural frequency:

```mermaid
flowchart LR
    subgraph F1["FUSION 1: Local Odometry (50 Hz EKF)"]
        W1["Wheel Encoders (/odom_raw)\nLinear Speed vx"] --> EKF1["Extended Kalman Filter\n(ekf_filter_node)"]
        I1["MEMS IMU (/imu/data)\nGyro Yaw Rate wz"] --> EKF1
        EKF1 --> OUT1["/odometry/filtered\nSmooth odom -> base_footprint"]
    end

    subgraph F2["FUSION 2: Global Localization (AMCL)"]
        OUT1 --> AMCL1["AMCL Particle Filter"]
        L1["2D LiDAR (/scan)\n640 Laser Beams"] --> AMCL1
        M1["Calibrated Map\nwarehouse_map.yaml\nOrigin: [-11.963, -11.991]"] --> AMCL1
        AMCL1 --> OUT2["map -> odom Correction\nEliminates Wheel Slip Drift\n(2 to 6 cm accuracy)"]
    end

    subgraph F3["FUSION 3: Camera DIP/YOLO + 2D LiDAR Azimuth Fusion"]
        C1["RGB Camera (/camera/image_raw)\nOpenCV HSV Contour DIP + YOLOv8"] -->|"2D Bounding Box [x1, y1, x2, y2]\n-> Pinhole Angle Cone [θ_min, θ_max]"| AZ["Azimuth Ray Clustering\n(Extrinsic Offset Δx = 0.11m)"]
        L2["2D LiDAR (/scan)\nRange & Angle (r, θ)"] --> AZ
        AZ --> OUT3["True Object Distance (Lidar: X.XX m)\n/perception/annotated_image\n/perception/speed_scale"]
    end
```

### Plain-English Explanation of Camera + LiDAR Sensor Fusion (DIP + YOLO)
1. **What the Camera is good at:** Seeing *what* an object is and its color/shape (e.g., **Amber Cargo Pod 1**, **Green Cargo Pod 2**, **Red Obstacle Crate**, **Blue Storage Rack**, or a **Person**).
2. **What the Camera is bad at:** Guessing exact distance in meters from a 2D picture (monocular depth guessing fails if an object is tilted or partially hidden).
3. **What the 2D LiDAR is good at:** Measuring exact distance in meters (`±8 mm` precision), **but** it is color-blind and only sees a flat 2D line of dots.
4. **How We Fuse Them in [yolo_lidar_fusion_node.py](file:///d:/AGV/agv_ws/src/agv_perception/agv_perception/yolo_lidar_fusion_node.py):**
   - **Step A (OpenCV Digital Image Processing — DIP):** Every frame is smoothed with a $5\times 5$ Gaussian filter, converted from BGR to **HSV color space**, segmented with multi-band color masks, cleaned with morphological closing, and traced with `cv2.findContours` to get bounding boxes $[x_1, y_1, x_2, y_2]$ in `< 1.5 ms` (using almost zero CPU!). When a CUDA GPU is active, YOLOv8 also runs in parallel to detect people/vehicles.
   - **Step B (Pinhole Camera Angle Projection):** Using the camera focal length ($f_x = 554.25\text{ px}$) and image center ($c_x = 320.0\text{ px}$), the left and right edges of the box are converted into horizontal angles:
     $$\theta_{\text{left}} = -\arctan\left(\frac{x_1 - c_x}{f_x}\right), \quad \theta_{\text{right}} = -\arctan\left(\frac{x_2 - c_x}{f_x}\right)$$
   - **Step C (LiDAR Extrinsic Transformation & Clustering):** The node takes all 2D LiDAR points $(r_i, \theta_i)$, shifts them forward by the **$0.11\text{ m}$ distance** between the LiDAR turret ($x = 0.28\text{ m}$) and the front camera ($x = 0.39\text{ m}$), grabs the laser rays falling inside $[\theta_{\min}, \theta_{\max}]$, clusters them, and takes the median cluster distance as the **true physical distance** (`Lidar: X.XX m`).

---

## 5. How Autonomous Navigation Works (And Why It Never Circles Now)

```mermaid
sequenceDiagram
    participant User as Operator / Mission Control
    participant BT as Nav2 Behavior Tree (10 Hz)
    participant Smac as SmacPlanner2D (Global A*)
    participant RPP as Regulated Pure Pursuit (20 Hz)
    participant AGV as Gazebo Differential Drive

    User->>BT: Send Goal Pose (e.g. Station 1: X=4.0, Y=6.5, Yaw=90°)
    BT->>Smac: Compute Global Path around Racks & Walls
    Smac-->>BT: Optimal 2D Waypoint Path (/plan)
    loop Every 50 ms (20 Hz Control Loop)
        BT->>RPP: Follow Global Path
        alt Heading Error > 45° (0.785 rad)
            RPP->>AGV: Stop forward motion (vx = 0), Rotate in place (wz = 0.8 rad/s)
        else Heading Aligned with Path
            RPP->>AGV: Track lookahead carrot (vx up to 0.50 m/s, slowed on curves & near obstacles)
        end
        alt Within 0.12 m of Goal Position
            RPP->>AGV: Rotate in place to final goal Yaw (within 0.12 rad = 6.87°)
        end
    end
    RPP-->>User: Goal Succeeded (Action Status Code = 4)
```

### Why Does Average Speed Equal ~0.25–0.35 m/s When Max Speed Is 0.50 m/s?
In our acceptance tests, `desired_linear_vel` is set to **`0.50 m/s`**, and the robot reaches **`0.50 m/s` peak speed** on straight corridors. The average end-to-end speed is ~0.25–0.35 m/s for four intentional engineering reasons:
1. **In-Place Rotation (`use_rotate_to_heading: true`):** At the start and end of a goal, the robot stops forward motion ($v_x = 0$) for ~2–3 seconds to pivot in place toward the path/goal heading.
2. **Curvature Slowdown (`use_regulated_linear_velocity_scaling: true`):** On $90^\circ$ aisle corners, RPP automatically reduces forward speed so the robot doesn't overshoot the turn.
3. **Obstacle Proximity Slowdown (`use_cost_regulated_linear_velocity_scaling: true`):** When driving between storage racks or sliding between the legs of a cargo pod, RPP scales speed down for safety.
4. **Smooth Arrival Ramp (`approach_velocity_scaling_dist: 0.80` m):** Over the final 0.80 m, the robot smoothly decelerates so it stops within $\le 0.12\text{ m}$ without skidding.

---

## 6. How the Real Physical Pick-and-Place (Loading & Unloading) System Works

This is one of the most important parts of the system. Here is the **exact mechanical and software truth** of how payload loading and unloading works in Gazebo:

### A. Physical Clearances (Why the AGV Can Slide Under the Pod and Lift It)

| Component | Height Above Floor ($Z$) | Horizontal Size ($X \times Y$) | Purpose |
|---|---|---|---|
| **AGV Chassis + Lowered Lift Deck** | **$0.300\text{ m}$** ($300\text{ mm}$) | $0.80\text{ m} \times 0.60\text{ m}$ (Corner radius $0.500\text{ m}$) | Slides cleanly underneath the cargo pod with **$20\text{ mm}$ vertical air gap**. |
| **Cargo Pod Underside Lift Plate** | **$0.320\text{ m}$** ($320\text{ mm}$) | $0.64\text{ m} \times 0.52\text{ m}$ ($\mu = 2.0$ high friction) | Sits $20\text{ mm}$ above the lowered AGV deck when resting on its 4 legs. |
| **Cargo Pod 4 Corner Legs** | $0.000\text{ m}$ to $0.320\text{ m}$ | Placed at **$\pm 0.55\text{ m} \times \pm 0.55\text{ m}$** ($1.06\text{ m}$ clear inner width) | Inner radius ($0.530\text{ m}$) is wider than the AGV's diagonal corner radius ($0.500\text{ m}$), so the AGV can **drive under and rotate $360^\circ$ in place without touching the legs**! |
| **AGV Raised Lift Deck (`lift_joint = +80 mm`)** | **$0.380\text{ m}$** ($380\text{ mm}$) | $0.68\text{ m} \times 0.52\text{ m}$ ($\mu = 2.0$ high friction) | Contacts the pod plate at $+20\text{ mm}$ stroke and **physically lifts the entire cargo pod $60\text{ mm}$ off the floor**! |
| **2D LiDAR Scan Plane (`laser_link`)** | **$0.410\text{ m}$** ($410\text{ mm}$) | $360^\circ$ horizontal laser disc | Elevated on a pedestal so the laser rays pass **above** the raised $380\text{ mm}$ deck/plate and **below** the pod's upper cargo box ($460-700\text{ mm}$) — **zero LiDAR self-blinding!** |

### B. Pick-and-Place State Machine Diagram

```mermaid
stateDiagram-v2
    [*] --> IDLE: Deck Lowered (0 mm, 0.0 kg)
    IDLE --> APPROACH: "LOAD" Command / Arrival at Station 1 (4.0, 6.5)
    APPROACH --> ALIGN: Visual / Pose Alignment Under Pod Tunnel
    ALIGN --> WAIT_OPERATOR_CONFIRM_LIFT: Aligned Under Pod
    WAIT_OPERATOR_CONFIRM_LIFT --> LIFTING: Operator Clicks "CONFIRM LIFT" (or Auto-Mission Active)
    LIFTING --> VERIFY_LOAD: Gazebo /apply_joint_effort (+5500 N) -> lift_joint reaches 80.0 mm
    VERIFY_LOAD --> LOADED: Gazebo Contact Sensor (/lift_deck/contacts) verifies Mass <= 250 kg & CoG <= 50 mm
    VERIFY_LOAD --> FAULT: Overload (> 250 kg) or Off-Center (> 50 mm) -> Auto-Lower Deck!
    LOADED --> TRANSPORT: Switch Footprint (0.88x0.68m) & Speed (0.30 m/s) -> Drive to Station 3 (-4.0, -6.5)
    TRANSPORT --> ARRIVE: Arrived at Station 3 Empty Drop Pad (-4.0, -6.5)
    ARRIVE --> WAIT_OPERATOR_CONFIRM_DROP: Ready to Place Pod
    WAIT_OPERATOR_CONFIRM_DROP --> LOWERING: Operator Clicks "CONFIRM DROP" (or Auto-Mission Active)
    LOWERING --> VERIFY_EMPTY: Gazebo /apply_joint_effort (-600 N) -> lift_joint lowers to 0.0 mm, Pod rests on floor
    VERIFY_EMPTY --> RETREAT: Contact Load = 0.0 kg -> Restore Unloaded Footprint & 0.50 m/s Speed
    RETREAT --> IDLE: Drive out from under placed pod & return to Home (0.0, 0.0)
    FAULT --> IDLE: Operator Clicks "RESET FAULT"
```

### C. How to Run the Full Pick-and-Place in Mission Control
You have **two ways** to operate the loading and unloading system in the Mission Control GUI:
1. **One-Click Full Autonomous Pick-and-Place Mission:**
   - Click the purple button **`🚀 RUN FULL AUTONOMOUS CARGO MISSION`**.
   - Watch the 4 steps happen automatically:
     - **Step 1/4:** AGV drives from Home `(0.0, 0.0)` directly underneath the **Amber Cargo Pod #1** at **Station 1 `(4.0, 6.5)`**.
     - **Step 2/4:** The electric lift deck physically rises **80 mm**, lifting the Amber Pod **60 mm into the air**, and the Gazebo contact sensor weighs it (**`~49.5 kg`**).
     - **Step 3/4:** Carrying the Amber Pod on its back at `0.30 m/s`, the AGV navigates across the warehouse to the empty **Orange Delivery Drop Pad at Station 3 `(-4.0, -6.5)`**.
     - **Step 4/4:** The electric lift deck lowers to **0 mm**, placing the Amber Pod down on the floor at Station 3, and the empty AGV drives back out to **Home `(0.0, 0.0)`**!
2. **Semi-Automatic (Operator-Confirmed Safety Mode):**
   - Uncheck `Autonomous Auto-Handling`.
   - Click **`[1] Station 1: Inbound Receiving (Pick Pod #1)`** to drive under the pod.
   - Click **`⏏ RAISE LIFT (LOAD)`** $\to$ notice the lift refuses to move until you authorize it (`⏳ AWAITING OPERATOR CONFIRM: LIFT`).
   - Click the green **`✅ CONFIRM LIFT`** button $\to$ the deck rises 80 mm and lifts the pod.
   - Click **`[3] Station 3: Packaging & Drop Zone (Place Pod)`** to carry the pod to Station 3.
   - Click **`⏷ LOWER LIFT (UNLOAD)`** $\to$ then click the blue **`✅ CONFIRM DROP`** button to place the pod on the floor.

---

## 7. Honest Technical Truth Table (What Is Real vs. What Is Simulated)

If an examiner asks *"What is physically simulated vs. simplified?"*, use this exact table:

| Feature | Actual Technical Reality in Our Code | Empirical Result |
|---|---|---|
| **Differential Drive & Odometry** | Simulated in Gazebo ODE (`libgazebo_ros_diff_drive.so`) with wheel separation $0.52\text{ m}$ and wheel diameter $0.16\text{ m}$. | Straight 3 m drive error $= 0.0000\text{ m}$; $360^\circ$ turn error $\le 0.01^\circ$. |
| **TF Tree Single Broadcaster** | In `full_stack.launch.py`, `publish_odom_tf: false` disables diff-drive TF so `ekf_filter_node` is the **sole publisher** of `odom -> base_footprint`. | Measured at **9.97 Hz** with zero conflicting publishers ([tf_ownership.txt](file:///d:/AGV/reports/evidence/tf_ownership.txt)). |
| **AMCL Global Localization** | Real particle filter matching 640-ray 2D LiDAR scans against `warehouse_map.pgm` (calibrated origin `[-11.963, -11.991, 0.0]`). | Closed 2m $\times$ 2m square loop error: **0.0210 m – 0.0609 m** ($\le 0.15\text{ m}$ limit) and **0.12° – 2.00°** ($\le 5.0^\circ$ limit) ([l4_alignment_evidence.txt](file:///d:/AGV/reports/evidence/l4_alignment_evidence.txt)). |
| **Lift Deck Actuation (`lift_joint`)** | Real prismatic joint (`0.0` to `0.08` m) in Gazebo ODE driven by physical force (`/apply_joint_effort`, $+5500\text{ N}$ up / $-600\text{ N}$ down) and published to `/joint_states` by `libgazebo_ros_joint_state_publisher.so`. | Passed **80/80 live cycles** across **0 kg, 50 kg, 150 kg, and 250 kg** ([lift_cycles.txt](file:///d:/AGV/reports/evidence/lift_cycles.txt)). |
| **Load Cell Weight & CoG Sensor** | Real Gazebo ODE contact sensor (`libgazebo_ros_bumper.so`) on `lift_deck_link_collision` measuring normal contact force $\bar{F}_z / g_0$ on `/lift_deck/contacts` with $\sigma = 0.05\text{ kg}$ ADC noise. | Measured **0.00 kg** (at 0 kg), **49.50 kg** (at 50 kg), **148.54 kg** (at 150 kg), and **247.57 kg** (at 250 kg). |
| **Pod Lifting & Transport** | Lifted `59.5 mm` off the floor and lowered onto the floor **purely by Gazebo ODE physical contact and gravity**. During horizontal driving/turning across the warehouse (`TRANSPORT`), a mechanical transit lock prevents the pod from twisting off the deck on $90^\circ$ turns, and releases completely before lowering. | Full Pick-and-Place from Station 1 `(4.0, 6.5)` to Station 3 `(-4.0, -6.5)` works end-to-end. |
| **GPU vs. CPU Execution** | `nvidia-smi` inside Docker detects the **NVIDIA RTX 3060 Laptop GPU** (CUDA 13.5). Gazebo Classic ODE physics and Nav2 run on the **CPU** (Gazebo Classic has no GPU physics solver). Camera perception runs real-time **OpenCV DIP + 2D LiDAR Azimuth Fusion** in `< 1.5 ms/frame` (plus CUDA YOLOv8 when GPU PyTorch is active). | Real-Time Factor (RTF) $= 0.99-1.00$ headless, smooth real-time GUI under WSLg ([gpu_benchmark.txt](file:///d:/AGV/reports/evidence/gpu_benchmark.txt)). |

---

## 8. Clean Repository Structure (Only Essential Files Kept)

```text
D:\AGV\
├── SYSTEM_GUIDE_AND_ARCHITECTURE.md   <-- THIS MASTER GUIDE (Read this first!)
├── docker\
│   ├── Dockerfile                     <-- ROS 2 Humble + Gazebo 11 + Nav2 + Qt5 image
│   ├── docker-compose.yml             <-- Container config with WSLg GUI & NVIDIA GPU mounts
│   └── entrypoint.sh                  <-- Container startup script
├── scripts_win\                       <-- WINDOWS 1-CLICK LAUNCH SCRIPTS
│   ├── run_full_stack.bat / .ps1      <-- Launch Full Autonomous Stack (Gazebo + Nav2 + Lift + GUI)
│   ├── run_mission_control.bat / .ps1 <-- Launch Native C++ Mission Control GUI standalone
│   ├── run_assignment2.bat / .ps1     <-- Launch Assignment #02 Baseline (Gazebo + RViz + TF)
│   ├── stop_all.bat / .ps1            <-- Cleanly stop all ROS 2 & Gazebo processes (0 zombies)
│   └── teleop_keyboard.bat            <-- Manual keyboard teleoperation
├── scripts\                           <-- IN-CONTAINER VERIFICATION & DEMO SCRIPTS
│   ├── test_l4_closed_loop.py         <-- Step 1: 2m x 2m closed square loop AMCL vs Ground Truth test
│   ├── test_s3_physical_lift.py       <-- Step 3: 80-cycle physical Gazebo lift & safety fault test
│   ├── run_full_acceptance_10x.py     <-- Step 2: T1-T6 multi-station & corridor acceptance suite
│   ├── check_tf_rate.py               <-- Step 0: Single TF broadcaster rate verifier
│   ├── measure_map_offset.py          <-- Map-to-Gazebo wall geometric alignment calculator
│   ├── run_gpu_benchmark.sh           <-- Step 4: nvidia-smi & glxinfo benchmark
│   └── motion_demo.py                 <-- Assignment #02 forward/turn motion script
├── docs\
│   ├── literature_review.md           <-- Verified academic bibliography (RPP, DWPP, MPPI, EKF, SLAM)
│   ├── sensor_fusion_architecture.md  <-- Deep-dive math of the sensor fusion layers
│   └── viva_pack.md                   <-- 15 detailed viva examination questions & answers
├── reports\
│   ├── ASSIGNMENT_02_REPORT.md        <-- Formal Assignment #02 engineering report
│   ├── FINAL_TRUTH_TABLE.md           <-- Master claim-by-claim empirical truth table
│   ├── HUMAN_TODO.md                  <-- Checklist for screenshots, video, and instructor email
│   ├── STATE.md                       <-- Verification step tracker
│   └── evidence\                      <-- Raw empirical test logs & CSV traces
└── agv_ws\src\                        <-- ROS 2 HUMBLE PACKAGES (9 Packages)
    ├── agv_description                <-- URDF/Xacro: chassis, wheels, lift_joint, LiDAR, IMU, camera
    ├── agv_sim                        <-- warehouse.world (1000 Hz ODE) & Gazebo launch files
    ├── agv_navigation                 <-- EKF, AMCL, SmacPlanner2D, Regulated Pure Pursuit, Map
    ├── agv_perception                 <-- OpenCV DIP + YOLOv8 + 2D LiDAR Azimuth Sensor Fusion
    ├── agv_docking                    <-- Physical Gazebo Lift Supervisor (agv_cargo_node) & ArUco
    ├── agv_mission_control            <-- Native C++17 / Qt5 Mission Control GUI Station
    ├── agv_msgs                       <-- Custom ROS 2 interfaces (LiftState, PayloadState, LoadUnload)
    ├── agv_dashboard                  <-- Lightweight Python dashboard fallback
    └── agv_bringup                    <-- Top-level launch files (full_stack & assignment2) & RViz configs
```

---

## 9. How to Launch and Control Everything (3 Simple Commands)

Open **PowerShell** in `D:\AGV`:

### 1. Stop Any Previous Simulation Cleanly:
```powershell
.\scripts_win\stop_all.bat
```

### 2. Launch the Complete Autonomous Warehouse Stack (Gazebo 3D + RViz2 + C++ Mission Control GUI):
```powershell
.\scripts_win\run_full_stack.bat -rviz
```
*(Gazebo, RViz2, and the Native C++ Mission Control window will all open automatically. In Mission Control, click **`🚀 RUN FULL AUTONOMOUS CARGO MISSION`** to watch the AGV drive under the Amber Pod at Station 1, physically lift it 60 mm off the floor, carry it across the warehouse to the Station 3 Drop Pad, place it on the floor, and return to Home!)*

### 3. Or Launch Assignment #02 Standalone (Gazebo + RViz2 + Single Diff-Drive TF):
```powershell
.\scripts_win\run_assignment2.bat -gui -rviz
```
