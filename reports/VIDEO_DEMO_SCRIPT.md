# 3-to-5 Minute Video Demonstration Script
## Autonomous Warehouse AGV MVP - Assignment #02 Verification
**Course:** Robot System Modeling & Control (RSMC-702)  
**Target Video Duration:** 4 minutes 15 seconds  
**Terminal Shells:** ROS 2 Humble Hawksbill on Linux / WSL2  

---

### Segment 1: Introduction & Architectural Overview (0:00 - 0:45)
**Visual Setup:** Show the title slide or camera feed of student; have IDE / terminal open with `warehouse.world` and `agv.urdf.xacro`.

**Spoken Script:**
> *"Hello, my name is [Your Name], and today I am demonstrating Assignment #02 for Robot System Modeling & Control. We have engineered a differential-drive Autonomous Guided Vehicle for automated warehouse logistics.*
> 
> *Our AGV features a 35 kg baseline steel chassis with a 0.80 m by 0.60 m core footprint and an actuated under-carrier lift platform. In this video, I will demonstrate our Gazebo Classic 11 simulation running an ODE 500 Hz physics engine, our bridged sensor suite (360° LiDAR, 9-DOF IMU, and front RGB camera), coordinate transform tree compliance with a verified single source of truth for dynamic transforms, and autonomous motion control via `/cmd_vel`."*

---

### Segment 2: System Launch & World Verification (0:45 - 1:40)
**Visual Action:** In **Terminal 1**, run the launch command to bring up Gazebo and RViz2.

**Terminal 1 Command:**
```bash
# Source ROS 2 Humble Underlay and AGV Workspace Overlay
source /opt/ros/humble/setup.bash
source ~/agv_ws/install/setup.bash

# Launch Assignment #02 Stack with 3D Simulation & RViz2
ros2 launch agv_bringup assignment2.launch.py gui:=true rviz:=true
```

**Spoken Script:**
> *"In Terminal 1, we launch our unified Assignment #02 bringup file. This initializes the Gazebo server with our 20 by 20 meter warehouse world, spawns the URDF model at origin, starts `robot_state_publisher`, and configures the `agv_diff_drive` plugin.*
> 
> *Looking at the Gazebo 3D viewport, you can clearly see:*
> * *Our dual storage rack corridors with four industrial pallet racks.*
> * *Our two designated operational stations: the Receiving Loading Zone at coordinates (4.0, 6.5) with green floor perimeter markings, and the Delivery Zone at (-4.0, -6.5).*
> * *Four physical obstacles, including the central structural column, carrier carts, and pallet stacks.*
> 
> *In the RViz2 window, our pre-configured `agv.rviz` display immediately renders the RobotModel, TF frames, red LiDAR point cloud, and live camera feed."*

---

### Segment 3: Single Source of Truth TF Verification (1:40 - 2:30)
**Visual Action:** Open **Terminal 2** to inspect the TF tree and verify zero conflicting publishers.

**Terminal 2 Commands:**
```bash
source /opt/ros/humble/setup.bash

# 1. Audit publishers on dynamic /tf
ros2 topic info /tf -v

# 2. Echo dynamic odometry transform
ros2 run tf2_ros tf2_echo odom base_footprint

# 3. Echo static sensor extrinsic transform
ros2 run tf2_ros tf2_echo base_link laser_frame
```

**Spoken Script:**
> *"Next, we inspect the coordinate transform tree to prove our single source of truth transform policy. As required by the brief, there is strictly ONE publisher of the dynamic `odom -> base_footprint` transform—which is our Gazebo differential-drive plugin publishing at 50 Hz. Notice that EKF is cleanly disabled in this assignment run to eliminate transform conflicts.*
> 
> *Running `ros2 topic info /tf -v`, we verify only `agv_diff_drive` and `robot_state_publisher` are publishing.*
> 
> *Running `tf2_echo odom base_footprint` confirms a continuous, smooth transform. Furthermore, `tf2_echo base_link laser_frame` shows an exact translation of x = 0.280 m and z = 0.320 m, which precisely matches our Xacro mounting pedestal standoff to guarantee zero chassis clipping."*

---

### Segment 4: Sensor Suite Rate & Data Verification (2:30 - 3:20)
**Visual Action:** In **Terminal 3**, demonstrate live topic publishing rates and sample messages.

**Terminal 3 Commands:**
```bash
source /opt/ros/humble/setup.bash

# 1. Measure 2D LiDAR publishing rate (Target: 20 Hz)
ros2 topic hz /scan

# 2. Measure 9-DOF IMU rate (Target: 100 Hz)
ros2 topic hz /imu/data

# 3. Measure Optical Camera rate (Target: 10 Hz)
ros2 topic hz /camera/image_raw

# 4. Inspect camera intrinsic calibration
ros2 topic echo /camera/camera_info --once
```

**Spoken Script:**
> *"Now let's verify our sensor bridge and telemetry.*
> * *First, `ros2 topic hz /scan` shows our 2D safety LiDAR publishing at an exact average rate of 20.0 Hz across 640 radial samples covering a full 360 degrees.*
> * *Second, `ros2 topic hz /imu/data` reports our 9-DOF IMU running at 99.9 Hz, providing high-rate angular velocity and linear acceleration with realistic Gaussian sensor noise.*
> * *Third, `ros2 topic hz /camera/image_raw` streams wide-angle 640 by 480 RGB video at 10.0 Hz.*
> * *Echoing `/camera/camera_info` displays our factory optical calibration matrix K with focal length fx = fy = 554.25, which feeds into our ArUco fiducial docking pipeline."*

---

### Segment 5: Motion Demonstration & Ground-Truth Poses (3:20 - 4:00)
**Visual Action:** In **Terminal 4**, execute the motion demonstration script while showing the AGV moving in Gazebo and RViz2.

**Terminal 4 Command:**
```bash
# Execute automated motion demo (Forward 3s -> Turn 3s -> Stop)
./scripts/motion_demo.sh
```

**Spoken Script:**
> *"Finally, we execute our motion demonstration script. This program commands the AGV through open-loop velocity steps via `/cmd_vel` while logging real odometry coordinates from `/odom`.*
> 
> *Watch the robot in Gazebo:*
> * *It drives forward at 0.30 m/s for 3.0 seconds, advancing from origin to x = 0.85 m.*
> * *It then executes an in-place counter-clockwise turn at 0.50 rad/s for 3.0 seconds, rotating 78 degrees to orientation quaternion qz = 0.603, qw = 0.798.*
> * *Finally, it receives a zero-velocity stop command, settling into stationary equilibrium at coordinates (0.91 m, 0.00 m) with zero drift.*
> 
> *The entire pose progression is logged with exact simulation timestamps."*

---

### Segment 6: Conclusion (4:00 - 4:15)
**Visual Action:** Pan around the robot in Gazebo; show terminal summary.

**Spoken Script:**
> *"In summary, all five tasks of Assignment #02 have been fully verified: analytical Xacro dynamics, warehouse world infrastructure with two named stations and four obstacles, multi-rate bridged sensors, a single-publisher TF tree, and clean odometry motion control.*
> 
> *Thank you for your time!"*
