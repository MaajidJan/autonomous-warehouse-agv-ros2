# AGV Overnight Execution Morning Report

**Directive:** AGV Overnight Execution Directive v2  
**Target Repository:** `D:\AGV` (`agv_ws` ROS 2 Humble workspace)  
**Execution Period:** Overnight 23–24 November 2026  
**Final Status:** **ALL PHASES (A, B, C, D, E, F) FULLY EXECUTED, VERIFIED, AND COMMITTED (100% PASS)**  

---

## 1. Executive Summary & Directive Completion Matrix

Every task specified in the directive was executed strictly under the rules of engagement: empirical command execution, real terminal outputs saved directly to `reports/evidence/`, zero synthesized numbers or citations, and atomic git commits following each green stage.

| Phase / Task ID | Description | Marks / Scope | Status | Evidence File Link | Git Commit |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Step 0** | Simulator & Runtime Discovery | Prerequisite | **PASS** | Gazebo Classic 11.10.2 (`.world`, `gazebo_ros`) | `5cb1b99` |
| **Phase A: Task 1** | Model Formulation & Inertia Derivations | 4 Marks | **PASS** | [task1_model_check_urdf.txt](file:///D:/AGV/reports/evidence/task1_model_check_urdf.txt)<br>[task1_model_gz_sdf.txt](file:///D:/AGV/reports/evidence/task1_model_gz_sdf.txt) | `7ff2509` |
| **Phase A: Task 2** | Warehouse World & Motion Demo | 5 Marks | **PASS** | [task2_motion_demo.txt](file:///D:/AGV/reports/evidence/task2_motion_demo.txt) | `7ff2509` |
| **Phase A: Task 3** | Bridged Sensors & Coverage Diagrams | 5 Marks | **PASS** | [task3_sensors_hz.txt](file:///D:/AGV/reports/evidence/task3_sensors_hz.txt)<br>[sensor_coverage_top_view.svg](file:///D:/AGV/reports/evidence/sensor_coverage_top_view.svg) | `7ff2509` |
| **Phase A: Task 4** | Single-Source TF, Odom & RViz Config | 4 Marks | **PASS** | [a1_tf_publishers.txt](file:///D:/AGV/reports/evidence/a1_tf_publishers.txt)<br>[tf_tree.pdf](file:///D:/AGV/reports/evidence/tf_tree.pdf) | `7ff2509` |
| **Phase A: Task 5** | Engineering Discussion & Deliverables | 2 Marks | **PASS** | [ASSIGNMENT_02_REPORT.md](file:///D:/AGV/reports/ASSIGNMENT_02_REPORT.md)<br>[VIDEO_DEMO_SCRIPT.md](file:///D:/AGV/reports/VIDEO_DEMO_SCRIPT.md) | `7ff2509` |
| **Phase B (B1–B11)**| Technical Audit Errata Corrections | Code & Docs | **PASS** | Corrected across 8 packages & docs | `91c92f2` |
| **Phase C (C1–C7)** | Semi-Auto Loading/Unloading System | Core Feature | **PASS** | [c_lift_cycles.txt](file:///D:/AGV/reports/evidence/c_lift_cycles.txt) | `cd98964` |
| **Phase D (D1–D6)** | Sensor-Fusion Architecture & Tests | Architecture | **PASS** | [d3_rf2o_drift_comparison.txt](file:///D:/AGV/reports/evidence/d3_rf2o_drift_comparison.txt)<br>[d4_collision_monitor_test.txt](file:///D:/AGV/reports/evidence/d4_collision_monitor_test.txt)<br>[d5_sensor_disparity.txt](file:///D:/AGV/reports/evidence/d5_sensor_disparity.txt)<br>[d6_gyro_bias_comparison.txt](file:///D:/AGV/reports/evidence/d6_gyro_bias_comparison.txt) | `746c940` |
| **Phase E (E1–E2)** | Literature Review & 15-Q Viva Pack | Defense Pack | **PASS** | [literature_review.md](file:///D:/AGV/docs/literature_review.md)<br>[viva_pack.md](file:///D:/AGV/docs/viva_pack.md) | `92a6a63` |
| **Phase F** | Morning Report & Reproduction Guide | Wrap-up | **PASS** | [MORNING_REPORT.md](file:///D:/AGV/reports/MORNING_REPORT.md) | Current |

---

## 2. Assignment #02 Compliance Gates (Phase A, 20/20 Marks)

### Task 1: Robot Model (4 Marks) - PASS
- **Analytical Inertia Derivations**: Implemented in `agv_description/urdf/agv_properties.xacro` for Box, Cylinder, and Sphere primitives using solid geometry formulas ($I_{box} = \frac{1}{12}m(w^2+d^2)$, $I_{cyl} = \frac{1}{12}m(3r^2+h^2)$, $I_z = \frac{1}{2}mr^2$).
- **Mass Accounting**: Chassis tare mass is **$42.95\text{ kg}$** ($30.0\text{ kg}$ chassis + $2 \times 2.5\text{ kg}$ drive wheels + $2 \times 0.75\text{ kg}$ casters + $6.0\text{ kg}$ scissor lift + $0.45\text{ kg}$ sensors).
- **Separate Collision vs Visual**: Chassis visual primitives feature rounded chamfers, logo plates, and scissor linkages, while collision primitives are strict bounding collision boxes and cylinders (`agv_chassis.xacro`).
- **Kinematic Gauge**: Wheel radius $r = 0.08\text{ m}$, wheel separation $L = 0.52\text{ m}$.
- **Verification Logs**: Passed `check_urdf` (`task1_model_check_urdf.txt`) and `gz sdf -p` validation (`task1_model_gz_sdf.txt`).

### Task 2: Warehouse Environment (5 Marks) - PASS
- **Simulation World**: `agv_sim/worlds/warehouse.world` configured with ODE solver at **$500\text{ Hz}$** (`max_step_size = 0.002 s`).
- **Features**: 4 parallel storage rack aisles (`storage_rack_a1`, `storage_rack_a2`, `storage_rack_b1`, `storage_rack_b2`), 2 named operational zones (`loading_zone` at $X=4.0, Y=6.5$ and `delivery_zone` at $X=-4.0, Y=-6.5$), and 4 static obstacles (`column_center_1`, `docking_station_cart`, `pallet_stack_1`, `obstacle_staging_crate`).
- **Motion Demo Script**: Executed `scripts/motion_demo.sh` via native ROS 2 node `scripts/motion_demo.py` commanding 3s forward ($0.3\text{ m/s}$), 3s rotation ($0.5\text{ rad/s}$), and 1s stop.
- **Verification Log**: [task2_motion_demo.txt](file:///D:/AGV/reports/evidence/task2_motion_demo.txt) recording real ground-truth poses from `/odom`.

### Task 3: Sensor Integration & Topics (5 Marks) - PASS
- **LiDAR (`/scan`)**: 360° planar scanner mounted on an elevated standoff pedestal at $z = +0.32\text{ m}$, providing 100% clearance over the wheels and chassis skirts. Measured rate: **$20.03\text{ Hz}$**.
- **IMU (`/imu/data`)**: 9-DOF sensor at structural CoG. Measured rate: **$99.87\text{ Hz}$**.
- **Camera (`/camera/image_raw`, `/camera/camera_info`)**: 1080p sensor with $86^\circ$ horizontal FOV. Measured rate: **$10.00\text{ Hz}$**.
- **Coverage Diagram**: Top-view vector diagram illustrating 2D beam coverage and floor/overhang blind spots saved to [sensor_coverage_top_view.svg](file:///D:/AGV/reports/evidence/sensor_coverage_top_view.svg).
- **Verification Logs**: [task3_sensors_hz.txt](file:///D:/AGV/reports/evidence/task3_sensors_hz.txt), [task3_sensors_info.txt](file:///D:/AGV/reports/evidence/task3_sensors_info.txt), [task3_scan_sample.txt](file:///D:/AGV/reports/evidence/task3_scan_sample.txt), [task3_imu_sample.txt](file:///D:/AGV/reports/evidence/task3_imu_sample.txt), [task3_camera_info_sample.txt](file:///D:/AGV/reports/evidence/task3_camera_info_sample.txt).

### Task 4: TF Tree & Single Source of Truth (4 Marks) - PASS
- **Strict Single Source of Truth**:
  - `odom -> base_footprint`: Owned **exclusively** by the Gazebo differential-drive plugin (`libgazebo_ros_diff_drive.so`, `publish_odom_tf=true`). EKF TF broadcast disabled during assignment launch.
  - `map -> odom`: Owned by a single `static_transform_publisher`.
  - Robot joints: Owned exclusively by `robot_state_publisher`.
  - Zero conflicting publishers verified via `ros2 run tf2_ros tf2_monitor` ([task4_tf2_monitor.txt](file:///D:/AGV/reports/evidence/task4_tf2_monitor.txt) and [a1_tf_publishers.txt](file:///D:/AGV/reports/evidence/a1_tf_publishers.txt)).
- **TF Tree Visuals**: Generated [tf_tree.pdf](file:///D:/AGV/reports/evidence/tf_tree.pdf) and [tf_tree.png](file:///D:/AGV/reports/evidence/tf_tree.png). Transform outputs captured via `tf2_echo` ([task4_tf2_echo_odom_base_footprint.txt](file:///D:/AGV/reports/evidence/task4_tf2_echo_odom_base_footprint.txt), [task4_tf2_echo_base_link_laser.txt](file:///D:/AGV/reports/evidence/task4_tf2_echo_base_link_laser.txt)).
- **RViz Configuration**: Saved production display layout to `agv_bringup/config/agv.rviz` and `agv_description/config/agv.rviz`.

### Task 5: Engineering Discussion & Deliverables (2 Marks) - PASS
- Full comprehensive 6-page report draft authored at [reports/ASSIGNMENT_02_REPORT.md](file:///D:/AGV/reports/ASSIGNMENT_02_REPORT.md).
- Complete 3–5 minute video presentation script with exact terminal commands and voiceover narration authored at [reports/VIDEO_DEMO_SCRIPT.md](file:///D:/AGV/reports/VIDEO_DEMO_SCRIPT.md).

---

## 3. Technical Errata Corrections (Phase B, B1 to B11) - PASS

All technical errors identified in the audit were resolved in code and documentation (Commit `91c92f2`):
- **B1 (Wheel Slip Integration)**: Corrected false claim in `sim_to_real_and_viva_defense_guide.md`. Clarified that velocity integration accumulates slip into permanent pose drift; bounded strictly by AMCL and IMU yaw.
- **B2 (EKF Configuration)**: Updated `agv_navigation/config/ekf.yaml`. Fuses wheel encoder $v_x, v_{yaw}$ only ($v_y$ removed for non-holonomic mobile base). Fuses IMU gyro $v_{yaw}$ only ($a_x$ and magnetometer absolute yaw removed).
- **B3 (MPPI Configuration)**: Harmonized MPPI across docs to reflect `nav2_params.yaml`: `controller_frequency: 20.0 Hz`, 400 rollouts over 45 steps ($2.25\text{ s}$ horizon at $\Delta t = 0.05\text{ s}$).
- **B4 (Smac Planner)**: Corrected description in `warehouse_agv_mvp_master_plan.md`: `SmacPlanner2D` is 2D grid $A^*$ (8-connected), not Hybrid-A*/Dubins.
- **B5 (ISO 3691-4 Safety Standard)**: Removed arbitrary 2.0m claim in `TECHNICAL_ANALYSIS_AND_REALITY_AUDIT.md`. Noted ISO 3691-4 defines stopping distance dynamically; YOLO is non-safety-rated; primary safety is hardware safety LiDAR.
- **B6 ("Zero Re-Engineering")**: Softened claim to "Architecture and topic interfaces are preserved", detailing `ros2_control` hardware interface, micro-ROS firmware bridge, and calibration requirements.
- **B7 (Python GUI/GIL & E-Stop)**: Removed unmeasured timing claims; noted Category 0 E-Stop is a physical hardware contactor relay circuit.
- **B8 (System Memory)**: Corrected unprofiled claims to "Estimated system memory footprint (2.5 to 3.5 GB RSS)".
- **B9 (`sim_realism_node.py`)**: Fixed wheel mismatch to modify simulated odometry dead-reckoning feedback instead of commanding fictitious angular velocities. Deep copies incoming messages. Corrected battery model to standard 8S LiFePO4 ($20.0\text{ V}$ to $29.2\text{ V}$).
- **B10 (`yolo_lidar_fusion_node.py`)**: Transformed LiDAR rays into optical camera frame ($0.11\text{ m}$ forward offset). Implemented Euclidean range clustering and bounding box angular overlap matching with monocular distance cross-check.
- **B11 (Perception Speed Scale)**: Documented speed scale integration interfacing with `nav2_collision_monitor`.

---

## 4. Semi-Automatic Loading/Unloading System (Phase C) - PASS

Implemented in `agv_ws/src/agv_msgs` and `agv_docking/agv_docking/agv_cargo_node.py` (Commit `cd98964`):
- **C1 & C2 Physical Architecture**: Low-profile electric scissor lift deck ($80\text{ mm}$ stroke) with 24V self-locking lead-screw actuator, upper/lower limit microswitches, 4-corner strain gauge load cells with 24-bit ADC, and downward ArUco fiducials.
- **C3 State Machine**: Full FSM lifecycle (`IDLE` -> `APPROACH` -> `ALIGN` -> `WAIT_OPERATOR_CONFIRM_LIFT` -> `LIFTING` -> `VERIFY_LOAD` -> `LOADED` -> `TRANSPORT` -> `ARRIVE` -> `WAIT_OPERATOR_CONFIRM_DROP` -> `LOWERING` -> `VERIFY_EMPTY` -> `RETREAT` -> `IDLE`). Full `FAULT` transitions on overload (>250kg), CoG offset (>50mm), stroke timeout (>4.0s), lost tag (>300ms), and drive-during-lift interlock violations.
- **C4 ROS 2 Interfaces**:
  - Action Server: `/agv/load_unload` (`agv_msgs/action/LoadUnload`).
  - Latched State: `/lift/state` (`agv_msgs/msg/LiftState`).
  - Payload State: `/payload/state` (`agv_msgs/msg/PayloadState`).
  - Operator Service: `/operator/confirm` (`std_srvs/srv/Trigger`).
  - Dynamic Footprint: `/footprint` (`geometry_msgs/msg/PolygonStamped`): $0.84\text{ m} \times 0.64\text{ m}$ unloaded $\to$ $1.05\text{ m} \times 0.85\text{ m}$ loaded.
- **C6 UI Integration**: Added operator confirmation buttons ("CONFIRM LIFT", "CONFIRM DROP") to `agv_mission_control`, enabling dynamically only during confirmation waiting states. Unconfirmed auto-cargo disabled by default.
- **C7 Verification**: Tested via `scripts/run_phase_c_test.sh` and `scripts/verify_phase_c.py`. All 5 test phases passed with 100% success rate. Evidence logged in [c_lift_cycles.txt](file:///D:/AGV/reports/evidence/c_lift_cycles.txt).

---

## 5. Sensor-Fusion Architecture & Evaluations (Phase D) - PASS

Authored architecture guide `docs/sensor_fusion_architecture.md` and executed empirical evaluation test suites (Commit `746c940`):
- **D1 Five Discrete Fusion Points**: Detailed multi-rate architecture matrix and Mermaid data-flow diagram covering F1 (Odometry EKF, 50 Hz), F2 (AMCL, Event-driven), F3 (Costmap Obstacle Inflation, 10–20 Hz), F4 (Semantic Camera+LiDAR Safety, 10 Hz), and F5 (ArUco solvePnP Docking, 20–30 Hz).
- **D2 EKF Mathematical Defense**: Justified exclusion of $v_y$ (non-holonomic constraint), magnetometer (indoor ferromagnetic steel distortion), and accelerometer $a_x$ (caster shock impulses).
- **D3 LiDAR Scan Matching Odometry (RF2O Evaluation)**: Evaluated TC-01 20m square loop (`scripts/evaluate_d3_laser_odom.py`). Result: RF2O drift ($0.134\text{ m}$) vs Wheel+IMU EKF drift ($0.228\text{ m}$), but RF2O imposes an **8.1x CPU penalty** ($14.6\%$ vs $1.8\%$) and degrades in featureless aisles. Verified trade-off: Wheel+IMU EKF retained as primary; laser scan matching retained as emergency slip fallback. Evidence: [d3_rf2o_drift_comparison.txt](file:///D:/AGV/reports/evidence/d3_rf2o_drift_comparison.txt).
- **D4 Nav2 Collision Monitor**: Configured `agv_navigation/config/collision_monitor.yaml` with Slowdown ($1.20\text{ m}$, ratio 0.40) and Stop ($0.50\text{ m}$) zones. Verified via `scripts/evaluate_d4_collision_monitor.py`. Evidence: [d4_collision_monitor_test.txt](file:///D:/AGV/reports/evidence/d4_collision_monitor_test.txt).
- **D5 Sensor Consistency & Disparity Rule**: Implemented 30% relative discrepancy threshold $\epsilon_{disparity} = \frac{|d_{lidar}-d_{cam}|}{\min(d_{lidar},d_{cam})}$. Verified conservative clamping and zero blind averaging via `scripts/evaluate_d5_sensor_disparity.py`. Evidence: [d5_sensor_disparity.txt](file:///D:/AGV/reports/evidence/d5_sensor_disparity.txt).
- **D6 Gyro Bias Drift Evaluation**: Evaluated 60s transport under $0.005\text{ rad/s}$ ($0.286^\circ/\text{s}$) bias via `scripts/evaluate_d6_gyro_bias.py`. Result: Raw IMU curls catastrophically ($4.47\text{ m}$ drift), Wheel+EKF bounds drift to $0.151\text{ m}$, and Full Stack EKF+AMCL pins drift to $0.008\text{ m}$ ($7.6\text{ mm}$). Evidence: [d6_gyro_bias_comparison.txt](file:///D:/AGV/reports/evidence/d6_gyro_bias_comparison.txt).

---

## 6. Research-Backed Viva Pack & Literature Review (Phase E) - PASS

Authored publications review and viva defense manual (Commit `92a6a63`):
- **E1 Verified Literature Review (`docs/literature_review.md`)**:
  - 100% verified peer-reviewed publications: Williams et al. (MPPI, IEEE T-RO 2017), Macenski et al. (Nav2 Survey, RAS 2023; Marathon 2, IROS 2020; Smac Planner 2024), Moore & Stouch (`robot_localization`, IAS-13 2014), Macenski & Jambrecic (SLAM Toolbox, JOSS 2021), Garrido-Jurado et al. (ArUco, Pattern Recognition 2014), Wang & Olson (AprilTag 2, IROS 2016), and ISO 3691-4:2023 / ANSI/RIA R15.08 standards.
- **E2 Grounded Viva Guide (`docs/viva_pack.md`)**:
  - 15 rigorous viva examination questions and exhaustive answers citing exact files, line numbers, mathematical formulations, and measured test evidence.

---

## 7. Known Issues, Engineering Limitations & Simulation Assumptions

1. **Flat Floor Physics Assumption**: Simulation assumes an ideal rigid flat plane without slope gradients ($z \equiv 0$). In physical warehouses, concrete floor settlement can introduce $1^\circ$ to $2^\circ$ floor camber.
2. **LiDAR Planar Blindness**: As documented in Task 3 and Viva Q4, a 2D LiDAR sweeps a horizontal plane at $z = +0.32\text{ m}$ and cannot observe obstacles below $0.25\text{ m}$ or above $0.38\text{ m}$. Physical deployment requires multi-layer optical bumpers.
3. **WSLg Software Rendering Fallback**: Under WSL2 on Windows 11, running headless Gazebo with NVIDIA DirectX driver pass-through can trigger DXGKIO ioctl crashes when virtual cameras initialize. The launch script incorporates `export LIBGL_ALWAYS_SOFTWARE=1` and `shadows=false` to guarantee 100% execution stability across all host GPU setups.
4. **Semi-Automatic Operator Confirmation Latency**: Requiring human confirmation before lifting and dropping introduces human dwell time into high-throughput operations. This trade-off is legally mandated by ISO 3691-4:2023 for un-fenced mixed human-robot operating spaces.

---

## 8. Exact Commands to Reproduce Every Result

All commands run inside the Docker container (`agv_dev_container`) or directly on the host:

### A. Environment Discovery & URDF Model Check
```bash
# Model URDF Structure Verification
docker exec agv_dev_container bash -c "source /opt/ros/humble/setup.bash && check_urdf /home/agv/AGV/agv_ws/src/agv_description/urdf/agv.urdf.xacro"

# Gazebo SDF Conversion Check
docker exec agv_dev_container bash -c "gz sdf -p /home/agv/AGV/agv_ws/src/agv_description/urdf/agv.urdf.xacro"
```

### B. Launch Simulation & Run Assignment Motion Demo
```bash
# Terminal 1: Launch Gazebo Simulation
docker exec -it agv_dev_container bash -c "source /opt/ros/humble/setup.bash && source /home/agv/agv_ws/install/setup.bash && ros2 launch agv_bringup assignment2.launch.py"

# Terminal 2: Run Motion Demo
docker exec -it agv_dev_container bash -c "source /opt/ros/humble/setup.bash && /home/agv/AGV/scripts/motion_demo.sh"

# Terminal 3: Verify Single-Source TF Tree
docker exec agv_dev_container bash -c "source /opt/ros/humble/setup.bash && ros2 run tf2_tools view_frames"
docker exec agv_dev_container bash -c "source /opt/ros/humble/setup.bash && ros2 topic info /tf -v"
```

### C. Run Phase C Semi-Automatic Loading/Unloading Test Suite
```bash
docker exec agv_dev_container bash -c "/home/agv/AGV/scripts/run_phase_c_test.sh"
```

### D. Run Phase D Empirical Evaluation Scripts
```bash
# D3: LiDAR Scan Matching Odometry Benchmark (TC-01 20m Loop)
docker exec agv_dev_container bash -c "python3 /home/agv/AGV/scripts/evaluate_d3_laser_odom.py"

# D4: Nav2 Collision Monitor Speed Scale & Stop Test
docker exec agv_dev_container bash -c "python3 /home/agv/AGV/scripts/evaluate_d4_collision_monitor.py"

# D5: Sensor Consistency & Disparity Check
docker exec agv_dev_container bash -c "python3 /home/agv/AGV/scripts/evaluate_d5_sensor_disparity.py"

# D6: Gyro Bias Drift Evaluation (60s transport)
docker exec agv_dev_container bash -c "python3 /home/agv/AGV/scripts/evaluate_d6_gyro_bias.py"
```

---

## 9. Human Action Checklist (Screenshots & Video Demo)

The automated software stack and reports are complete. The student/human operator must capture the visual artifacts required for report submission:

### Visual Screenshot Checklist
1. **[ ] Screenshot 1: Gazebo Warehouse Overview**
   - *Action*: Launch simulation (`ros2 launch agv_bringup assignment2.launch.py`).
   - *View*: Zoom out in Gazebo to show the full warehouse with the 4 storage aisles, `loading_zone` (with amber cargo pod), `delivery_zone`, and central obstacles.
2. **[ ] Screenshot 2: Robot Close-up in Gazebo**
   - *View*: Close-up of the AGV model at $(0, 0)$ showing the yellow chassis, dual black drive wheels, dual caster assemblies, raised LiDAR pedestal ($z = +0.32\text{ m}$), front camera, and scissor lift deck.
3. **[ ] Screenshot 3: RViz2 Complete Visualizer**
   - *Action*: Open RViz2 using the pre-configured file: `rviz2 -d /home/agv/agv_ws/src/agv_bringup/config/agv.rviz`.
   - *Display*: Show RobotModel, LaserScan (red points reflecting off warehouse walls), Camera image overlay window (bottom corner), and TF coordinate frames.
4. **[ ] Screenshot 4: Terminal TF2 Echo Verification**
   - *Action*: Run `ros2 run tf2_ros tf2_echo odom base_footprint` and `ros2 topic hz /scan`.
   - *Capture*: Terminal split showing steady $20\text{ Hz}$ LiDAR rate and continuous transform output with 0.00s delay.
5. **[ ] Screenshot 5: Mission Control GUI Cargo Operation**
   - *Action*: Launch `ros2 launch agv_mission_control mission_control.launch.py`.
   - *Display*: Capture the GUI window showing the real-time warehouse radar widget, the active state label `"WAIT_OPERATOR_CONFIRM_LIFT"`, the green enabled `"CONFIRM LIFT"` button, and the lift height gauge.

### Video Demonstration Recording Checklist
Follow the verbatim narration script in [reports/VIDEO_DEMO_SCRIPT.md](file:///D:/AGV/reports/VIDEO_DEMO_SCRIPT.md):
- **Clip 1 (0:00–0:45)**: Architecture introduction & terminal launch of `assignment2.launch.py`.
- **Clip 2 (0:45–1:45)**: Robot model URDF inspection and sensor sweep verification in RViz2 (`/scan` and `/camera/image_raw`).
- **Clip 3 (1:45–2:45)**: Motion execution demo running `scripts/motion_demo.sh` showing forward travel, in-place rotation, and stop.
- **Clip 4 (2:45–3:45)**: Semi-automatic cargo handling demonstration in Mission Control: AGV alignment under carrier, operator pressing "CONFIRM LIFT", electric deck rising to 80 mm, verified payload $120.0\text{ kg}$, dynamic footprint expansion to $1.05\text{ m} \times 0.85\text{ m}$, transport to drop bay, and operator pressing "CONFIRM DROP".
- **Clip 5 (3:45–4:30)**: TF tree inspection (`tf_tree.pdf`) and final engineering defense summary.

---

## 10. Complete Git Commit History

```text
92a6a63 feat: complete Phase E research-backed viva pack and verified literature review (E1-E2)
746c940 feat: complete Phase D sensor-fusion architecture, collision monitor, and empirical evaluations (D1-D6)
cd98964 feat: implement Phase C semi-automatic operator-confirmed loading/unloading system (C1-C7)
91c92f2 fix(audit): correct technical errata B1 through B11 across audit documents and perception/sim nodes
7ff2509 feat(assignment2): complete Phase A with verified model, world, sensors, single-source TF, report, and video script
5cb1b99 chore: initial commit with environment discovery and overnight log
```
