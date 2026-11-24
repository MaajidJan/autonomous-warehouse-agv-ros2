# Autonomous Warehouse AGV - Verified Literature Review & Audit

This document provides the academic and technical literature review supporting the architectural decisions, control algorithms, sensor fusion paradigms, and safety design choices deployed in this Autonomous Guided Vehicle (AGV) project.

Every entry below has been verified against primary sources (arXiv / IEEE Xplore / ScienceDirect / JOSS). No unretrieved DOIs or unverified standard clauses are cited.

---

## 1. Deterministic Path Following: Regulated Pure Pursuit & DWPP (Primary Controller)

### Macenski, S., Singh, S., Martín, F., & Ginés, J. (2023) [VERIFIED - PRIMARY SOURCE]
- **Citation**: Macenski, S., Singh, S., Martín, F., & Ginés, J. (2023). "Regulated Pure Pursuit for Robot Path Tracking". *Autonomous Robots*, 47(6), 685–694.
- **arXiv**: [arXiv:2305.20026](https://arxiv.org/abs/2305.20026)
- **Summary**: Introduces the Regulated Pure Pursuit (RPP) controller (`nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`), an analytical path-tracking algorithm tailored for service and industrial mobile robots. RPP addresses classical Pure Pursuit limitations (overshoot on high-curvature turns, lack of deceleration near obstacles, and limit-cycle circling near waypoints) by combining adaptive lookahead distances with velocity regulation heuristics based on path curvature, costmap obstacle proximity, and goal approach distance, along with an explicit rotate-to-heading state for non-holonomic differential-drive platforms.
- **Project Application**: Deployed as the active primary trajectory controller at $20.0\text{ Hz}$ in `agv_navigation/config/nav2_params.yaml`. Eliminates limit-cycle circling and sampling starvation while maintaining bounded cross-track error across warehouse aisles.

### Ohnishi, F., & Takahashi, M. (2026) [VERIFIED PREPRINT - PRIMARY SOURCE]
- **Citation**: Ohnishi, F., & Takahashi, M. (2026). "DWPP: Dynamic Window Pure Pursuit Considering Velocity and Acceleration Constraints". *arXiv preprint arXiv:2601.15006* (Submitted 21 Jan 2026; v2 revised 26 Oct 2026).
- **arXiv**: [arXiv:2601.15006](https://arxiv.org/abs/2601.15006)
- **Summary**: Formulates command velocity computation in the $(v, \omega)$ velocity plane and selects the command velocity within the dynamic window (defined by linear/angular velocity and acceleration bounds) closest to the pure-pursuit curvature line $\omega = \kappa v$.
- **Exact Abstract Statement on Nav2**: The paper's abstract states verbatim: *"The proposed method has been integrated into the official Nav2 repository and is publicly available (https://github.com/ros-navigation/navigation2)."*
- **ROS 2 Humble Availability Note**: While DWPP is merged into the upstream `ros-navigation/navigation2` repository for newer ROS 2 distributions, it is **not** included in the ROS 2 Humble apt binary packages (`ros-humble-nav2-*`). In our ROS 2 Humble deployment, standard `RegulatedPurePursuitController` is paired with `nav2_velocity_smoother` to enforce kinematic acceleration bounds.

---

## 2. Sampling-Based Predictive Control: MPPI (Fallback Configuration)

### Williams, G., Drews, P., Goldfain, B., Rehg, J. M., & Theodorou, E. A. (2018) [VERIFIED]
- **Citation**: Williams, G., Drews, P., Goldfain, B., Rehg, J. M., & Theodorou, E. A. (2018). "Information-Theoretic Model Predictive Control: Theory and Applications to Autonomous Driving". *IEEE Transactions on Robotics*, 34(6), 1603–1622.
- **DOI**: [10.1109/TRO.2018.2865891](https://doi.org/10.1109/TRO.2018.2865891) | **arXiv**: [arXiv:1707.02342](https://arxiv.org/abs/1707.02342)
- **Summary**: Formulates Model Predictive Path Integral (MPPI) control via Kullback-Leibler divergence minimization and path integrals, enabling parallel sampling of non-linear, non-differentiable trajectory rollouts over a receding horizon.
- **Project Application & Trade-offs**: Preserved only as an optional fallback configuration in `agv_navigation/config/nav2_params_mppi.yaml` (with `controller_frequency: 20.0` Hz and `model_dt: 0.05` s matching the control period). Official Nav2 documentation recommends $\sim 1000$ samples at $50\text{ Hz}$ or $\sim 2000$ samples at $30\text{ Hz}$ with 56 time steps; starving MPPI of samples degrades steering quality, which motivated switching the primary stack to Regulated Pure Pursuit at $20.0\text{ Hz}$.

---

## 3. ROS 2 Navigation Architecture & Search Planners

### Macenski, S., Moore, T., Lu, D. V., Merzlyakov, A., & Ferguson, M. (2023) [VERIFIED]
- **Citation**: Macenski, S., Moore, T., Lu, D. V., Merzlyakov, A., & Ferguson, M. (2023). "From the Desks of ROS Maintainers: A Survey of Modern & Capable Mobile Robotics Algorithms in the Robot Operating System 2". *Robotics and Autonomous Systems*, 168, 104493.
- **DOI**: [10.1016/j.robot.2023.104493](https://doi.org/10.1016/j.robot.2023.104493) | **URL**: [ScienceDirect](https://www.sciencedirect.com/science/article/pii/S092188902300122X)
- **Summary**: Reviews modern mobile robot planning, control, and state estimation algorithms in ROS 2, detailing the separation of global path planners, local controllers, behavior trees, and layered costmaps.

### Macenski, S., Martín, F., White, R., & Clavero, J. G. (2020) [VERIFIED]
- **Citation**: Macenski, S., Martín, F., White, R., & Clavero, J. G. (2020). "The Marathon 2: A Navigation System". In *2020 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*, pp. 2718–2725.
- **DOI**: [10.1109/IROS45743.2020.9341207](https://doi.org/10.1109/IROS45743.2020.9341207) | **arXiv**: [arXiv:2003.00368](https://arxiv.org/abs/2003.00368)
- **Summary**: Documents the Nav2 architecture, lifecycle node management, behavior tree recovery actions, and multi-layered costmaps.

### Macenski, S., Booker, M., & Wallace, J. (2024) [VERIFIED]
- **Citation**: Macenski, S., Booker, M., & Wallace, J. (2024). "Open-Source, Cost-Aware Kinematically Feasible Planning for Mobile and Surface Robotics". *arXiv preprint arXiv:2401.13078*.
- **arXiv**: [arXiv:2401.13078](https://arxiv.org/abs/2401.13078)
- **Summary**: Details the Nav2 Smac Planner suite (`SmacPlanner2D`, `SmacPlannerHybrid`, `SmacPlannerLattice`). Supports the selection of cost-aware 2D A* (`SmacPlanner2D`) for a differential-drive AGV capable of rotating in place.

---

## 4. Kinematic State Estimation, SLAM & Fiducial Docking

### Moore, T., & Stouch, D. (2014) [VERIFIED]
- **Citation**: Moore, T., & Stouch, D. (2014). "A Generalized Extended Kalman Filter Implementation for the Robot Operating System". In *Intelligent Autonomous Systems 13 (IAS-13)*, Advances in Intelligent Systems and Computing, vol 302. Springer, Cham, pp. 335–348.
- **DOI**: [10.1007/978-3-319-08338-4_25](https://doi.org/10.1007/978-3-319-08338-4_25)
- **Project Application**: Foundation for `robot_localization` (`ekf_filter_node`), fusing wheel odometry (`/odom_raw`) and IMU (`/imu/data`) into `/odometry/filtered` and acting as the single broadcaster of the `odom -> base_footprint` transform.

### Macenski, S., & Jambrecic, I. (2021) [VERIFIED]
- **Citation**: Macenski, S., & Jambrecic, I. (2021). "SLAM Toolbox: SLAM for the Dynamic World". *Journal of Open Source Software (JOSS)*, 6(61), 2783.
- **DOI**: [10.21105/joss.02783](https://doi.org/10.21105/joss.02783)
- **Project Application**: Used for pose-graph 2D SLAM (`slam:=True` mode) and occupancy grid generation (`warehouse_map.yaml`, $0.05\text{ m/pixel}$).

### Garrido-Jurado, S., Muñoz-Salinas, R., Madrid-Cuevas, F. J., & Marín-Jiménez, M. J. (2014) [VERIFIED]
- **Citation**: Garrido-Jurado, S., Muñoz-Salinas, R., Madrid-Cuevas, F. J., & Marín-Jiménez, M. J. (2014). "Automatic generation and detection of highly reliable fiducial markers under occlusion". *Pattern Recognition*, 47(6), 2280–2292.
- **DOI**: [10.1016/j.patcog.2014.01.005](https://doi.org/10.1016/j.patcog.2014.01.005)
- **Project Application**: Fiducial marker detection in `aruco_dock_node.py` for precision docking and carrier alignment.

---

## 5. Industrial AGV Engineering & Safety Context

### Engineering Design Note on Safety Interlocks & Standards Context
- **Context Reference**: Industrial driverless trucks and mobile robots operate within safety frameworks such as *ISO 3691-4:2023* (Industrial trucks — Safety requirements and verification — Part 4: Driverless industrial trucks and their systems) and *ANSI/RIA R15.08-1-2020*.
- **Scope Clarification**: Because the full proprietary text of ISO 3691-4:2023 was not directly inspected, no claim is made that the standard mandates specific numeric thresholds or operator confirmation protocols in this software. The semi-automatic operator confirmation gate (`/operator/confirm` before lifting or lowering), the $250.0\text{ kg}$ overload cutout, the $50\text{ mm}$ Center-of-Gravity offset limit, the $300\text{ ms}$ fiducial timeout, the drive-while-lifting interlock, and the Camera/LiDAR azimuth speed scaling are **project-level engineering safety design choices** implemented and empirically tested in this simulation.
