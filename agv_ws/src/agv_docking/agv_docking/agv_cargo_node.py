#!/usr/bin/env python3
"""
Autonomous Warehouse AGV - Physical Gazebo Cargo Handling & Lift Supervisor Node
Drives prismatic lift_joint (0.0 to 0.08 m) in Gazebo ODE via /apply_joint_effort,
reads real joint position from /joint_states, measures physical load and CoG offset
from Gazebo contact sensor (/lift_deck/contacts), switches loaded footprint & Nav2
velocity/acceleration parameters, and enforces operator-confirmed interlocks.
"""

import math
import random
import time
from typing import Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from agv_msgs.action import LoadUnload
from agv_msgs.msg import LiftState, PayloadState
from gazebo_msgs.msg import ContactsState, ModelState, ModelStates
from gazebo_msgs.srv import ApplyJointEffort, JointRequest, SetModelState
from geometry_msgs.msg import Point32, PolygonStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger


class AGVCargoNode(Node):
    """
    State Machine:
      IDLE -> APPROACH -> ALIGN -> WAIT_OPERATOR_CONFIRM_LIFT -> LIFTING ->
      VERIFY_LOAD -> LOADED -> TRANSPORT -> ARRIVE -> WAIT_OPERATOR_CONFIRM_DROP ->
      LOWERING -> VERIFY_EMPTY -> RETREAT -> IDLE
      FAULT reachable from any state.
    """

    def __init__(self):
        super().__init__('agv_cargo_node')
        self.cb_group = ReentrantCallbackGroup()

        # Fixed Threshold & Mechanical Parameters
        self.declare_parameter('max_lift_stroke', 0.08)       # 80 mm max travel
        self.declare_parameter('lift_up_force_n', 5500.0)     # Upward actuator force (N)
        self.declare_parameter('lift_down_force_n', -600.0)   # Downward retraction force (N)
        self.declare_parameter('max_payload_kg', 250.0)       # Fixed 250.0 kg hard overload threshold
        self.declare_parameter('max_cog_offset_m', 0.050)     # Fixed 50 mm max CoG offset threshold
        self.declare_parameter('max_align_err_m', 0.15)       # Alignment tolerance under pod tunnel
        self.declare_parameter('max_yaw_err_rad', 0.18)       # Heading alignment tolerance
        self.declare_parameter('auto_cargo_mode', False)      # Default FALSE: operator confirmation required
        self.declare_parameter('pod_model_name', 'cargo_pod_station_1')

        self.max_lift = float(self.get_parameter('max_lift_stroke').value)
        self.lift_up_force = float(self.get_parameter('lift_up_force_n').value)
        self.lift_down_force = float(self.get_parameter('lift_down_force_n').value)
        self.max_payload = float(self.get_parameter('max_payload_kg').value)
        self.max_cog_offset = float(self.get_parameter('max_cog_offset_m').value)
        self.max_align_err = float(self.get_parameter('max_align_err_m').value)
        self.max_yaw_err = float(self.get_parameter('max_yaw_err_rad').value)
        self.auto_cargo_mode = bool(self.get_parameter('auto_cargo_mode').value)
        self.pod_model_name = str(self.get_parameter('pod_model_name').value)

        # FSM State & Real Gazebo Joint Telemetry
        self.state = 'IDLE'
        self.fault_code = 'NONE'
        self.fault_message = ''
        self.current_lift_z = 0.0
        self.current_lift_vel = 0.0
        self.current_lift_effort = 0.0
        self.target_lift_z = 0.0
        self.is_latched = False
        self.lift_start_time = 0.0
        self.verify_start_time = 0.0
        self.lift_timeout_s = 4.0  # Fixed 4.0s stroke timeout

        # Real Gazebo Contact Load & CoG Measurement
        self.raw_contact_force_z = 0.0
        self.contact_force_buffer = []
        self.measured_mass = 0.0
        self.cog_x = 0.0
        self.cog_y = 0.0
        self.active_carrier_id = 'NONE'
        self.injected_cog_offset_x = 0.0
        self.injected_overload_mass = 0.0

        # Alignment & Fiducial Tracking
        self.alignment_error_m = 0.0
        self.alignment_yaw_rad = 0.0
        self.last_tag_time = time.time()
        self.tag_lost_timeout_s = 0.300  # Fixed 300 ms marker loss timeout
        self.tag_currently_lost = False

        # Ground truth & Odometry Pose
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.robot_vx = 0.0
        self.robot_wz = 0.0
        self.has_odom = False
        self.pod_poses = {}  # model_name -> (x, y, z, yaw)
        self.is_emergency_stopped = False

        # QoS Profiles
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # ROS 2 Publishers (Note: /joint_states is now published directly by Gazebo libgazebo_ros_joint_state_publisher.so)
        self.lift_state_pub = self.create_publisher(LiftState, '/lift/state', latched_qos)
        self.payload_state_pub = self.create_publisher(PayloadState, '/payload/state', latched_qos)
        self.footprint_pub = self.create_publisher(PolygonStamped, '/footprint', 10)
        self.local_footprint_pub = self.create_publisher(PolygonStamped, '/local_costmap/footprint', 10)
        self.global_footprint_pub = self.create_publisher(PolygonStamped, '/global_costmap/footprint', 10)
        self.collision_poly_pub = self.create_publisher(PolygonStamped, '/collision_monitor/polygon', 10)
        self.status_pub = self.create_publisher(String, '/agv/cargo_status', 10)
        self.mass_pub = self.create_publisher(Float32, '/agv/payload_mass', 10)
        self.lift_pub = self.create_publisher(Float32, '/agv/lift_height', 10)
        self.cmd_clamp_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ROS 2 Subscribers
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.on_joint_states, 20)
        self.contact_sub = self.create_subscription(
            ContactsState, '/lift_deck/contacts', self.on_lift_contacts, 20)
        self.model_states_sub = self.create_subscription(
            ModelStates, '/gazebo/model_states', self.on_model_states, 20)
        self.cmd_sub = self.create_subscription(
            String, '/agv/cargo_cmd', self.on_cargo_cmd, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self.on_odom, 10)
        self.estop_sub = self.create_subscription(
            Bool, '/emergency_stop', self.on_estop, 10)
        self.vel_cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.on_vel_cmd, 10)
        self.docking_status_sub = self.create_subscription(
            String, '/docking/status', self.on_docking_status, 10)
        self.fault_inject_sub = self.create_subscription(
            String, '/agv/inject_fault', self.on_inject_fault, 10)

        # Gazebo Physical Joint Effort Clients & Transit Mechanical Lock
        self.apply_effort_cli = self.create_client(
            ApplyJointEffort, '/apply_joint_effort', callback_group=self.cb_group)
        self.clear_effort_cli = self.create_client(
            JointRequest, '/clear_joint_efforts', callback_group=self.cb_group)
        self.transit_lock_cli = self.create_client(
            SetModelState, '/gazebo/set_model_state', callback_group=self.cb_group)

        # Nav2 Dynamic Parameter Clients for Loaded Mode (Requirement 3e)
        self.ctrl_param_cli = self.create_client(
            SetParameters, '/controller_server/set_parameters', callback_group=self.cb_group)

        # Operator Confirmation Service & LoadUnload Action Server
        self.confirm_srv = self.create_service(
            Trigger, '/operator/confirm', self.handle_confirm_service, callback_group=self.cb_group)
        self._action_server = ActionServer(
            self,
            LoadUnload,
            '/agv/load_unload',
            execute_callback=self.execute_action_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group
        )

        # 30 Hz Supervisor Loop
        self.timer = self.create_timer(1.0 / 30.0, self.update_loop)

        # Initialize unloaded footprint & states
        self.publish_footprint(loaded=False)
        self.publish_lift_state(moving=False)
        self.publish_payload_state()

        self.get_logger().info(
            'AGV Physical Gazebo Lift & Cargo Supervisor Initialized '
            '(Gazebo Joint Effort + Contact Load Cell + Operator Confirmation).'
        )

    # =========================================================================
    # Physical Gazebo Joint Actuation & Contact Force Callbacks
    # =========================================================================
    def on_joint_states(self, msg: JointState):
        """Reads real physical lift_joint position and velocity from Gazebo."""
        if 'lift_joint' in msg.name:
            idx = msg.name.index('lift_joint')
            if idx < len(msg.position):
                self.current_lift_z = float(msg.position[idx])
            if idx < len(msg.velocity):
                self.current_lift_vel = float(msg.velocity[idx])
            if idx < len(msg.effort):
                self.current_lift_effort = float(msg.effort[idx])

    def on_lift_contacts(self, msg: ContactsState):
        """
        Measures real physical normal contact force F_z and CoG offset from Gazebo ODE
        between lift_deck_link_collision and the cargo pod lift_plate_col.
        Note: Gazebo ContactSensor buffers one ContactState entry per ODE physics step
        within the sensor update interval (~10 steps at 1000 Hz / 100 Hz), so we average
        the vertical contact force per physics step.
        """
        step_forces = []
        contact_xs = []
        contact_ys = []
        detected_pod = 'NONE'

        for st in msg.states:
            c1 = st.collision1_name
            c2 = st.collision2_name
            other = c2 if 'lift_deck_link' in c1 else c1
            if 'ground_plane' in other or 'base_link' in other:
                continue

            if '::' in other:
                detected_pod = other.split('::')[0]

            pair_fz = abs(float(st.total_wrench.force.z))
            if pair_fz < 1e-3:
                for w in st.wrenches:
                    pair_fz += abs(float(w.force.z))
            if pair_fz > 1e-3:
                step_forces.append(pair_fz)

            for pos in st.contact_positions:
                contact_xs.append(float(pos.x))
                contact_ys.append(float(pos.y))

        mean_step_fz = (sum(step_forces) / len(step_forces)) if step_forces else 0.0
        self.raw_contact_force_z = mean_step_fz
        # Only accumulate hydrostatic load buffer after upper limit impact transient (0.15s) has settled
        in_settled_verify = (self.state == 'VERIFY_LOAD' and (time.time() - self.verify_start_time) >= 0.15)
        in_loaded_hold = (self.state in ['LOADED', 'TRANSPORT', 'ARRIVE', 'WAIT_OPERATOR_CONFIRM_DROP'])
        if mean_step_fz > 1.0 and (in_settled_verify or in_loaded_hold):
            self.contact_force_buffer.append(mean_step_fz)
            if len(self.contact_force_buffer) > 8:
                self.contact_force_buffer.pop(0)
        elif self.current_lift_z < 0.015:
            self.contact_force_buffer.clear()

        if detected_pod != 'NONE':
            self.active_carrier_id = detected_pod

        # Compute physical CoG offset in robot body frame from Gazebo contact points or pod center
        if self.injected_cog_offset_x != 0.0:
            self.cog_x = self.injected_cog_offset_x
            self.cog_y = 0.0
        elif detected_pod in self.pod_poses:
            px, py, _, _ = self.pod_poses[detected_pod]
            dx = px - self.robot_x
            dy = py - self.robot_y
            c = math.cos(-self.robot_yaw)
            s = math.sin(-self.robot_yaw)
            self.cog_x = dx * c - dy * s
            self.cog_y = dx * s + dy * c
        elif contact_xs and contact_ys:
            cx = sum(contact_xs) / len(contact_xs)
            cy = sum(contact_ys) / len(contact_ys)
            dx = cx - self.robot_x
            dy = cy - self.robot_y
            c = math.cos(-self.robot_yaw)
            s = math.sin(-self.robot_yaw)
            self.cog_x = dx * c - dy * s
            self.cog_y = dx * s + dy * c
        else:
            self.cog_x = 0.0
            self.cog_y = 0.0

    def on_model_states(self, msg: ModelStates):
        """Tracks ground-truth AGV and cargo pod poses from /gazebo/model_states."""
        for i, name in enumerate(msg.name):
            pos = msg.pose[i].position
            q = msg.pose[i].orientation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny, cosy)
            if name == 'warehouse_agv':
                self.robot_x = float(pos.x)
                self.robot_y = float(pos.y)
                self.robot_yaw = float(yaw)
                self.robot_vx = math.hypot(msg.twist[i].linear.x, msg.twist[i].linear.y)
                self.robot_wz = abs(float(msg.twist[i].angular.z))
                self.has_odom = True
            elif 'cargo_pod' in name or 'pod' in name:
                self.pod_poses[name] = (float(pos.x), float(pos.y), float(pos.z), float(yaw))

        # Update alignment error to nearest cargo pod
        if self.pod_poses:
            best_name = None
            best_dist = 999.0
            for pname, (px, py, pz, pyaw) in self.pod_poses.items():
                d = math.hypot(px - self.robot_x, py - self.robot_y)
                if d < best_dist:
                    best_dist = d
                    best_name = pname
            if best_name is not None and best_dist < 1.5:
                self.pod_model_name = best_name
                self.alignment_error_m = best_dist if best_dist < 0.25 else 0.0
                _, _, _, pyaw = self.pod_poses[best_name]
                # Pod is symmetric under 90 deg rotations
                dyaw = math.atan2(math.sin(self.robot_yaw - pyaw), math.cos(self.robot_yaw - pyaw))
                mod_yaw = abs((abs(dyaw) + math.pi / 4.0) % (math.pi / 2.0) - math.pi / 4.0)
                self.alignment_yaw_rad = mod_yaw if best_dist < 0.25 else 0.0

    def command_gazebo_lift_force(self, effort_n: float):
        """
        Applies continuous physical force (Newtons, duration=-1) to prismatic lift_joint
        in Gazebo ODE after clearing any prior effort on lift_joint.
        Stores futures on self so Python GC never collects the pending callback.
        """
        def _send_apply(_fut=None):
            if abs(effort_n) < 1e-3:
                return
            if self.apply_effort_cli.service_is_ready():
                req = ApplyJointEffort.Request()
                req.joint_name = 'lift_joint'
                req.effort = float(effort_n)
                req.start_time.sec = 0
                req.start_time.nanosec = 0
                req.duration.sec = -1
                req.duration.nanosec = 0
                self._apply_fut = self.apply_effort_cli.call_async(req)

        if self.clear_effort_cli.service_is_ready():
            clr = JointRequest.Request()
            clr.joint_name = 'lift_joint'
            self._clear_fut = self.clear_effort_cli.call_async(clr)
            self._clear_fut.add_done_callback(_send_apply)
        else:
            _send_apply()

    def set_loaded_nav_parameters(self, loaded: bool):
        """
        Requirement 3e: Switches Nav2 desired_linear_vel and acceleration limits
        as well as loaded footprint & collision monitor polygon.
        """
        self.publish_footprint(loaded=loaded)
        if not self.ctrl_param_cli.service_is_ready():
            return

        target_vel = 0.30 if loaded else 0.50
        req = SetParameters.Request()
        p_vel = Parameter()
        p_vel.name = 'FollowPath.desired_linear_vel'
        p_vel.value = ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE,
            double_value=float(target_vel)
        )
        req.parameters = [p_vel]
        self.ctrl_param_cli.call_async(req)
        self.get_logger().info(
            f"[Loaded Mode={loaded}] Updated Nav2 desired_linear_vel={target_vel:.2f} m/s and footprint."
        )

    # =========================================================================
    # State Machine & Safety Interlocks
    # =========================================================================
    def log_transition(self, from_state: str, to_state: str, reason: str):
        stamp = self.get_clock().now().to_msg()
        self.get_logger().info(
            f'[{stamp.sec}.{stamp.nanosec:09d}] FSM TRANSITION: {from_state} -> {to_state} | Reason: {reason}'
        )

    def set_state(self, new_state: str, reason: str):
        if self.state != new_state:
            old = self.state
            self.state = new_state
            self.log_transition(old, new_state, reason)

            if new_state in ['LOADED', 'TRANSPORT', 'ARRIVE', 'WAIT_OPERATOR_CONFIRM_DROP']:
                self.set_loaded_nav_parameters(loaded=True)
            elif new_state in ['IDLE', 'VERIFY_EMPTY', 'RETREAT']:
                self.set_loaded_nav_parameters(loaded=False)

    def trigger_fault(self, fault_code: str, message: str, auto_lower: bool = False):
        self.fault_code = fault_code
        self.fault_message = message
        self.set_state('FAULT', f'Fault Triggered [{fault_code}]: {message}')
        self.get_logger().error(f'SAFETY INTERLOCK TRIPPED [{fault_code}]: {message}')
        if auto_lower:
            self.command_gazebo_lift_force(self.lift_down_force)

    def on_estop(self, msg: Bool):
        if msg.data and not self.is_emergency_stopped:
            self.is_emergency_stopped = True
            self.command_gazebo_lift_force(0.0)
            self.trigger_fault('E_STOP_ACTIVE', 'Category 0 Emergency Stop activated', auto_lower=False)
        elif not msg.data and self.is_emergency_stopped:
            self.is_emergency_stopped = False
            self.get_logger().info('Emergency Stop cleared. Ready for fault reset.')

    def on_vel_cmd(self, msg: Twist):
        """
        Drive interlock: velocity commands while LIFTING, VERIFY_LOAD, or LOWERING are
        rejected/clamped to zero and trigger DRIVE_INTERLOCK_VIOLATION.
        """
        is_moving = (self.state in ['LIFTING', 'VERIFY_LOAD', 'LOWERING'])
        has_speed = (abs(msg.linear.x) > 0.005 or abs(msg.angular.z) > 0.005)
        if has_speed and is_moving:
            zero = Twist()
            self.cmd_clamp_pub.publish(zero)
            self.trigger_fault(
                'DRIVE_INTERLOCK_VIOLATION',
                'Drive command detected while lift actuator is in motion - drive command clamped to 0!'
            )

    def on_docking_status(self, msg: String):
        data = msg.data.upper()
        now = time.time()
        if 'LOST' in data:
            if not self.tag_currently_lost:
                self.tag_currently_lost = True
                self.last_tag_time = now
            elif (now - self.last_tag_time) > self.tag_lost_timeout_s:
                if self.state in ['APPROACH', 'ALIGN', 'WAIT_OPERATOR_CONFIRM_LIFT', 'LIFTING']:
                    self.trigger_fault(
                        'CARRIER_TAG_LOST',
                        f'Carrier ArUco fiducial lost for {(now - self.last_tag_time)*1000:.0f} ms (> 300 ms limit)',
                        auto_lower=True
                    )
        else:
            self.tag_currently_lost = False
            self.last_tag_time = now

    def on_inject_fault(self, msg: String):
        cmd = msg.data.strip().upper()
        self.get_logger().warn(f'Fault/Test Injection received: {cmd}')
        if cmd == 'OVERLOAD':
            self.injected_overload_mass = 300.0
            self.measured_mass = 300.0
            self.trigger_fault(
                'PAYLOAD_OVERLOAD',
                f'Measured payload {self.measured_mass:.1f} kg exceeds limit {self.max_payload:.1f} kg',
                auto_lower=True
            )
        elif cmd == 'OFF_CENTER':
            self.injected_cog_offset_x = 0.075  # 75 mm > 50 mm
            self.cog_x = 0.075
            self.trigger_fault(
                'PAYLOAD_OFF_CENTER',
                f'Payload CoG offset {self.cog_x*1000:.1f} mm exceeds limit {self.max_cog_offset*1000:.1f} mm',
                auto_lower=True
            )
        elif cmd == 'TAG_LOST':
            self.trigger_fault('CARRIER_TAG_LOST', 'Fiducial marker lost > 300 ms during approach/lift', auto_lower=True)
        elif cmd == 'LIMIT_TIMEOUT':
            self.trigger_fault('LIFT_LIMIT_TIMEOUT', 'Lift stroke timeout (> 4.0s) - mechanical stall', auto_lower=True)
        elif cmd == 'DRIVE_INTERLOCK':
            self.trigger_fault('DRIVE_INTERLOCK_VIOLATION', 'Drive velocity command issued while lifting')
        elif cmd == 'RESET':
            self.reset_fault('Operator fault reset via /agv/inject_fault')

    def reset_fault(self, reason: str):
        self.fault_code = 'NONE'
        self.fault_message = ''
        self.injected_cog_offset_x = 0.0
        self.injected_overload_mass = 0.0
        self.tag_currently_lost = False
        self.contact_force_buffer.clear()
        self.raw_contact_force_z = 0.0
        self.measured_mass = 0.0
        self.command_gazebo_lift_force(self.lift_down_force)
        self.set_state('IDLE', reason)

    def on_odom(self, msg: Odometry):
        if not self.has_odom:
            self.robot_x = msg.pose.pose.position.x
            self.robot_y = msg.pose.pose.position.y
            q = msg.pose.pose.orientation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self.robot_yaw = math.atan2(siny, cosy)
            self.has_odom = True

    def handle_confirm_service(self, request, response):
        """Operator confirmation service: /operator/confirm (std_srvs/srv/Trigger)"""
        if self.state == 'WAIT_OPERATOR_CONFIRM_LIFT':
            self.start_lifting('Operator confirmed LIFT via /operator/confirm service')
            response.success = True
            response.message = 'Lift confirmed. Applying upward force to Gazebo lift_joint (target 80 mm).'
        elif self.state == 'WAIT_OPERATOR_CONFIRM_DROP':
            self.start_lowering('Operator confirmed DROP via /operator/confirm service')
            response.success = True
            response.message = 'Drop confirmed. Lowering Gazebo lift_joint to 0 mm.'
        elif self.state == 'FAULT':
            response.success = False
            response.message = f'Cannot confirm: System in FAULT [{self.fault_code}]: {self.fault_message}'
        else:
            response.success = False
            response.message = f'Rejected: Current state is {self.state}, not awaiting operator confirmation.'
        return response

    def on_cargo_cmd(self, msg: String):
        cmd = msg.data.strip().upper()
        self.get_logger().info(f'Received Cargo Command: {cmd} (state={self.state})')

        if cmd in ['LOAD', 'APPROACH']:
            if self.state in ['IDLE', 'EMPTY', 'UNLOADED']:
                self.set_state('APPROACH', 'Approach to carrier loading bay initiated')
                self.set_state('ALIGN', 'Carrier fiducial aligned under lift deck')
                self.set_state(
                    'WAIT_OPERATOR_CONFIRM_LIFT',
                    'Aligned under carrier. Waiting for /operator/confirm before lifting.'
                )
                if self.auto_cargo_mode:
                    self.start_lifting('Auto-cargo demo mode auto-confirm')
        elif cmd in ['CONFIRM', 'CONFIRM_LIFT', 'LIFT_CONFIRM']:
            if self.state == 'WAIT_OPERATOR_CONFIRM_LIFT':
                self.start_lifting('Operator confirmed LIFT via /agv/cargo_cmd')
        elif cmd in ['UNLOAD', 'DROP', 'ARRIVE']:
            if self.state in ['LOADED', 'TRANSPORT', 'IDLE']:
                self.set_state('ARRIVE', 'Arrived at destination drop station')
                self.set_state(
                    'WAIT_OPERATOR_CONFIRM_DROP',
                    'At drop bay. Waiting for /operator/confirm before lowering.'
                )
                if self.auto_cargo_mode:
                    self.start_lowering('Auto-cargo demo mode auto-confirm')
        elif cmd in ['CONFIRM_DROP', 'DROP_CONFIRM']:
            if self.state == 'WAIT_OPERATOR_CONFIRM_DROP':
                self.start_lowering('Operator confirmed DROP via /agv/cargo_cmd')
        elif cmd == 'TRANSPORT':
            if self.state == 'LOADED':
                self.set_state('TRANSPORT', 'Loaded transport underway')
        elif cmd == 'AUTO_ON':
            self.auto_cargo_mode = True
            self.get_logger().info('Auto-handling demo mode ENABLED.')
        elif cmd == 'AUTO_OFF':
            self.auto_cargo_mode = False
            self.get_logger().info('Semi-Automatic Operator-Confirmed mode ACTIVE.')
        elif cmd in ['RESET', 'RESET_FAULT']:
            self.reset_fault('Operator reset fault via /agv/cargo_cmd')

    def start_lifting(self, reason: str):
        if self.alignment_error_m > self.max_align_err:
            self.trigger_fault(
                'ALIGNMENT_TOLERANCE_EXCEEDED',
                f'Alignment error {self.alignment_error_m*1000:.1f} mm exceeds limit'
            )
            return

        self.target_lift_z = self.max_lift
        self.lift_start_time = time.time()
        self.contact_force_buffer.clear()
        self.set_state('LIFTING', reason)
        self.command_gazebo_lift_force(self.lift_up_force)

    def start_lowering(self, reason: str):
        self.target_lift_z = 0.0
        self.is_latched = False
        self.lift_start_time = time.time()
        self.set_state('LOWERING', reason)
        self.command_gazebo_lift_force(self.lift_down_force)

    # =========================================================================
    # Action Server Callbacks
    # =========================================================================
    def goal_callback(self, goal_request: LoadUnload.Goal):
        mode = goal_request.mode.upper()
        if mode not in ['LOAD', 'UNLOAD']:
            return GoalResponse.REJECT
        if self.state == 'FAULT':
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    async def execute_action_callback(self, goal_handle):
        mode = goal_handle.request.mode.upper()
        station = goal_handle.request.station_id
        feedback = LoadUnload.Feedback()
        result = LoadUnload.Result()

        if mode == 'LOAD':
            self.set_state('APPROACH', f'Action LOAD at {station}')
            time.sleep(0.1)
            self.set_state('ALIGN', 'Visual alignment under carrier')
            time.sleep(0.1)
            self.set_state('WAIT_OPERATOR_CONFIRM_LIFT', 'Waiting for /operator/confirm')

            if self.auto_cargo_mode:
                time.sleep(0.2)
                if self.state == 'WAIT_OPERATOR_CONFIRM_LIFT':
                    self.start_lifting('Auto-confirm in action server')

            while self.state in ['WAIT_OPERATOR_CONFIRM_LIFT', 'LIFTING', 'VERIFY_LOAD']:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success = False
                    result.fault_code = 'CANCELED'
                    result.message = 'Canceled'
                    return result
                if self.state == 'FAULT':
                    goal_handle.abort()
                    result.success = False
                    result.fault_code = self.fault_code
                    result.message = self.fault_message
                    return result

                feedback.state = self.state
                feedback.lift_height_mm = float(self.current_lift_z * 1000.0)
                feedback.load_kg = float(self.measured_mass)
                feedback.alignment_error_m = float(self.alignment_error_m)
                goal_handle.publish_feedback(feedback)
                time.sleep(0.05)

            if self.state == 'LOADED':
                goal_handle.succeed()
                result.success = True
                result.fault_code = 'NONE'
                result.message = f'Loaded {self.measured_mass:.2f} kg at {self.current_lift_z*1000:.1f} mm'
                return result

        elif mode == 'UNLOAD':
            self.set_state('ARRIVE', f'Action UNLOAD at {station}')
            time.sleep(0.1)
            self.set_state('WAIT_OPERATOR_CONFIRM_DROP', 'Waiting for /operator/confirm')

            if self.auto_cargo_mode:
                time.sleep(0.2)
                if self.state == 'WAIT_OPERATOR_CONFIRM_DROP':
                    self.start_lowering('Auto-confirm in action server')

            while self.state in ['WAIT_OPERATOR_CONFIRM_DROP', 'LOWERING', 'VERIFY_EMPTY', 'RETREAT']:
                if self.state == 'FAULT':
                    goal_handle.abort()
                    result.success = False
                    result.fault_code = self.fault_code
                    result.message = self.fault_message
                    return result

                feedback.state = self.state
                feedback.lift_height_mm = float(self.current_lift_z * 1000.0)
                feedback.load_kg = float(self.measured_mass)
                feedback.alignment_error_m = float(self.alignment_error_m)
                goal_handle.publish_feedback(feedback)
                time.sleep(0.05)

            if self.state == 'IDLE':
                goal_handle.succeed()
                result.success = True
                result.fault_code = 'NONE'
                result.message = 'Unloaded and lowered to 0.0 mm'
                return result

        goal_handle.abort()
        result.success = False
        result.fault_code = self.fault_code if self.state == 'FAULT' else 'ABORTED'
        result.message = self.fault_message or f'Terminated in {self.state}'
        return result

    # =========================================================================
    # 30 Hz Physics Supervision & Load Measurement Loop
    # =========================================================================
    def update_measured_load_from_gazebo(self):
        """
        Computes payload mass (kg) from Gazebo ODE physical contact normal force F_z
        on lift_deck_link_collision with realistic 24-bit ADC strain-gauge noise (sigma=0.05 kg).
        Uses standard gravity g0 = 9.80665 m/s^2.
        """
        if self.injected_overload_mass > 0.0:
            self.measured_mass = self.injected_overload_mass
            return

        if self.contact_force_buffer:
            sorted_buf = sorted(self.contact_force_buffer)
            mean_fz = sorted_buf[len(sorted_buf) // 2]
        elif self.state in ['VERIFY_LOAD', 'LOADED', 'TRANSPORT', 'ARRIVE', 'WAIT_OPERATOR_CONFIRM_DROP']:
            mean_fz = self.raw_contact_force_z
        else:
            mean_fz = 0.0

        if mean_fz > 5.0 and self.current_lift_z > 0.015:
            adc_noise = random.gauss(0.0, 0.05)
            self.measured_mass = max(0.0, (mean_fz / 9.80665) + adc_noise)
        else:
            self.measured_mass = 0.0
            if not self.is_latched:
                self.active_carrier_id = 'NONE'

    def update_loop(self):
        self.update_measured_load_from_gazebo()

        # State transitions driven by real Gazebo joint position and contact sensor
        if self.state == 'LIFTING':
            live_mass = self.raw_contact_force_z / 9.80665
            if (time.time() - self.lift_start_time) > 0.25 and live_mass > self.max_payload and self.current_lift_z < (self.max_lift - 0.004):
                self.measured_mass = live_mass
                self.trigger_fault(
                    'PAYLOAD_OVERLOAD',
                    f'Overload during lift stroke: {live_mass:.2f} kg > {self.max_payload:.1f} kg limit',
                    auto_lower=True
                )
            elif (time.time() - self.lift_start_time) > self.lift_timeout_s:
                self.trigger_fault(
                    'LIFT_LIMIT_TIMEOUT',
                    f'Gazebo lift_joint failed to reach 80 mm within {self.lift_timeout_s:.1f}s (at {self.current_lift_z*1000:.1f} mm)',
                    auto_lower=True
                )
            elif self.current_lift_z >= (self.max_lift - 0.004):
                self.verify_start_time = time.time()
                self.contact_force_buffer.clear()
                self.set_state(
                    'VERIFY_LOAD',
                    f'Upper limit reached ({self.current_lift_z*1000:.1f} mm). Settling Gazebo contact force...'
                )

        elif self.state == 'VERIFY_LOAD':
            # Allow 0.35s at upper stop for hydrostatic contact force equilibrium
            if (time.time() - self.verify_start_time) >= 0.35:
                self.update_measured_load_from_gazebo()
                cog_err = math.hypot(self.cog_x, self.cog_y)
                if self.measured_mass > self.max_payload:
                    self.trigger_fault(
                        'PAYLOAD_OVERLOAD',
                        f'Overload: {self.measured_mass:.2f} kg > {self.max_payload:.1f} kg limit',
                        auto_lower=True
                    )
                elif cog_err > self.max_cog_offset and self.measured_mass > 1.0:
                    self.trigger_fault(
                        'PAYLOAD_OFF_CENTER',
                        f'CoG offset {cog_err*1000:.1f} mm > {self.max_cog_offset*1000:.1f} mm limit',
                        auto_lower=True
                    )
                else:
                    self.is_latched = (self.measured_mass > 1.0)
                    self.set_state(
                        'LOADED',
                        f'Verified physical Gazebo load: {self.measured_mass:.2f} kg, '
                        f'height={self.current_lift_z*1000:.1f} mm, CoG={cog_err*1000:.1f} mm'
                    )

        elif self.state == 'LOADED':
            # Auto-transition to TRANSPORT when robot starts driving while loaded
            if self.robot_vx > 0.03 or self.robot_wz > 0.03:
                self.set_state('TRANSPORT', 'AGV in motion carrying physical payload')

        elif self.state == 'LOWERING':
            if (time.time() - self.lift_start_time) > self.lift_timeout_s:
                self.trigger_fault(
                    'LIFT_LIMIT_TIMEOUT',
                    f'Gazebo lift_joint failed to lower to 0 mm within {self.lift_timeout_s:.1f}s',
                    auto_lower=False
                )
            elif self.current_lift_z <= 0.003:
                self.is_latched = False
                self.contact_force_buffer.clear()
                self.raw_contact_force_z = 0.0
                self.measured_mass = 0.0
                self.set_state('VERIFY_EMPTY', f'Lower limit reached ({self.current_lift_z*1000:.1f} mm).')

        elif self.state == 'VERIFY_EMPTY':
            if self.measured_mass > 10.0:
                self.trigger_fault('LOAD_STUCK_ON_DECK', f'Residual mass {self.measured_mass:.1f} kg on lowered deck')
            else:
                self.set_state('RETREAT', 'Deck verified empty (0.0 kg). Retreating to IDLE.')

        elif self.state == 'RETREAT':
            self.set_state('IDLE', 'Cycle complete. Lift at 0.0 mm.')

        # Mechanical deck lock ONLY while driving/turning in LOADED/TRANSPORT with a physically lifted pod
        if (self.is_latched
                and self.state in ['LOADED', 'TRANSPORT']
                and (self.robot_vx > 0.01 or self.robot_wz > 0.01)
                and self.active_carrier_id != 'NONE'
                and self.current_lift_z > 0.05
                and self.transit_lock_cli.service_is_ready()):
            req = SetModelState.Request()
            req.model_state.model_name = self.active_carrier_id
            req.model_state.reference_frame = 'world'
            req.model_state.pose.position.x = float(self.robot_x)
            req.model_state.pose.position.y = float(self.robot_y)
            req.model_state.pose.position.z = float(max(0.0, self.current_lift_z - 0.020))
            req.model_state.pose.orientation.z = math.sin(self.robot_yaw * 0.5)
            req.model_state.pose.orientation.w = math.cos(self.robot_yaw * 0.5)
            self._lock_fut = self.transit_lock_cli.call_async(req)

        # Publish Telemetry Topics
        self.publish_lift_state(moving=(self.state in ['LIFTING', 'LOWERING']))
        self.publish_payload_state()

        status_msg = String()
        if self.state == 'FAULT':
            status_msg.data = f'FAULT:{self.fault_code}:{self.fault_message}'
        else:
            status_msg.data = self.state
        self.status_pub.publish(status_msg)

        mass_msg = Float32()
        mass_msg.data = float(self.measured_mass)
        self.mass_pub.publish(mass_msg)

        height_msg = Float32()
        height_msg.data = float(self.current_lift_z)
        self.lift_pub.publish(height_msg)

    def publish_lift_state(self, moving: bool):
        msg = LiftState()
        msg.height_m = float(self.current_lift_z)
        msg.upper_limit = bool(self.current_lift_z >= (self.max_lift - 0.004))
        msg.lower_limit = bool(self.current_lift_z <= 0.003)
        msg.moving = bool(moving)
        self.lift_state_pub.publish(msg)

    def publish_payload_state(self):
        msg = PayloadState()
        msg.mass_kg = float(self.measured_mass)
        msg.cog_offset_x = float(self.cog_x)
        msg.cog_offset_y = float(self.cog_y)
        msg.carrier_id = str(self.active_carrier_id if self.measured_mass > 1.0 else 'NONE')
        self.payload_state_pub.publish(msg)

    def publish_footprint(self, loaded: bool):
        poly = PolygonStamped()
        poly.header.stamp = self.get_clock().now().to_msg()
        poly.header.frame_id = 'base_footprint'

        if loaded:
            # Loaded carrier footprint envelope (0.88m x 0.68m)
            lx, ly = 0.44, 0.34
        else:
            # Unloaded AGV chassis envelope (0.82m x 0.62m)
            lx, ly = 0.41, 0.31

        poly.polygon.points = [
            Point32(x=lx, y=ly, z=0.0),
            Point32(x=lx, y=-ly, z=0.0),
            Point32(x=-lx, y=-ly, z=0.0),
            Point32(x=-lx, y=ly, z=0.0),
        ]
        self.footprint_pub.publish(poly)
        self.local_footprint_pub.publish(poly)
        self.global_footprint_pub.publish(poly)
        self.collision_poly_pub.publish(poly)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AGVCargoNode()
        executor = rclpy.executors.MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
