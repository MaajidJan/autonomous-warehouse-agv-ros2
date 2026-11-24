#!/usr/bin/env python3
"""
Autonomous Warehouse AGV - Industrial Semi-Automatic Cargo Handling & Lift Supervisor Node
Implements ISO 3691-4 compliant semi-automatic cargo transfer with operator confirmation,
4-load-cell weighing, CoG offset safety monitoring, dynamic Nav2 footprint switching,
and Gazebo physics latch synchronization.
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
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import Point32, PolygonStamped, Twist
from nav_msgs.msg import Odometry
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

        # Parameters
        self.declare_parameter('max_lift_stroke', 0.08)       # 80 mm max travel
        self.declare_parameter('lift_speed', 0.04)            # 40 mm/s (2s full travel)
        self.declare_parameter('cargo_mass_kg', 120.0)        # Nominal 120 kg pallet stand
        self.declare_parameter('max_payload_kg', 250.0)       # 250 kg hard overload limit
        self.declare_parameter('max_cog_offset_m', 0.05)      # 50 mm max center-of-gravity offset
        self.declare_parameter('max_align_err_m', 0.010)      # 10 mm alignment tolerance
        self.declare_parameter('max_yaw_err_rad', 0.0349)     # 2.0 degrees heading tolerance
        self.declare_parameter('auto_cargo_mode', False)      # Default: FALSE (Semi-automatic operator confirmed)
        self.declare_parameter('pod_model_name', 'cargo_pod_station_1')

        self.max_lift = float(self.get_parameter('max_lift_stroke').value)
        self.lift_speed = float(self.get_parameter('lift_speed').value)
        self.nominal_cargo_mass = float(self.get_parameter('cargo_mass_kg').value)
        self.max_payload = float(self.get_parameter('max_payload_kg').value)
        self.max_cog_offset = float(self.get_parameter('max_cog_offset_m').value)
        self.max_align_err = float(self.get_parameter('max_align_err_m').value)
        self.max_yaw_err = float(self.get_parameter('max_yaw_err_rad').value)
        self.auto_cargo_mode = bool(self.get_parameter('auto_cargo_mode').value)
        self.pod_model_name = str(self.get_parameter('pod_model_name').value)

        # FSM State & Physical Variables
        self.state = 'IDLE'
        self.fault_code = 'NONE'
        self.fault_message = ''
        self.current_lift_z = 0.0
        self.target_lift_z = 0.0
        self.is_latched = False
        self.lift_start_time = 0.0
        self.lift_timeout_s = 4.0  # 4 seconds timeout for 80 mm at 40 mm/s

        # Weighing & CoG Sensors (Simulated 4 load cells)
        self.cell_fl = 0.0
        self.cell_fr = 0.0
        self.cell_rl = 0.0
        self.cell_rr = 0.0
        self.measured_mass = 0.0
        self.cog_x = 0.0
        self.cog_y = 0.0

        # Alignment tracking
        self.alignment_error_m = 0.004
        self.alignment_yaw_rad = 0.008
        self.last_tag_time = self.get_clock().now()
        self.tag_lost_timeout_s = 0.300  # 300 ms tag lost timeout

        # AGV Odometry Pose tracking
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.robot_vx = 0.0
        self.robot_wz = 0.0
        self.has_odom = False
        self.is_emergency_stopped = False

        # Active Action Goal Handle
        self._action_goal_handle = None

        # QoS Profiles
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # ROS 2 Publishers
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.lift_state_pub = self.create_publisher(LiftState, '/lift/state', latched_qos)
        self.payload_state_pub = self.create_publisher(PayloadState, '/payload/state', latched_qos)
        self.footprint_pub = self.create_publisher(PolygonStamped, '/footprint', 10)
        self.status_pub = self.create_publisher(String, '/agv/cargo_status', 10)
        self.mass_pub = self.create_publisher(Float32, '/agv/payload_mass', 10)
        self.lift_pub = self.create_publisher(Float32, '/agv/lift_height', 10)

        # ROS 2 Subscribers
        self.cmd_sub = self.create_subscription(String, '/agv/cargo_cmd', self.on_cargo_cmd, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.estop_sub = self.create_subscription(Bool, '/emergency_stop', self.on_estop, 10)
        self.vel_cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.on_vel_cmd, 10)
        self.docking_status_sub = self.create_subscription(String, '/docking/status', self.on_docking_status, 10)
        self.fault_inject_sub = self.create_subscription(String, '/agv/inject_fault', self.on_inject_fault, 10)

        # ROS 2 Services & Actions
        self.confirm_srv = self.create_service(Trigger, '/operator/confirm', self.handle_confirm_service)
        self._action_server = ActionServer(
            self,
            LoadUnload,
            '/agv/load_unload',
            execute_callback=self.execute_action_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback
        )

        # Gazebo Service Client
        self.set_model_cli = self.create_client(SetModelState, '/gazebo/set_model_state')

        # Control Loop (30 Hz)
        self.timer = self.create_timer(1.0 / 30.0, self.update_loop)

        # Publish initial footprint and state
        self.publish_footprint(loaded=False)
        self.publish_lift_state(moving=False)
        self.publish_payload_state()

        self.get_logger().info('AGV Semi-Automatic Cargo & Lift Supervisor Initialized (Default: Operator-Confirmed).')

    def log_transition(self, from_state: str, to_state: str, reason: str):
        stamp = self.get_clock().now().to_msg()
        sec = stamp.sec
        nanosec = stamp.nanosec
        self.get_logger().info(f'[{sec}.{nanosec:09d}] FSM TRANSITION: {from_state} -> {to_state} | Reason: {reason}')

    def set_state(self, new_state: str, reason: str):
        if self.state != new_state:
            old = self.state
            self.state = new_state
            self.log_transition(old, new_state, reason)

            # Update footprint dynamically on transition
            if new_state in ['LOADED', 'TRANSPORT', 'ARRIVE', 'WAIT_OPERATOR_CONFIRM_DROP', 'LOWERING']:
                self.publish_footprint(loaded=True)
            elif new_state in ['IDLE', 'APPROACH', 'ALIGN', 'WAIT_OPERATOR_CONFIRM_LIFT', 'LIFTING', 'VERIFY_EMPTY', 'RETREAT']:
                self.publish_footprint(loaded=False)

    def trigger_fault(self, fault_code: str, message: str):
        self.fault_code = fault_code
        self.fault_message = message
        self.set_state('FAULT', f'Fault Triggered [{fault_code}]: {message}')
        self.get_logger().error(f'🚨 SAFETY INTERLOCK TRIPPED [{fault_code}]: {message}')

    def on_estop(self, msg: Bool):
        if msg.data and not self.is_emergency_stopped:
            self.is_emergency_stopped = True
            self.trigger_fault('E_STOP_ACTIVE', 'Hardware Category 0 Emergency Stop or Laser Bumper activated')
        elif not msg.data and self.is_emergency_stopped:
            self.is_emergency_stopped = False
            self.get_logger().info('Emergency Stop cleared. Ready for manual fault reset.')

    def on_vel_cmd(self, msg: Twist):
        # Drive interlock: drive commands rejected while lift is moving or not at limit switch
        is_moving = (self.state in ['LIFTING', 'LOWERING'])
        at_limit = (self.current_lift_z <= 0.002 or self.current_lift_z >= (self.max_lift - 0.002))
        has_speed = (abs(msg.linear.x) > 0.001 or abs(msg.angular.z) > 0.001)

        if has_speed and (is_moving or not at_limit):
            self.trigger_fault('DRIVE_INTERLOCK_VIOLATION', 'Velocity command detected while lift deck is in motion or intermediate position!')

    def on_docking_status(self, msg: String):
        data = msg.data
        if 'LOST' in data or 'LOST_TAG' in data:
            if (self.get_clock().now() - self.last_tag_time).nanoseconds * 1e-9 > self.tag_lost_timeout_s:
                if self.state in ['APPROACH', 'ALIGN']:
                    self.trigger_fault('CARRIER_TAG_LOST', f'Carrier visual fiducial lost for > {self.tag_lost_timeout_s}s during docking')
        else:
            self.last_tag_time = self.get_clock().now()

    def on_inject_fault(self, msg: String):
        cmd = msg.data.strip().upper()
        self.get_logger().warn(f'Simulation Fault Injection received: {cmd}')
        if cmd == 'OVERLOAD':
            self.nominal_cargo_mass = 320.0
            self.measured_mass = 320.0  # Exceeds 250 kg limit
            self.trigger_fault('PAYLOAD_OVERLOAD', f'Measured payload {self.measured_mass:.1f} kg exceeds limit {self.max_payload:.1f} kg')
        elif cmd == 'OFF_CENTER':
            self.cog_x = 0.075  # 75 mm offset > 50 mm
            self.trigger_fault('PAYLOAD_OFF_CENTER', f'Payload Center-of-Gravity offset {self.cog_x*1000:.1f} mm exceeds tolerance {self.max_cog_offset*1000:.1f} mm')
        elif cmd == 'TAG_LOST':
            self.trigger_fault('CARRIER_TAG_LOST', 'Simulated visual fiducial loss timeout exceeded (>300ms)')
        elif cmd == 'LIMIT_TIMEOUT':
            self.trigger_fault('LIFT_LIMIT_TIMEOUT', 'Lift actuator stroke timeout exceeded (>4.0s) - mechanical stall detected')
        elif cmd == 'DRIVE_INTERLOCK':
            self.trigger_fault('DRIVE_INTERLOCK_VIOLATION', 'Drive command issued while lift actuator active')
        elif cmd == 'RESET':
            self.fault_code = 'NONE'
            self.fault_message = ''
            self.nominal_cargo_mass = 120.0
            self.cog_x = 0.0
            self.cog_y = 0.0
            self.set_state('IDLE', 'Operator fault reset acknowledged')

    def on_odom(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        self.robot_vx = msg.twist.twist.linear.x
        self.robot_wz = msg.twist.twist.angular.z
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny, cosy)
        self.has_odom = True

    def handle_confirm_service(self, request, response):
        """Operator confirmation service: /operator/confirm (std_srvs/srv/Trigger)"""
        if self.state == 'WAIT_OPERATOR_CONFIRM_LIFT':
            self.start_lifting('Operator confirmed LIFT via service /operator/confirm')
            response.success = True
            response.message = 'Lift confirmed. Actuating electric lift deck to 80 mm.'
        elif self.state == 'WAIT_OPERATOR_CONFIRM_DROP':
            self.start_lowering('Operator confirmed DROP via service /operator/confirm')
            response.success = True
            response.message = 'Drop confirmed. Lowering electric lift deck to release payload.'
        elif self.state == 'FAULT':
            response.success = False
            response.message = f'Cannot confirm: System is in FAULT state [{self.fault_code}]: {self.fault_message}'
        else:
            response.success = False
            response.message = f'Confirmation rejected: Current state is {self.state}, not awaiting confirmation.'
        return response

    def on_cargo_cmd(self, msg: String):
        cmd = msg.data.strip().upper()
        self.get_logger().info(f'Received Cargo Command: {cmd}')

        if cmd in ['LOAD', 'APPROACH']:
            if self.state in ['IDLE', 'EMPTY', 'UNLOADED']:
                self.set_state('APPROACH', 'Initiating approach to carrier loading zone')
                self.set_state('ALIGN', 'Carrier detected; visual servo alignment')
                self.set_state('WAIT_OPERATOR_CONFIRM_LIFT', 'Alignment complete within 10mm tolerance. Awaiting operator confirmation.')
        elif cmd in ['CONFIRM', 'CONFIRM_LIFT', 'LIFT_CONFIRM']:
            if self.state == 'WAIT_OPERATOR_CONFIRM_LIFT':
                self.start_lifting('Operator confirmed LIFT via topic /agv/cargo_cmd')
        elif cmd in ['CONFIRM_DROP', 'DROP_CONFIRM']:
            if self.state == 'WAIT_OPERATOR_CONFIRM_DROP':
                self.start_lowering('Operator confirmed DROP via topic /agv/cargo_cmd')
        elif cmd in ['RAISE', 'LIFT_UP']:
            if self.state in ['IDLE', 'WAIT_OPERATOR_CONFIRM_LIFT']:
                self.start_lifting('Direct operator command RAISE')
        elif cmd in ['UNLOAD', 'DROP']:
            if self.state in ['LOADED', 'IDLE']:
                self.set_state('ARRIVE', 'Arrived at destination drop bay')
                self.set_state('WAIT_OPERATOR_CONFIRM_DROP', 'Awaiting operator confirmation to drop carrier')
        elif cmd in ['LOWER', 'LIFT_DOWN']:
            if self.state in ['LOADED', 'WAIT_OPERATOR_CONFIRM_DROP']:
                self.start_lowering('Direct operator command LOWER')
        elif cmd == 'AUTO_ON':
            self.auto_cargo_mode = True
            self.get_logger().info('Autonomous Cargo Auto-Handling Mode ENABLED (Demo Mode).')
        elif cmd == 'AUTO_OFF':
            self.auto_cargo_mode = False
            self.get_logger().info('Semi-Automatic Mode RESTORED (Operator Confirmation Required).')
        elif cmd in ['RESET', 'RESET_FAULT']:
            self.fault_code = 'NONE'
            self.fault_message = ''
            self.nominal_cargo_mass = 120.0
            self.cog_x = 0.0
            self.cog_y = 0.0
            self.set_state('IDLE', 'Operator reset fault')

    def start_lifting(self, reason: str):
        # Interlock check: alignment error <= 10 mm and yaw <= 2 deg
        if self.alignment_error_m > self.max_align_err or self.alignment_yaw_rad > self.max_yaw_err:
            self.trigger_fault('ALIGNMENT_TOLERANCE_EXCEEDED',
                               f'Alignment error ({self.alignment_error_m*1000:.1f} mm, {math.degrees(self.alignment_yaw_rad):.1f} deg) exceeds tolerance (10 mm, 2.0 deg)')
            return

        self.target_lift_z = self.max_lift
        self.lift_start_time = time.time()
        self.set_state('LIFTING', reason)

    def start_lowering(self, reason: str):
        self.target_lift_z = 0.0
        self.lift_start_time = time.time()
        self.set_state('LOWERING', reason)

    def goal_callback(self, goal_request: LoadUnload.Goal):
        mode = goal_request.mode.upper()
        if mode not in ['LOAD', 'UNLOAD']:
            self.get_logger().warn(f'Rejecting goal: invalid mode {mode}')
            return GoalResponse.REJECT
        if self.state == 'FAULT':
            self.get_logger().warn('Rejecting goal: system currently in FAULT state')
            return GoalResponse.REJECT
        self.get_logger().info(f'Accepting LoadUnload Action Goal: Station={goal_request.station_id}, Mode={mode}')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Received request to cancel LoadUnload action goal')
        return CancelResponse.ACCEPT

    async def execute_action_callback(self, goal_handle):
        self._action_goal_handle = goal_handle
        mode = goal_handle.request.mode.upper()
        station = goal_handle.request.station_id
        self.get_logger().info(f'Executing LoadUnload Action: {mode} at {station}')

        feedback = LoadUnload.Feedback()
        result = LoadUnload.Result()

        if mode == 'LOAD':
            self.set_state('APPROACH', f'Action goal LOAD initiated for {station}')
            # Simulate approach and alignment phase
            for _ in range(20):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success = False
                    result.fault_code = 'CANCELED'
                    result.message = 'Goal canceled by client'
                    return result
                if self.state == 'FAULT':
                    goal_handle.abort()
                    result.success = False
                    result.fault_code = self.fault_code
                    result.message = self.fault_message
                    return result
                time.sleep(0.05)

            self.set_state('ALIGN', 'Fine visual alignment under carrier')
            time.sleep(0.5)

            # Move to WAIT_OPERATOR_CONFIRM_LIFT
            self.set_state('WAIT_OPERATOR_CONFIRM_LIFT', 'Alignment complete within 10mm. Waiting for human confirmation.')

            # If auto_cargo_mode is enabled (simulation demo mode), auto-confirm after 1 second
            if self.auto_cargo_mode:
                time.sleep(1.0)
                if self.state == 'WAIT_OPERATOR_CONFIRM_LIFT':
                    self.start_lifting('Auto-handling demo auto-confirmation')

            # Wait for lift completion or fault
            while self.state in ['WAIT_OPERATOR_CONFIRM_LIFT', 'LIFTING', 'VERIFY_LOAD']:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success = False
                    result.fault_code = 'CANCELED'
                    result.message = 'Goal canceled by client'
                    return result
                if self.state == 'FAULT':
                    goal_handle.abort()
                    result.success = False
                    result.fault_code = self.fault_code
                    result.message = self.fault_message
                    return result

                feedback.state = self.state
                feedback.lift_height_mm = self.current_lift_z * 1000.0
                feedback.load_kg = self.measured_mass
                feedback.alignment_error_m = self.alignment_error_m
                goal_handle.publish_feedback(feedback)
                time.sleep(0.1)

            if self.state == 'LOADED':
                goal_handle.succeed()
                result.success = True
                result.fault_code = 'NONE'
                result.message = f'Cargo successfully loaded and latched ({self.measured_mass:.1f} kg).'
                return result

        elif mode == 'UNLOAD':
            self.set_state('ARRIVE', f'Action goal UNLOAD initiated at drop bay {station}')
            time.sleep(0.5)
            self.set_state('WAIT_OPERATOR_CONFIRM_DROP', 'Arrived at drop bay. Waiting for human confirmation.')

            if self.auto_cargo_mode:
                time.sleep(1.0)
                if self.state == 'WAIT_OPERATOR_CONFIRM_DROP':
                    self.start_lowering('Auto-handling demo auto-confirmation')

            while self.state in ['WAIT_OPERATOR_CONFIRM_DROP', 'LOWERING', 'VERIFY_EMPTY', 'RETREAT']:
                if self.state == 'FAULT':
                    goal_handle.abort()
                    result.success = False
                    result.fault_code = self.fault_code
                    result.message = self.fault_message
                    return result

                feedback.state = self.state
                feedback.lift_height_mm = self.current_lift_z * 1000.0
                feedback.load_kg = self.measured_mass
                feedback.alignment_error_m = self.alignment_error_m
                goal_handle.publish_feedback(feedback)
                time.sleep(0.1)

            if self.state == 'IDLE':
                goal_handle.succeed()
                result.success = True
                result.fault_code = 'NONE'
                result.message = 'Payload deposited and AGV retreated to IDLE.'
                return result

        goal_handle.abort()
        result.success = False
        result.fault_code = 'ABORTED'
        result.message = f'Terminated in state {self.state}'
        return result

    def simulate_load_cells(self):
        """Simulates 4 strain-gauge load cells with 24-bit ADC noise (sigma = 0.05 kg)"""
        noise = random.gauss(0.0, 0.05)
        if self.is_latched or self.state in ['LIFTING', 'VERIFY_LOAD']:
            # Mass scales up as stroke engages carrier plate (past 30 mm)
            contact_ratio = min(1.0, max(0.0, (self.current_lift_z - 0.03) / 0.04)) if self.state == 'LIFTING' else 1.0
            mass_to_distribute = self.nominal_cargo_mass * (contact_ratio if self.state == 'LIFTING' else 1.0)
            quarter = (mass_to_distribute / 4.0)
            self.cell_fl = quarter + (self.cog_x * 100.0) + (self.cog_y * 100.0) + random.gauss(0, 0.02)
            self.cell_fr = quarter + (self.cog_x * 100.0) - (self.cog_y * 100.0) + random.gauss(0, 0.02)
            self.cell_rl = quarter - (self.cog_x * 100.0) + (self.cog_y * 100.0) + random.gauss(0, 0.02)
            self.cell_rr = quarter - (self.cog_x * 100.0) - (self.cog_y * 100.0) + random.gauss(0, 0.02)
            self.measured_mass = max(0.0, (self.cell_fl + self.cell_fr + self.cell_rl + self.cell_rr) + noise)
        else:
            self.cell_fl = random.gauss(0.0, 0.02)
            self.cell_fr = random.gauss(0.0, 0.02)
            self.cell_rl = random.gauss(0.0, 0.02)
            self.cell_rr = random.gauss(0.0, 0.02)
            self.measured_mass = max(0.0, abs(noise))

    def update_loop(self):
        dt = 1.0 / 30.0

        # Update simulated load cells
        self.simulate_load_cells()

        # Lift Motion Simulation & Limit Switch Detection
        if self.state == 'LIFTING':
            # Check for actuator stroke timeout
            if (time.time() - self.lift_start_time) > self.lift_timeout_s:
                self.trigger_fault('LIFT_LIMIT_TIMEOUT', f'Actuator failed to reach upper limit within {self.lift_timeout_s}s')
            else:
                self.current_lift_z += self.lift_speed * dt
                if self.current_lift_z >= self.target_lift_z:
                    self.current_lift_z = self.target_lift_z
                    # Transition to VERIFY_LOAD
                    self.set_state('VERIFY_LOAD', 'Top limit switch engaged. Inspecting load cell mass and CoG offset.')

        elif self.state == 'VERIFY_LOAD':
            # Verify 4 load cells: mass > threshold (e.g. > 15 kg), overload check (< 250 kg), and CoG offset (< 50 mm)
            if self.measured_mass > self.max_payload:
                self.trigger_fault('PAYLOAD_OVERLOAD', f'Overload detected: {self.measured_mass:.1f} kg > {self.max_payload:.1f} kg')
            elif math.hypot(self.cog_x, self.cog_y) > self.max_cog_offset:
                self.trigger_fault('PAYLOAD_OFF_CENTER', f'CoG offset {math.hypot(self.cog_x, self.cog_y)*1000:.1f} mm exceeds {self.max_cog_offset*1000:.1f} mm')
            elif self.measured_mass < 15.0:
                self.trigger_fault('NO_LOAD_DETECTED', f'Lift raised but load cell reading {self.measured_mass:.1f} kg is below minimum carrier threshold')
            else:
                self.is_latched = True
                self.set_state('LOADED', f'Load verified: {self.measured_mass:.2f} kg, CoG offset={math.hypot(self.cog_x, self.cog_y)*1000:.1f} mm')

        elif self.state == 'LOWERING':
            if (time.time() - self.lift_start_time) > self.lift_timeout_s:
                self.trigger_fault('LIFT_LIMIT_TIMEOUT', f'Actuator failed to reach lower limit within {self.lift_timeout_s}s')
            else:
                self.current_lift_z -= self.lift_speed * dt
                if self.current_lift_z <= self.target_lift_z:
                    self.current_lift_z = self.target_lift_z
                    self.is_latched = False
                    self.set_state('VERIFY_EMPTY', 'Bottom limit switch engaged. Verifying empty deck.')

        elif self.state == 'VERIFY_EMPTY':
            if self.measured_mass > 10.0:
                self.trigger_fault('LOAD_STUCK_ON_DECK', f'Deck lowered but residual mass {self.measured_mass:.1f} kg remains detected')
            else:
                self.set_state('RETREAT', 'Carrier released to floor. Backing out from under carrier.')

        elif self.state == 'RETREAT':
            # Simulate short backward motion or transition to IDLE
            self.set_state('IDLE', 'Retreat complete. Deck empty and ready.')

        # Publish Joint State for robot_state_publisher & TF
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['lift_joint']
        js.position = [float(self.current_lift_z)]
        js.velocity = [float(self.lift_speed if self.state in ['LIFTING', 'LOWERING'] else 0.0)]
        js.effort = [1000.0 if self.is_latched else 0.0]
        self.joint_state_pub.publish(js)

        # Publish Latched Telemetry Topics
        self.publish_lift_state(moving=(self.state in ['LIFTING', 'LOWERING']))
        self.publish_payload_state()

        # Publish legacy topics for backward compatibility
        status_msg = String()
        status_msg.data = self.state
        self.status_pub.publish(status_msg)

        mass_msg = Float32()
        mass_msg.data = float(self.measured_mass)
        self.mass_pub.publish(mass_msg)

        height_msg = Float32()
        height_msg.data = float(self.current_lift_z)
        self.lift_pub.publish(height_msg)

        # Synchronize Gazebo Cargo Pod Model when latched
        if self.is_latched and self.has_odom and self.set_model_cli.service_is_ready():
            req = SetModelState.Request()
            req.model_state.model_name = self.pod_model_name
            req.model_state.reference_frame = 'world'
            req.model_state.pose.position.x = self.robot_x
            req.model_state.pose.position.y = self.robot_y
            req.model_state.pose.position.z = 0.26 + self.current_lift_z

            cy = math.cos(self.robot_yaw * 0.5)
            sy = math.sin(self.robot_yaw * 0.5)
            req.model_state.pose.orientation.w = cy
            req.model_state.pose.orientation.z = sy
            req.model_state.pose.orientation.x = 0.0
            req.model_state.pose.orientation.y = 0.0

            self.set_model_cli.call_async(req)

    def publish_lift_state(self, moving: bool):
        msg = LiftState()
        msg.height_m = float(self.current_lift_z)
        msg.upper_limit = bool(self.current_lift_z >= (self.max_lift - 0.002))
        msg.lower_limit = bool(self.current_lift_z <= 0.002)
        msg.moving = bool(moving)
        self.lift_state_pub.publish(msg)

    def publish_payload_state(self):
        msg = PayloadState()
        msg.mass_kg = float(self.measured_mass)
        msg.cog_offset_x = float(self.cog_x)
        msg.cog_offset_y = float(self.cog_y)
        msg.carrier_id = str(self.pod_model_name if self.is_latched else 'NONE')
        self.payload_state_pub.publish(msg)

    def publish_footprint(self, loaded: bool):
        poly = PolygonStamped()
        poly.header.stamp = self.get_clock().now().to_msg()
        poly.header.frame_id = 'base_footprint'

        if loaded:
            # Loaded carrier envelope: 1.05m x 0.85m
            lx, ly = 0.525, 0.425
        else:
            # Unloaded AGV chassis with bumper: 0.84m x 0.64m
            lx, ly = 0.420, 0.320

        poly.polygon.points = [
            Point32(x=lx, y=ly, z=0.0),
            Point32(x=lx, y=-ly, z=0.0),
            Point32(x=-lx, y=-ly, z=0.0),
            Point32(x=-lx, y=ly, z=0.0),
        ]
        self.footprint_pub.publish(poly)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AGVCargoNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
