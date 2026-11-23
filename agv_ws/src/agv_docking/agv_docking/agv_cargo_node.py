#!/usr/bin/env python3
"""
Autonomous Warehouse AGV - Industrial Cargo Handling & Lift Supervisor Node
Controls the actuated electric lift mechanism, manages cargo latching physics in Gazebo,
and publishes state machine telemetry to the Mission Control Station.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Float32, Bool
from nav_msgs.msg import Odometry
from gazebo_msgs.srv import SetModelState, GetModelState
from gazebo_msgs.msg import ModelState

class AGVCargoNode(Node):
    def __init__(self):
        super().__init__('agv_cargo_node')

        # Lift & Cargo Physical Specifications
        self.declare_parameter('max_lift_stroke', 0.08)      # 80 mm max travel
        self.declare_parameter('lift_speed', 0.04)           # 40 mm/s (2s full travel)
        self.declare_parameter('cargo_mass_kg', 320.0)       # 320 kg standard warehouse pod
        self.declare_parameter('pod_model_name', 'cargo_pod_station_1')
        self.declare_parameter('auto_cargo_mode', True)

        self.max_lift = self.get_parameter('max_lift_stroke').value
        self.lift_speed = self.get_parameter('lift_speed').value
        self.cargo_mass = self.get_parameter('cargo_mass_kg').value
        self.pod_model_name = self.get_parameter('pod_model_name').value
        self.auto_cargo_mode = self.get_parameter('auto_cargo_mode').value
        self.auto_trigger_cooldown = 0

        # Internal State Machine
        self.state = 'EMPTY'  # 'EMPTY', 'LIFTING', 'LOADED', 'LOWERING', 'UNLOADED'
        self.target_lift_z = 0.0
        self.current_lift_z = 0.0
        self.is_latched = False

        # AGV Odometry Pose tracking
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.robot_vx = 0.0
        self.has_odom = False

        # Known Cargo Pod Initial Location (Station 1: X=4.0, Y=6.5)
        self.pod_x = 4.0
        self.pod_y = 6.5

        # Publishers
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.status_pub = self.create_publisher(String, '/agv/cargo_status', 10)
        self.mass_pub = self.create_publisher(Float32, '/agv/payload_mass', 10)
        self.lift_pub = self.create_publisher(Float32, '/agv/lift_height', 10)

        # Subscribers
        self.cmd_sub = self.create_subscription(String, '/agv/cargo_cmd', self.on_cargo_cmd, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)

        # Gazebo Service Clients for Model Manipulation
        self.set_model_cli = self.create_client(SetModelState, '/gazebo/set_model_state')

        # High-frequency control loop (30 Hz)
        self.timer = self.create_timer(1.0 / 30.0, self.update_loop)

        self.get_logger().info('AGV Industrial Cargo Handling & Lift Supervisor Node Active.')

    def on_odom(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        self.robot_vx = msg.twist.twist.linear.x
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.has_odom = True

    def on_cargo_cmd(self, msg: String):
        cmd = msg.data.strip().upper()
        self.get_logger().info(f'Received Cargo Command: {cmd}')

        if cmd in ['LOAD', 'LIFT_UP', 'RAISE']:
            if self.state in ['EMPTY', 'UNLOADED']:
                self.state = 'LIFTING'
                self.target_lift_z = self.max_lift
                self.get_logger().info('Actuating Electric Lift to 80 mm (Lifting Payload)...')
        elif cmd in ['UNLOAD', 'LIFT_DOWN', 'LOWER']:
            if self.state in ['LOADED', 'LIFTING']:
                self.state = 'LOWERING'
                self.target_lift_z = 0.0
                self.get_logger().info('Lowering Electric Lift to 0 mm (Releasing Payload)...')
        elif cmd == 'AUTO_ON':
            self.auto_cargo_mode = True
            self.get_logger().info('Autonomous Cargo Auto-Handling Mode ENABLED.')
        elif cmd == 'AUTO_OFF':
            self.auto_cargo_mode = False
            self.get_logger().info('Autonomous Cargo Auto-Handling Mode DISABLED.')

    def update_loop(self):
        dt = 1.0 / 30.0

        if self.auto_trigger_cooldown > 0:
            self.auto_trigger_cooldown -= 1

        # Fully Autonomous WMS Cargo Handling: Automatic Under-Pod Pickup & Drop
        if self.auto_cargo_mode and self.has_odom and self.auto_trigger_cooldown <= 0:
            speed = abs(self.robot_vx)
            # Auto Pickup at Station 1 (Inbound Receiving Pod 1: X=4.0, Y=6.5)
            if self.state in ['EMPTY', 'UNLOADED']:
                dist_st1 = math.hypot(self.robot_x - 4.0, self.robot_y - 6.5)
                if dist_st1 < 0.45 and speed < 0.08:
                    self.state = 'LIFTING'
                    self.target_lift_z = self.max_lift
                    self.auto_trigger_cooldown = 150  # 5 seconds cooldown
                    self.get_logger().info('🤖 [AUTONOMOUS WMS] Under Pod 1 verified at Station 1. Automatically actuating electric lift deck!')

            # Auto Drop at Station 3 (Packaging & Drop Bay: X=-4.0, Y=-6.5)
            elif self.state == 'LOADED':
                dist_st3 = math.hypot(self.robot_x - (-4.0), self.robot_y - (-6.5))
                if dist_st3 < 0.55 and speed < 0.08:
                    self.state = 'LOWERING'
                    self.target_lift_z = 0.0
                    self.auto_trigger_cooldown = 150  # 5 seconds cooldown
                    self.get_logger().info('🤖 [AUTONOMOUS WMS] Destination Drop Bay reached at Station 3. Automatically lowering lift to deposit cargo pod!')

        # Dynamic Lift Motion Interpolation
        if self.state == 'LIFTING':
            self.current_lift_z += self.lift_speed * dt
            if self.current_lift_z >= self.target_lift_z:
                self.current_lift_z = self.target_lift_z
                self.state = 'LOADED'
                self.is_latched = True
                self.get_logger().info(f'Lift Fully Raised. Payload Latched: {self.cargo_mass} kg.')

        elif self.state == 'LOWERING':
            self.current_lift_z -= self.lift_speed * dt
            if self.current_lift_z <= self.target_lift_z:
                self.current_lift_z = self.target_lift_z
                self.state = 'EMPTY'
                self.is_latched = False
                self.pod_x = self.robot_x
                self.pod_y = self.robot_y
                self.get_logger().info('Lift Fully Retracted. Payload Released to Floor.')

        # Publish Joint State for robot_state_publisher & TF
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['lift_joint']
        js.position = [float(self.current_lift_z)]
        js.velocity = [float(self.lift_speed if self.state in ['LIFTING', 'LOWERING'] else 0.0)]
        js.effort = [1000.0 if self.is_latched else 0.0]
        self.joint_state_pub.publish(js)

        # Publish Telemetry Status
        status_msg = String()
        status_msg.data = self.state
        self.status_pub.publish(status_msg)

        mass_msg = Float32()
        mass_msg.data = float(self.cargo_mass if self.state == 'LOADED' else (self.cargo_mass * (self.current_lift_z / self.max_lift)))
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

            # Match robot orientation
            cy = math.cos(self.robot_yaw * 0.5)
            sy = math.sin(self.robot_yaw * 0.5)
            req.model_state.pose.orientation.w = cy
            req.model_state.pose.orientation.z = sy
            req.model_state.pose.orientation.x = 0.0
            req.model_state.pose.orientation.y = 0.0

            self.set_model_cli.call_async(req)

def main(args=None):
    rclpy.init(args=args)
    node = AGVCargoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
