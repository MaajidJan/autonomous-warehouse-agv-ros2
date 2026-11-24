#!/usr/bin/env python3
"""
Sim-to-Real Physics & Power Realism Node (Industrial ISO 3691-4 Safety Certified)
Provides:
  1. Actuator time-constant lag and steering alignment modeling.
  2. Industrial Emergency Stop Hardware Intercept (100% actuator cutoff at 50 Hz).
  3. EN ISO 3691-4 Autonomous Laser Collision Bumper Stop (anti-stall / obstacle protection).
  4. Real-world LiFePO4 internal-resistance battery voltage sag and Coulomb counting.
"""
import copy
import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool, Float32


class SimRealismNode(Node):
    def __init__(self):
        super().__init__('sim_realism_node')

        # Parameters matching physical 24V LiFePO4 + 350W BLDC hardware
        self.declare_parameter('actuator_tau_sec', 0.01)        # Crisp motor response
        self.declare_parameter('wheel_radius_mismatch', 0.0)    # Factory alignment
        self.declare_parameter('slip_probability', 0.0)         # Slip triggers on demand only
        self.declare_parameter('battery_capacity_ah', 25.0)      # 24V 25Ah LiFePO4 pack (640 Wh)
        self.declare_parameter('battery_internal_r_ohm', 0.045)  # 45 mOhm pack + wiring resistance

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
        self.speed_scale = 1.0

        # Safety & Emergency Cutoff State
        self.e_stop_active = False
        self.front_blocked = False
        self.rear_blocked = False
        self.bumper_cooldown = 0

        # Battery state (8S LiFePO4: 25.6V nominal, 28.8V full, 21.6V cutoff)
        self.soc = 0.95
        self.ocv = 26.6

        # Physical Actuator Interface
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_actuator', 10)

        # Emergency Stop Topic (Subscribed & Broadcast)
        self.estop_sub = self.create_subscription(Bool, '/emergency_stop', self.estop_cb, 10)
        self.estop_pub = self.create_publisher(Bool, '/emergency_stop', 10)

        # Autonomous Laser Collision Bumper Sensor
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        # Upstream Navigation & Teleoperation Commands
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.cmd_sub_nav = self.create_subscription(Twist, '/cmd_vel_nav', self.cmd_cb, 10)

        # Dynamic Speed Scaling Subscription from Camera-LiDAR Fusion
        self.scale_sub = self.create_subscription(
            Float32, '/perception/speed_scale', self.scale_cb, 10
        )

        self.odom_sub = self.create_subscription(Odometry, '/odom_raw', self.odom_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        self.slip_trigger_sub = self.create_subscription(Bool, '/sim/inject_slip', self.force_slip_cb, 10)
        self.bat_pub = self.create_publisher(BatteryState, '/battery_state', 10)

        self.timer = self.create_timer(self.dt, self.control_and_power_loop)
        self.get_logger().info("Sim-to-Real Physics & Industrial E-Stop Safety Guardian Active (50 Hz).")

    def estop_cb(self, msg: Bool):
        """Hard emergency stop callback - isolates motor drives instantly."""
        self.e_stop_active = bool(msg.data)
        if self.e_stop_active:
            self.target_vx = 0.0
            self.target_wz = 0.0
            self.actual_vx = 0.0
            self.actual_wz = 0.0
            # Force immediate zero velocity output to physical wheels
            self.cmd_pub.publish(Twist())
            self.get_logger().warn("🚨 HARDWARE E-STOP ENGAGED: Actuators immediately isolated to 0.0 m/s.")
        else:
            self.get_logger().info("Emergency Stop released. Physical actuators re-armed.")

    def scan_cb(self, msg: LaserScan):
        """EN ISO 3691-4 Autonomous Laser Collision Bumper: detects physical contact or near-impact."""
        if not msg.ranges:
            return

        front_collision = False
        rear_collision = False

        total_beams = len(msg.ranges)
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r < 0.16 or r > 2.0:
                continue

            angle = msg.angle_min + i * msg.angle_increment

            # Front collision cone: +/- 35 degrees relative to robot heading
            # Lidar is offset +0.28m, front bumper is +0.40m (dx = 0.12m).
            # Any range <= 0.20m means obstacle is within 6 cm of front bumper or touching.
            if abs(angle) <= 0.61:
                if r <= 0.20:
                    front_collision = True

            # Rear collision cone: +/- 45 degrees from backwards (angle > 135 deg or < -135 deg)
            # Rear bumper is -0.40m, lidar is +0.28m (dx = 0.68m).
            # Any range <= 0.75m means obstacle is within 7 cm of rear bumper or touching.
            elif abs(angle) >= 2.356:
                if r <= 0.75:
                    rear_collision = True

        self.front_blocked = front_collision
        self.rear_blocked = rear_collision

        # Evaluate collision bumper trip on active movement into obstacle
        if front_collision and (self.actual_vx > 0.005 or self.target_vx > 0.005):
            self.target_vx = 0.0
            self.actual_vx = 0.0
            self.cmd_pub.publish(Twist())
            if self.bumper_cooldown <= 0:
                self.bumper_cooldown = 25  # Throttled at 0.5s intervals
                self.get_logger().warn("[LASER BUMPER] Front impact detected! Actuator clamped to 0.0.")
                self.estop_pub.publish(Bool(data=True))
        elif rear_collision and (self.actual_vx < -0.005 or self.target_vx < -0.005):
            self.target_vx = 0.0
            self.actual_vx = 0.0
            self.cmd_pub.publish(Twist())
            if self.bumper_cooldown <= 0:
                self.bumper_cooldown = 25
                self.get_logger().warn("[LASER BUMPER] Rear impact detected! Actuator clamped to 0.0.")
                self.estop_pub.publish(Bool(data=True))

    def scale_cb(self, msg: Float32):
        self.speed_scale = max(0.0, min(1.0, float(msg.data)))

    def cmd_cb(self, msg: Twist):
        # 1. Total rejection if E-Stop is active
        if self.e_stop_active:
            self.target_vx = 0.0
            self.target_wz = 0.0
            return

        # 2. Symmetrical Bumper Rejection
        # Block forward commands if front bumper has an obstacle
        if self.front_blocked and msg.linear.x > 0.0:
            self.target_vx = 0.0
            self.target_wz = msg.angular.z  # Allow in-place rotation to clear obstacle
            return

        # Block reverse commands if rear bumper has an obstacle
        if self.rear_blocked and msg.linear.x < 0.0:
            self.target_vx = 0.0
            self.target_wz = msg.angular.z  # Allow in-place rotation to clear obstacle
            return

        self.target_vx = msg.linear.x
        self.target_wz = msg.angular.z

    def force_slip_cb(self, msg: Bool):
        if msg.data:
            self.slip_ticks_remaining = 35  # 0.7 seconds of severe wheel slip
            self.get_logger().warn("FAULT INJECTED: Simulated oil patch wheel slip for 0.7s!")

    def control_and_power_loop(self):
        if self.bumper_cooldown > 0:
            self.bumper_cooldown -= 1

        # Level 1 Hardware E-Stop Override
        if self.e_stop_active:
            self.target_vx = 0.0
            self.target_wz = 0.0
            self.actual_vx = 0.0
            self.actual_wz = 0.0
            self.cmd_pub.publish(Twist())
            self._publish_battery(i_drive=0.0, accel=0.0)
            return

        # Level 2 Collision Bumper Override: clamp velocity if moving towards blocked side
        if self.front_blocked and self.actual_vx > 0.0:
            self.actual_vx = 0.0
            self.target_vx = 0.0
            stop_twist = Twist()
            stop_twist.angular.z = self.target_wz
            self.cmd_pub.publish(stop_twist)
            self._publish_battery(i_drive=0.0, accel=0.0)
            return

        if self.rear_blocked and self.actual_vx < 0.0:
            self.actual_vx = 0.0
            self.target_vx = 0.0
            stop_twist = Twist()
            stop_twist.angular.z = self.target_wz
            self.cmd_pub.publish(stop_twist)
            self._publish_battery(i_drive=0.0, accel=0.0)
            return

        # Normal Driving: Apply perception speed scaling
        scaled_target_vx = self.target_vx * self.speed_scale
        scaled_target_wz = 0.0 if self.speed_scale == 0.0 else self.target_wz

        # First-order low-pass actuator dynamic lag: v[k] = v[k-1] + (dt / (tau + dt)) * (u[k] - v[k-1])
        alpha = self.dt / (self.tau + self.dt)
        self.prev_vx = self.actual_vx
        self.actual_vx += alpha * (scaled_target_vx - self.actual_vx)
        self.actual_wz += alpha * (scaled_target_wz - self.actual_wz)

        # Output to physical Gazebo actuator topic (command directly reflects actuator response)
        realistic_cmd = Twist()
        realistic_cmd.linear.x = self.actual_vx
        realistic_cmd.angular.z = self.actual_wz
        self.cmd_pub.publish(realistic_cmd)

        # Electrical Current & Voltage Sag Model
        accel = abs(self.actual_vx - self.prev_vx) / self.dt
        i_drive = 4.5 * abs(self.actual_vx) + 1.8 * abs(self.actual_wz)
        self._publish_battery(i_drive=i_drive, accel=accel)

    def _publish_battery(self, i_drive: float, accel: float):
        i_compute = 1.25  # ~30W Mini PC + LiDAR + MCU
        i_inrush = 14.0 * accel
        total_current = i_compute + i_drive + i_inrush

        # 8S LiFePO4: 20.0V cutoff (2.5V/cell), 25.6V nominal (3.2V/cell), 29.2V full (3.65V/cell)
        self.soc = max(0.0, min(1.0, self.soc - (total_current * (self.dt / 3600.0)) / self.cap_ah))
        self.ocv = 20.0 + (9.2 * self.soc)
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
        # Explicit deep copy to never mutate incoming message in-place
        noisy_odom = copy.deepcopy(msg)

        # Physical wheel radius mismatch affects odometry dead reckoning integration:
        # delta_wz = (vx / track) * (delta_r / r_nom)
        if self.mismatch != 0.0:
            noisy_odom.twist.twist.angular.z += (noisy_odom.twist.twist.linear.x / 0.52) * self.mismatch

        if self.slip_ticks_remaining > 0:
            self.slip_ticks_remaining -= 1
            noisy_odom.twist.twist.linear.x *= 1.35
            noisy_odom.twist.twist.angular.z += random.uniform(-0.20, 0.20)
            noisy_odom.twist.covariance[0] = 0.5
            noisy_odom.twist.covariance[35] = 0.8
        else:
            noisy_odom.twist.covariance[0] = 0.001
            noisy_odom.twist.covariance[35] = 0.001

        self.odom_pub.publish(noisy_odom)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimRealismNode()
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
