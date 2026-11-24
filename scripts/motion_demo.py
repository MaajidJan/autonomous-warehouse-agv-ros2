#!/usr/bin/env python3
"""
Assignment #02 Task 2 Motion Demonstration Script
Commands differential-drive AGV: Forward (3s) -> Turn (3s) -> Stop
Captures and logs real odometry coordinates from /odom
"""
import sys
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

class MotionDemoNode(Node):
    def __init__(self):
        super().__init__('assignment2_motion_demo')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.latest_odom = None

    def odom_cb(self, msg: Odometry):
        self.latest_odom = msg

    def wait_for_odom(self, timeout_sec=5.0):
        start = time.time()
        while time.time() - start < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_odom is not None:
                return True
        return False

    def print_pose(self, label: str):
        if self.latest_odom:
            pos = self.latest_odom.pose.pose.position
            ori = self.latest_odom.pose.pose.orientation
            print(f"[{label}] Timestamp: {self.latest_odom.header.stamp.sec}.{self.latest_odom.header.stamp.nanosec:09d}")
            print(f"  Position:    x = {pos.x:.4f} m, y = {pos.y:.4f} m, z = {pos.z:.4f} m")
            print(f"  Orientation: qx = {ori.x:.4f}, qy = {ori.y:.4f}, qz = {ori.z:.4f}, qw = {ori.w:.4f}")
        else:
            print(f"[{label}] No odometry received.")

    def run_command(self, vx: float, wz: float, duration_sec: float):
        cmd = Twist()
        cmd.linear.x = vx
        cmd.angular.z = wz
        start = time.time()
        while time.time() - start < duration_sec:
            self.cmd_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

def main():
    rclpy.init()
    node = MotionDemoNode()

    print("===================================================================")
    print("  Assignment #02 Motion Demonstration via /cmd_vel")
    print("===================================================================")

    if not node.wait_for_odom(5.0):
        print("ERROR: Timeout waiting for /odom topic.")
        sys.exit(1)

    node.print_pose("1. INITIAL BASELINE POSE")

    print("\n[Executing] Driving FORWARD: vx = 0.30 m/s for 3.0 seconds...")
    node.run_command(vx=0.30, wz=0.0, duration_sec=3.0)
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.05)
    node.print_pose("2. FORWARD POSE")

    print("\n[Executing] Executing TURN: wz = 0.50 rad/s for 3.0 seconds...")
    node.run_command(vx=0.0, wz=0.50, duration_sec=3.0)
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.05)
    node.print_pose("3. TURNED POSE")

    print("\n[Executing] STOP command: zero velocities...")
    node.run_command(vx=0.0, wz=0.0, duration_sec=1.0)
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.05)
    node.print_pose("4. FINAL STATIONARY POSE")

    print("\n===================================================================")
    print("  Motion Demonstration Completed Successfully. AGV Safely Stopped.")
    print("===================================================================")

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    main()
