#!/usr/bin/env python3
"""
Clean L4 and L5 Verification from Spawn (0, 0, 0)
"""
import time
import math
import subprocess
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Odometry

def get_gazebo_pose():
    try:
        out = subprocess.check_output(
            "source /usr/share/gazebo/setup.sh 2>/dev/null; gz model -m warehouse_agv -p",
            shell=True, executable='/bin/bash'
        ).decode().strip()
        parts = [float(p) for p in out.split()]
        return parts[0], parts[1], parts[2], parts[3], parts[4], parts[5]
    except Exception as e:
        return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

class CleanL4L5(Node):
    def __init__(self):
        super().__init__('clean_l4_l5')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.planner_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

        self.amcl_x = 0.0
        self.amcl_y = 0.0
        self.amcl_yaw = 0.0
        self.has_amcl = False

        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)

    def amcl_cb(self, msg: PoseWithCovarianceStamped):
        self.amcl_x = msg.pose.pose.position.x
        self.amcl_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.amcl_yaw = math.atan2(siny, cosy)
        self.has_amcl = True

    def stop(self):
        t = Twist()
        for _ in range(5):
            self.cmd_pub.publish(t)
            rclpy.spin_once(self, timeout_sec=0.05)

def main():
    rclpy.init()
    node = CleanL4L5()

    print("Checking initial Gazebo spawn pose...")
    gx0, gy0, _, _, _, gyaw0 = get_gazebo_pose()
    print(f"Spawn Gazebo Pose: X={gx0:.4f}, Y={gy0:.4f}, Yaw={math.degrees(gyaw0):.2f}°")

    # Seed AMCL with stamp=0 (latest available transform in TF)
    print("Seeding AMCL initial pose with stamp=0 (no future extrapolation)...")
    init_msg = PoseWithCovarianceStamped()
    init_msg.header.frame_id = 'map'
    init_msg.header.stamp.sec = 0
    init_msg.header.stamp.nanosec = 0
    init_msg.pose.pose.position.x = gx0
    init_msg.pose.pose.position.y = gy0
    init_msg.pose.pose.position.z = 0.0
    init_msg.pose.pose.orientation.w = 1.0
    init_msg.pose.covariance[0] = 0.05
    init_msg.pose.covariance[7] = 0.05
    init_msg.pose.covariance[35] = 0.05

    for _ in range(10):
        node.init_pose_pub.publish(init_msg)
        rclpy.spin_once(node, timeout_sec=0.1)

    time.sleep(1.0)
    for _ in range(10): rclpy.spin_once(node, timeout_sec=0.1)

    # --- L5 Test First from Spawn (0, 0) ---
    print("\n--- [L5 PLANNER TEST FROM SPAWN (0, 0)] ---")
    if not node.planner_client.wait_for_server(timeout_sec=5.0):
        print("FAIL: ComputePathToPose action server unavailable")
    else:
        for name, tx, ty, tyaw in [("Station 1 (4.0, 5.4)", 4.0, 5.4, 1.57), ("Station 3 (-4.0, -5.4)", -4.0, -5.4, -1.57)]:
            goal = ComputePathToPose.Goal()
            goal.goal = PoseStamped()
            goal.goal.header.frame_id = 'map'
            goal.goal.header.stamp.sec = 0
            goal.goal.header.stamp.nanosec = 0
            goal.goal.pose.position.x = tx
            goal.goal.pose.position.y = ty
            goal.goal.pose.orientation.z = math.sin(tyaw / 2.0)
            goal.goal.pose.orientation.w = math.cos(tyaw / 2.0)

            fut = node.planner_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
            h = fut.result()
            if h and h.accepted:
                rf = h.get_result_async()
                rclpy.spin_until_future_complete(node, rf, timeout_sec=5.0)
                res = rf.result()
                poses = res.result.path.poses if res else []
                if len(poses) > 0:
                    print(f"PASS: Path to {name} computed with {len(poses)} waypoints! Start=({poses[0].pose.position.x:.2f}, {poses[0].pose.position.y:.2f}), End=({poses[-1].pose.position.x:.2f}, {poses[-1].pose.position.y:.2f})")
                else:
                    print(f"FAIL: Plan to {name} returned empty path (status={res.status if res else 'None'})")
            else:
                print(f"FAIL: Plan to {name} rejected by planner_server")

    # --- L4 Test: Drive Square Loop from Spawn (0, 0) ---
    print("\n--- [L4 LOCALIZATION TEST: SQUARE LOOP IN AISLE] ---")
    side = 2.0
    speed = 0.25
    ang = 0.3
    d_time = side / speed
    t_time = (math.pi / 2.0) / ang

    for s in range(4):
        print(f"Side {s+1}/4: driving forward {side} m...")
        t0 = time.time()
        c = Twist()
        c.linear.x = speed
        while (time.time() - t0) < d_time:
            node.cmd_pub.publish(c)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.stop()
        time.sleep(0.5)

        print(f"Side {s+1}/4: turning +90 deg...")
        t0 = time.time()
        c = Twist()
        c.angular.z = ang
        while (time.time() - t0) < t_time:
            node.cmd_pub.publish(c)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.stop()
        time.sleep(0.5)

    for _ in range(25): rclpy.spin_once(node, timeout_sec=0.1)

    gx, gy, _, _, _, gyaw = get_gazebo_pose()
    print(f"End Ground Truth Pose: X={gx:.4f}, Y={gy:.4f}, Yaw={math.degrees(gyaw):.2f}°")
    print(f"End AMCL Pose:         X={node.amcl_x:.4f}, Y={node.amcl_y:.4f}, Yaw={math.degrees(node.amcl_yaw):.2f}°")

    pos_err = math.hypot(gx - node.amcl_x, gy - node.amcl_y)
    yaw_err = abs(math.degrees(math.atan2(math.sin(gyaw - node.amcl_yaw), math.cos(gyaw - node.amcl_yaw))))
    print(f"Position Error: {pos_err:.4f} m | Yaw Error: {yaw_err:.2f}°")

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
