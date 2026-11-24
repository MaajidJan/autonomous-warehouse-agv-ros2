#!/usr/bin/env python3
"""
Nav2 Regression Test Suite
Sends 5 goals to loading_zone (4.0, 6.5) and delivery_zone (-4.0, -6.5).
Logs success/failure, duration, RTF, and Nav2 progress errors.
Writes raw results to reports/evidence/v_nav_regression.txt.
"""

import os
import sys
import time
import math
import subprocess

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

class NavRegressionTester(Node):
    def __init__(self):
        super().__init__('nav_regression_tester')
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
    def wait_for_server(self, timeout_sec=30.0):
        self.get_logger().info("Waiting for 'navigate_to_pose' action server...")
        return self._action_client.wait_for_server(timeout_sec=timeout_sec)
        
    def send_goal(self, x, y, yaw=0.0, timeout_sec=90.0):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0
        
        # Quaternion from yaw
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        
        self.get_logger().info(f"Dispatching goal to ({x:.2f}, {y:.2f}, yaw={math.degrees(yaw):.1f}°)...")
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected by Nav2 server!")
            return False, 0.0, "REJECTED"
            
        t0 = time.time()
        get_result_future = goal_handle.get_result_async()
        
        while not get_result_future.done():
            rclpy.spin_once(self, timeout_sec=0.2)
            if time.time() - t0 > timeout_sec:
                self.get_logger().warn(f"Goal timed out after {timeout_sec}s! Cancelling...")
                goal_handle.cancel_goal_async()
                return False, time.time() - t0, "TIMEOUT"
                
        duration = time.time() - t0
        status = get_result_future.result().status
        status_str = "SUCCEEDED" if status == GoalStatus.STATUS_SUCCEEDED else f"FAILED_STATUS_{status}"
        return (status == GoalStatus.STATUS_SUCCEEDED), duration, status_str

def get_gz_rtf():
    try:
        out = subprocess.check_output(["gz", "stats", "-p"], stderr=subprocess.DEVNULL, timeout=2).decode()
        for line in out.splitlines():
            if "factor" in line.lower() or "rtf" in line.lower():
                return line.strip()
        return "RTF available"
    except Exception:
        return "N/A"

def main():
    rclpy.init()
    tester = NavRegressionTester()
    
    evidence_dir = "/home/agv/AGV/reports/evidence"
    os.makedirs(evidence_dir, exist_ok=True)
    out_file = os.path.join(evidence_dir, "v_nav_regression.txt")
    
    log_lines = [
        "=" * 80,
        "   AUTONOMOUS WAREHOUSE AGV - NAV2 REGRESSION TEST SUITE (5 GOALS)             ",
        "=" * 80,
        f"Execution Time: {time.strftime('%Y-%m-%d %H:%M:%S')}",
        "Target Stations:",
        "  - Station 1: Loading Zone   (X =  4.0, Y =  6.5)",
        "  - Station 2: Delivery Zone  (X = -4.0, Y = -6.5)",
        "=" * 80,
        ""
    ]
    
    if not tester.wait_for_server(timeout_sec=45.0):
        log_lines.append("[FATAL] Nav2 action server 'navigate_to_pose' did not become available!")
        with open(out_file, "w") as f:
            f.write("\n".join(log_lines) + "\n")
        tester.destroy_node()
        rclpy.shutdown()
        sys.exit(1)
        
    goals = [
        ("Goal 1: loading_zone",  4.0,  6.5, 0.0),
        ("Goal 2: delivery_zone", -4.0, -6.5, math.pi),
        ("Goal 3: loading_zone",  4.0,  6.5, 0.0),
        ("Goal 4: delivery_zone", -4.0, -6.5, math.pi),
        ("Goal 5: loading_zone",  4.0,  6.5, 0.0),
    ]
    
    results = []
    for idx, (name, x, y, yaw) in enumerate(goals, 1):
        rtf_before = get_gz_rtf()
        success, duration, status = tester.send_goal(x, y, yaw, timeout_sec=90.0)
        res_str = f"[{time.strftime('%H:%M:%S')}] {name:<25} -> {status:<12} | Time: {duration:5.1f}s | RTF: {rtf_before}"
        print(res_str)
        log_lines.append(res_str)
        results.append((name, success, duration, status))
        time.sleep(2.0)
        
    success_count = sum(1 for r in results if r[1])
    log_lines.extend([
        "",
        "-" * 80,
        f"SUMMARY: {success_count} / {len(goals)} goals succeeded ({success_count/len(goals)*100.0:.1f}%)",
        "-" * 80,
        "=" * 80
    ])
    
    with open(out_file, "w") as f:
        f.write("\n".join(log_lines) + "\n")
        
    print(f"\nResults successfully written to {out_file}")
    
    tester.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    main()
