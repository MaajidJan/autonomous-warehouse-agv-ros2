#!/usr/bin/env python3
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

class NavTester(Node):
    def __init__(self):
        super().__init__('nav_tester')
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.odom_sub = self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def odom_cb(self, msg: Odometry):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y

def main():
    rclpy.init()
    tester = NavTester()

    target_x = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
    target_y = float(sys.argv[2]) if len(sys.argv) > 2 else 2.5

    print(f"Waiting for 'navigate_to_pose' action server...")
    if not tester.client.wait_for_server(timeout_sec=10.0):
        print("FAIL: Action server not available")
        return

    print("SUCCESS: Action server connected!")

    # Spin briefly to acquire current odom
    for _ in range(10):
        rclpy.spin_once(tester, timeout_sec=0.1)

    print(f"Initial AGV Pose: X={tester.curr_x:.3f}, Y={tester.curr_y:.3f}")

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = tester.get_clock().now().to_msg()
    goal.pose.pose.position.x = target_x
    goal.pose.pose.position.y = target_y
    goal.pose.pose.orientation.w = 1.0

    print(f"Dispatching autonomous goal to (X={target_x:.2f}, Y={target_y:.2f})...")
    future = tester.client.send_goal_async(goal)
    rclpy.spin_until_future_complete(tester, future, timeout_sec=10.0)
    goal_handle = future.result()

    if not goal_handle or not goal_handle.accepted:
        print("FAIL: Goal rejected by Nav2 Planner!")
        return

    print("SUCCESS: Goal accepted by Nav2 Planner! Autonomous driving active.")
    res_future = goal_handle.get_result_async()

    # Track progress for up to 35 seconds
    start_t = time.time()
    last_print = 0.0
    while rclpy.ok() and (time.time() - start_t) < 35.0:
        rclpy.spin_once(tester, timeout_sec=0.2)
        if time.time() - last_print > 1.0:
            print(f"[{time.time()-start_t:.1f}s] AGV Pose: X={tester.curr_x:.3f}, Y={tester.curr_y:.3f}")
            last_print = time.time()
        if res_future.done():
            status = res_future.result().status
            print(f"SUCCESS: Navigation finished! Result status code: {status} (4=SUCCEEDED)")
            print(f"Final AGV Pose: X={tester.curr_x:.3f}, Y={tester.curr_y:.3f}")
            break

    tester.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
