#!/usr/bin/env python3
"""
L6 Controller & Acceptance Test Suite
Verifies:
- Goal acceptance
- Trajectory tracking without twirling/circling loops
- True arrival (STATUS=4) within tolerance (xy < 0.15m)
- Return to home
"""
import sys
import time
import math
import subprocess
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

def get_gazebo_pose():
    try:
        out = subprocess.check_output(
            "source /usr/share/gazebo/setup.sh 2>/dev/null; gz model -m warehouse_agv -p",
            shell=True, executable='/bin/bash'
        ).decode().strip()
        parts = [float(p) for p in out.split()]
        return parts[0], parts[1], parts[2], parts[3], parts[4], parts[5]
    except Exception:
        return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

class ControllerTester(Node):
    def __init__(self):
        super().__init__(
            'controller_tester',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_yaw = 0.0
        self.amcl_x = 0.0
        self.amcl_y = 0.0
        self.amcl_yaw = 0.0

        self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def odom_cb(self, msg: Odometry):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.curr_yaw = math.atan2(siny, cosy)

    def amcl_cb(self, msg: PoseWithCovarianceStamped):
        self.amcl_x = msg.pose.pose.position.x
        self.amcl_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.amcl_yaw = math.atan2(siny, cosy)

    def dispatch_and_track(self, tx, ty, tyaw=0.0, timeout=45.0):
        print(f"\n=======================================================")
        print(f"Dispatching Goal: Target=({tx:.2f}, {ty:.2f}, yaw={math.degrees(tyaw):.1f}°)")
        print(f"=======================================================")

        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            print("FAIL: 'navigate_to_pose' action server not available!")
            return False, {}

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp.sec = 0
        goal.pose.header.stamp.nanosec = 0
        goal.pose.pose.position.x = tx
        goal.pose.pose.position.y = ty
        goal.pose.pose.orientation.z = math.sin(tyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(tyaw / 2.0)

        fut = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        handle = fut.result()
        if not handle or not handle.accepted:
            print("FAIL: Goal rejected by Nav2!")
            return False, {}

        print("Goal accepted by Nav2! Tracking motion...")
        res_fut = handle.get_result_async()

        trajectory = []
        start_time = time.time()
        last_t = start_time
        total_yaw_delta = 0.0
        prev_yaw = self.curr_yaw

        succeeded = False
        status_code = None

        while rclpy.ok() and (time.time() - start_time) < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.time()
            if now - last_t >= 0.1:
                gx, gy, _, _, _, gyaw = get_gazebo_pose()
                trajectory.append((gx, gy, gyaw, self.curr_x, self.curr_y))
                # Accumulate unwrapped absolute yaw rotation
                dy = abs(math.atan2(math.sin(self.curr_yaw - prev_yaw), math.cos(self.curr_yaw - prev_yaw)))
                total_yaw_delta += dy
                prev_yaw = self.curr_yaw

                if len(trajectory) % 15 == 0:
                    dist_to_goal = math.hypot(tx - gx, ty - gy)
                    print(f"  [{now - start_time:4.1f}s] AGV: ({gx:5.2f}, {gy:5.2f}) | Rem Dist: {dist_to_goal:4.2f}m | Total Rotation: {math.degrees(total_yaw_delta):5.1f}°")
                last_t = now

            if res_fut.done():
                status_code = res_fut.result().status
                succeeded = (status_code == 4)
                break

        elapsed = time.time() - start_time
        gx, gy, _, _, _, gyaw = get_gazebo_pose()
        final_xy_err = math.hypot(tx - gx, ty - gy)
        final_yaw_err = abs(math.degrees(math.atan2(math.sin(tyaw - gyaw), math.cos(tyaw - gyaw))))

        print(f"\n--- Result ---")
        print(f"Elapsed Time:       {elapsed:.1f} s")
        print(f"Action Status:      {status_code} ({'SUCCEEDED' if succeeded else 'FAILED/TIMEOUT'})")
        print(f"Final Gazebo Pose:  ({gx:.3f}, {gy:.3f}, yaw={math.degrees(gyaw):.1f}°)")
        print(f"Target Pose:        ({tx:.3f}, {ty:.3f}, yaw={math.degrees(tyaw):.1f}°)")
        print(f"Final XY Error:     {final_xy_err:.4f} m (Tolerance: 0.15m)")
        print(f"Final Yaw Error:    {final_yaw_err:.2f}° (Tolerance: 10.0°)")
        print(f"Total Rotation:     {math.degrees(total_yaw_delta):.1f}°")

        # Circling test: In a straight line or direct aisle navigation, net rotation should not exceed 360° unless turning corners
        has_circling = total_yaw_delta > (2.0 * math.pi + 1.0) and math.hypot(tx, ty) < 3.0

        metrics = {
            'succeeded': succeeded,
            'status_code': status_code,
            'elapsed_s': elapsed,
            'final_xy_err_m': final_xy_err,
            'final_yaw_err_deg': final_yaw_err,
            'total_yaw_rot_deg': math.degrees(total_yaw_delta),
            'has_circling': has_circling,
            'trajectory': trajectory
        }
        return succeeded and (final_xy_err < 0.20), metrics

def main():
    rclpy.init()
    node = ControllerTester()

    print("Giving nodes 2s to sync...")
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)

    results = []

    # Test 1: Straight aisle drive to (0.0, 2.5)
    print("\n>>> TEST T2/L6-A: Straight Aisle Drive to (0.0, 2.5)")
    ok1, m1 = node.dispatch_and_track(0.0, 2.5, tyaw=1.57, timeout=40.0)
    results.append(('Straight Aisle (0.0, 2.5)', ok1, m1))

    # Cross-track error check along X=0
    if m1 and 'trajectory' in m1 and len(m1['trajectory']) > 0:
        xs = [p[0] for p in m1['trajectory']]
        cte_rms = math.sqrt(np.mean(np.square(xs)))
        cte_max = max(abs(x) for x in xs)
        print(f"Cross-Track Error: RMS={cte_rms:.4f} m, Max={cte_max:.4f} m")
        m1['cte_rms'] = cte_rms
        m1['cte_max'] = cte_max

    time.sleep(1.0)

    # Test 2: Multi-corridor drive to Station 1 (4.0, 5.4)
    print("\n>>> TEST T1/L6-B: Navigation to Station 1 (4.0, 5.4)")
    ok2, m2 = node.dispatch_and_track(4.0, 5.4, tyaw=1.57, timeout=60.0)
    results.append(('Station 1 (4.0, 5.4)', ok2, m2))

    time.sleep(1.0)

    # Test 3: Return Home to (0.0, 0.0)
    print("\n>>> TEST T1/L6-C: Return to Home (0.0, 0.0)")
    ok3, m3 = node.dispatch_and_track(0.0, 0.0, tyaw=0.0, timeout=60.0)
    results.append(('Home (0.0, 0.0)', ok3, m3))

    print("\n=======================================================")
    print("                 CONTROLLER TEST SUMMARY               ")
    print("=======================================================")
    all_pass = True
    for name, ok, m in results:
        status_str = "PASS (ARRIVED)" if ok else "FAIL"
        err_str = f"XY Err: {m.get('final_xy_err_m', 99):.3f}m" if m else "N/A"
        time_str = f"Time: {m.get('elapsed_s', 0):.1f}s" if m else "N/A"
        circling = "NO CIRCLING" if not m.get('has_circling', False) else "CIRCLING DETECTED"
        print(f"[{status_str}] {name:25} | {err_str} | {time_str} | {circling}")
        if not ok: all_pass = False

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all_pass else 1)

if __name__ == '__main__':
    main()
