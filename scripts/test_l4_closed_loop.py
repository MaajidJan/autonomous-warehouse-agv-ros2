#!/usr/bin/env python3
"""
Step 1: L4 Localization Alignment & Closed Square Loop Test
Drives a 2m x 2m closed square in the warehouse aisle:
Start (0,0) -> Corner 1 (2.0, 0.0) -> Corner 2 (2.0, 2.0) -> Corner 3 (0.0, 2.0) -> Corner 4 (0.0, 0.0)

Measures AMCL estimated pose vs Gazebo Ground Truth from /gazebo/model_states at all 4 corners and the end.
Fixed Thresholds:
- Position Error <= 0.15 m
- Yaw Error <= 5.0 deg
"""
import time
import math
import sys
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from gazebo_msgs.msg import ModelStates

class L4ClosedLoopTester(Node):
    def __init__(self):
        super().__init__(
            'l4_closed_loop_tester',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )
        self.gt_x = 0.0
        self.gt_y = 0.0
        self.gt_yaw = 0.0
        self.has_gt = False

        self.amcl_x = 0.0
        self.amcl_y = 0.0
        self.amcl_yaw = 0.0
        self.has_amcl = False

        self.create_subscription(ModelStates, '/gazebo/model_states', self.gt_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def gt_cb(self, msg: ModelStates):
        if 'warehouse_agv' in msg.name:
            idx = msg.name.index('warehouse_agv')
            pos = msg.pose[idx].position
            q = msg.pose[idx].orientation
            self.gt_x = pos.x
            self.gt_y = pos.y
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self.gt_yaw = math.atan2(siny, cosy)
            self.has_gt = True

    def amcl_cb(self, msg: PoseWithCovarianceStamped):
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.amcl_x = pos.x
        self.amcl_y = pos.y
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.amcl_yaw = math.atan2(siny, cosy)
        self.has_amcl = True

    def drive_to(self, tx, ty, tyaw, timeout=40.0):
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            print("FAIL: Nav2 action server not available!")
            return False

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
            print(f"FAIL: Goal ({tx:.2f}, {ty:.2f}) rejected by Nav2!")
            return False

        rf = handle.get_result_async()
        t0 = time.time()
        while rclpy.ok() and (time.time() - t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if rf.done():
                break

        # Settle
        time.sleep(1.0)
        for _ in range(10): rclpy.spin_once(self, timeout_sec=0.05)
        return rf.done() and (rf.result().status == 4)

def main():
    rclpy.init()
    tester = L4ClosedLoopTester()

    print("Waiting for /gazebo/model_states and /amcl_pose...")
    t0 = time.time()
    while rclpy.ok() and (not tester.has_gt or not tester.has_amcl) and (time.time() - t0 < 10.0):
        rclpy.spin_once(tester, timeout_sec=0.1)

    if not tester.has_gt:
        print("WARN: /gazebo/model_states not received yet!")
    if not tester.has_amcl:
        print("WARN: /amcl_pose not received yet!")

    # 4 corners of the 2m x 2m square loop
    # Start: (0, 0)
    corners = [
        ("Corner 1", 2.0, 0.0, 0.0),
        ("Corner 2", 2.0, 2.0, 1.57),
        ("Corner 3", 0.0, 2.0, 3.14),
        ("Corner 4 (End)", 0.0, 0.0, 0.0)
    ]

    results = []
    print("\nStarting Closed-Loop 2m x 2m Square in Aisle...")

    for name, tx, ty, tyaw in corners:
        print(f"\nNavigating to {name} at ({tx:.2f}, {ty:.2f}, yaw={math.degrees(tyaw):.1f}°)...")
        nav_ok = tester.drive_to(tx, ty, tyaw, timeout=35.0)

        for _ in range(10): rclpy.spin_once(tester, timeout_sec=0.05)

        gx, gy, gyaw = tester.gt_x, tester.gt_y, tester.gt_yaw
        ax, ay, ayaw = tester.amcl_x, tester.amcl_y, tester.amcl_yaw

        pos_err = math.hypot(gx - ax, gy - ay)
        yaw_err = abs(math.degrees(math.atan2(math.sin(gyaw - ayaw), math.cos(gyaw - ayaw))))

        pass_pos = pos_err <= 0.15
        pass_yaw = yaw_err <= 5.0
        corner_pass = nav_ok and pass_pos and pass_yaw

        print(f"  Result for {name}:")
        print(f"    Nav Succeeded: {'YES' if nav_ok else 'NO'}")
        print(f"    Gazebo Ground Truth: ({gx:.4f}, {gy:.4f}, yaw={math.degrees(gyaw):.2f}°)")
        print(f"    AMCL Estimate:       ({ax:.4f}, {ay:.4f}, yaw={math.degrees(ayaw):.2f}°)")
        print(f"    Position Error:      {pos_err:.4f} m (Threshold <= 0.15 m) -> {'PASS' if pass_pos else 'FAIL'}")
        print(f"    Yaw Error:           {yaw_err:.2f}° (Threshold <= 5.0°) -> {'PASS' if pass_yaw else 'FAIL'}")
        print(f"    Corner Status:       {'PASS' if corner_pass else 'FAIL'}")

        results.append({
            'name': name,
            'target': (tx, ty, tyaw),
            'gt': (gx, gy, gyaw),
            'amcl': (ax, ay, ayaw),
            'pos_err': pos_err,
            'yaw_err': yaw_err,
            'nav_ok': nav_ok,
            'pass': corner_pass
        })

    print("\n" + "="*70)
    print("           L4 CLOSED SQUARE LOOP VERIFICATION SUMMARY          ")
    print("="*70)
    all_corners_pass = True
    for r in results:
        status_str = "PASS" if r['pass'] else "FAIL"
        print(f"[{status_str:4}] {r['name']:15} | Pos Err: {r['pos_err']:.4f} m | Yaw Err: {r['yaw_err']:.2f}°")
        if not r['pass']:
            all_corners_pass = False

    print("="*70)
    overall_status = "PASS (VERIFIED-LIVE)" if all_corners_pass else "FAIL"
    print(f"OVERALL L4 STATUS: {overall_status}")
    print("="*70)

    # Save raw evidence
    with open('/home/agv/AGV/reports/evidence/l4_alignment_evidence.txt', 'w') as f:
        f.write("# Step 1: L4 Localization Alignment Evidence\n")
        f.write(f"Date: {time.strftime('%Y-%m-%d %H:%M:%S')}\n\n")
        f.write(f"Overall Status: {overall_status}\n\n")
        f.write("| Corner | Target (X, Y, Yaw) | GT (X, Y, Yaw) | AMCL (X, Y, Yaw) | Pos Error | Yaw Error | Status |\n")
        f.write("|---|---|---|---|---|---|---|\n")
        for r in results:
            st = "PASS" if r['pass'] else "FAIL"
            f.write(f"| {r['name']} | ({r['target'][0]:.2f}, {r['target'][1]:.2f}) | ({r['gt'][0]:.3f}, {r['gt'][1]:.3f}) | ({r['amcl'][0]:.3f}, {r['amcl'][1]:.3f}) | {r['pos_err']:.4f} m | {r['yaw_err']:.2f}° | {st} |\n")

    tester.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all_corners_pass else 1)

if __name__ == '__main__':
    main()
