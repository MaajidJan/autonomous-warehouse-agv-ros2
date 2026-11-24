#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

class TFRateChecker(Node):
    def __init__(self):
        super().__init__('tf_rate_checker')
        self.count = 0
        self.sub = self.create_subscription(TFMessage, '/tf', self.cb, 100)

    def cb(self, msg: TFMessage):
        for t in msg.transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint':
                self.count += 1

def main():
    rclpy.init()
    checker = TFRateChecker()
    start_t = time.time()
    while rclpy.ok() and (time.time() - start_t) < 4.0:
        rclpy.spin_once(checker, timeout_sec=0.05)
    dur = time.time() - start_t
    rate = checker.count / dur
    print(f"TF odom->base_footprint count: {checker.count} over {dur:.2f}s -> Rate: {rate:.2f} Hz")
    checker.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
