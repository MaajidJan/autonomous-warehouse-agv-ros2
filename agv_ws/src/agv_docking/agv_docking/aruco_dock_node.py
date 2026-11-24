#!/usr/bin/env python3
"""
Autonomous Warehouse AGV - Precision ArUco Visual Servoing Docking Node
Provides millimeter-level closed-loop docking alignment against mobile carts,
conveyor tables, and floor charging pads without physical guide funnels.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Twist, TransformStamped
from std_msgs.msg import String, Bool
from tf2_ros import TransformBroadcaster
from cv_bridge import CvBridge
import cv2
import numpy as np


class ArucoDockingNode(Node):
    def __init__(self):
        super().__init__('aruco_docking_node')
        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)

        # Configurable Parameters
        self.declare_parameter('target_marker_id', 42)
        self.declare_parameter('marker_size_m', 0.15)
        self.declare_parameter('target_dock_distance_m', 0.25)
        self.declare_parameter('lateral_tolerance_m', 0.008)
        self.declare_parameter('heading_tolerance_rad', 0.02)
        self.declare_parameter('enable_docking', True)

        self.target_id = self.get_parameter('target_marker_id').value
        self.marker_size = self.get_parameter('marker_size_m').value
        self.target_dist = self.get_parameter('target_dock_distance_m').value
        self.lat_tol = self.get_parameter('lateral_tolerance_m').value
        self.yaw_tol = self.get_parameter('heading_tolerance_rad').value
        self.is_active = self.get_parameter('enable_docking').value

        # Intrinsic Camera Calibration Matrix & Distortion
        self.camera_matrix = None
        self.dist_coeffs = None

        # ArUco Dictionary Setup (5x5, 100 markers) with tuned adaptive thresholding for high-bay LED flicker immunity
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        else:
            self.aruco_params = cv2.aruco.DetectorParameters()
        self.aruco_params.adaptiveThreshWinSizeMin = 3
        self.aruco_params.adaptiveThreshWinSizeMax = 23
        self.aruco_params.adaptiveThreshWinSizeStep = 10
        self.has_detector_class = hasattr(cv2.aruco, 'ArucoDetector')
        if self.has_detector_class:
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        # EMA Low-pass filter for floor vibration / concrete expansion joint shock rejection
        self.filtered_tvec = None
        self.filtered_rvec = None
        self.ema_alpha = 0.35

        # 3D Coordinates of marker corners in marker's local frame
        ms_half = self.marker_size / 2.0
        self.obj_points = np.array([
            [-ms_half,  ms_half, 0.0],
            [ ms_half,  ms_half, 0.0],
            [ ms_half, -ms_half, 0.0],
            [-ms_half, -ms_half, 0.0]
        ], dtype=np.float32)

        # State tracking
        self.is_tracking = False

        # Publishers & Subscribers (route velocity through /cmd_vel_nav to reflect actuator lag)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.status_pub = self.create_publisher(String, '/docking/status', 10)
        self.docked_pub = self.create_publisher(Bool, '/docking/complete', 10)
        self.debug_pub = self.create_publisher(Image, '/docking/debug_image', 10)

        self.info_sub = self.create_subscription(
            CameraInfo, '/camera/camera_info', self.info_callback, 10
        )
        self.img_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )

        self.get_logger().info("ArUco Precision Docking Node Initialized.")

    def info_callback(self, msg: CameraInfo):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape((3, 3))
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info("Camera intrinsic parameters successfully locked.")

    def broadcast_marker_tf(self, tvec, rvec, timestamp):
        t = TransformStamped()
        t.header.stamp = timestamp
        t.header.frame_id = 'camera_optical_frame'
        t.child_frame_id = 'aruco_dock_target'

        t.transform.translation.x = float(tvec[0])
        t.transform.translation.y = float(tvec[1])
        t.transform.translation.z = float(tvec[2])

        # Convert Rodrigues rotation vector to quaternion
        rmat, _ = cv2.Rodrigues(rvec)
        qw = np.sqrt(max(0, 1 + rmat[0, 0] + rmat[1, 1] + rmat[2, 2])) / 2.0
        qx = (rmat[2, 1] - rmat[1, 2]) / (4.0 * qw) if qw > 1e-6 else 0.0
        qy = (rmat[0, 2] - rmat[2, 0]) / (4.0 * qw) if qw > 1e-6 else 0.0
        qz = (rmat[1, 0] - rmat[0, 1]) / (4.0 * qw) if qw > 1e-6 else 0.0

        t.transform.rotation.x = float(qx)
        t.transform.rotation.y = float(qy)
        t.transform.rotation.z = float(qz)
        t.transform.rotation.w = float(qw)

        self.tf_broadcaster.sendTransform(t)

    def image_callback(self, msg: Image):
        if not self.is_active or self.camera_matrix is None:
            return

        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
        if getattr(self, 'has_detector_class', False):
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)

        status_msg = String()
        docked_msg = Bool()
        cmd = Twist()

        if ids is not None and self.target_id in ids:
            idx = np.where(ids == self.target_id)[0][0]
            marker_corners = corners[idx]

            # Solve PnP for 6-DOF camera-to-marker transform
            _, rvec, tvec = cv2.solvePnP(
                self.obj_points, marker_corners, self.camera_matrix, self.dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE
            )

            # Apply Exponential Moving Average (EMA) low-pass filter to reject floor expansion joint shocks
            raw_t = tvec.flatten()
            raw_r = rvec.flatten()
            if self.filtered_tvec is None:
                self.filtered_tvec = raw_t.copy()
                self.filtered_rvec = raw_r.copy()
            else:
                self.filtered_tvec = self.ema_alpha * raw_t + (1.0 - self.ema_alpha) * self.filtered_tvec
                self.filtered_rvec = self.ema_alpha * raw_r + (1.0 - self.ema_alpha) * self.filtered_rvec

            # In camera optical frame: X is right, Y is down, Z is forward
            x_lat_err = float(self.filtered_tvec[0])   # Lateral offset
            z_fwd_dist = float(self.filtered_tvec[2])  # Forward range
            
            # Rotation around Y axis gives heading offset
            yaw_err = float(self.filtered_rvec[1])

            self.broadcast_marker_tf(self.filtered_tvec, self.filtered_rvec, msg.header.stamp)

            # Control Gains
            kp_lat = 0.9
            kp_yaw = 0.7
            kp_fwd = 0.35

            dist_err = z_fwd_dist - self.target_dist

            if abs(dist_err) <= 0.015 and abs(x_lat_err) <= self.lat_tol and abs(yaw_err) <= self.yaw_tol:
                # Docking Complete
                status_msg.data = "DOCKED"
                docked_msg.data = True
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
                cv2.putText(cv_img, "DOCKING COMPLETE (ZERO ERROR)", (30, 50),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
            else:
                docked_msg.data = False
                if abs(x_lat_err) > 0.08 or abs(yaw_err) > 0.15:
                    # Stage 1: Fine Orientation & Lateral Centering
                    status_msg.data = "ALIGNING"
                    cmd.linear.x = float(np.clip(kp_fwd * 0.5 * dist_err, 0.02, 0.08))
                    cmd.angular.z = float(np.clip(-kp_lat * x_lat_err - kp_yaw * yaw_err, -0.3, 0.3))
                else:
                    # Stage 2: Controlled Forward Approach
                    status_msg.data = "APPROACHING"
                    cmd.linear.x = float(np.clip(kp_fwd * dist_err, 0.03, 0.20))
                    cmd.angular.z = float(np.clip(-kp_lat * x_lat_err, -0.2, 0.2))

                cv2.putText(cv_img, f"{status_msg.data} | Dist: {z_fwd_dist:.2f}m | Lat: {x_lat_err*1000:.1f}mm",
                            (30, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            self.is_tracking = True
            self.cmd_pub.publish(cmd)
        else:
            if self.is_tracking:
                self.cmd_pub.publish(Twist())  # Issue single stop command on marker loss
                self.is_tracking = False
            self.filtered_tvec = None
            self.filtered_rvec = None
            status_msg.data = "SEARCHING"
            docked_msg.data = False
            cv2.putText(cv_img, "SEARCHING FOR ARUCO DOCK MARKER...", (30, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        self.status_pub.publish(status_msg)
        self.docked_pub.publish(docked_msg)

        if self.debug_pub.get_subscription_count() > 0:
            out = self.bridge.cv2_to_imgmsg(cv_img, encoding='bgr8')
            self.debug_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArucoDockingNode()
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

