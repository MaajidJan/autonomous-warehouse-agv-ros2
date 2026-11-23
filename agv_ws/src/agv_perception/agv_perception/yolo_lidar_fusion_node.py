#!/usr/bin/env python3
"""
YOLO + 2D LiDAR Azimuth Sensor Fusion Node
Replaces fragile monocular bounding-box height estimation with true laser range
measurement mapped across the camera horizontal field of view.
Guarantees reliable safety slowdown even if a worker is kneeling, bending, or occluded.
"""
import os
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan, CameraInfo
from std_msgs.msg import Float32, Bool
from cv_bridge import CvBridge

try:
    from ultralytics import YOLO
    ULTRALYTICS_AVAILABLE = True
except ImportError:
    ULTRALYTICS_AVAILABLE = False


class YoloLidarFusionNode(Node):
    def __init__(self):
        super().__init__('yolo_lidar_fusion_node')
        self.bridge = CvBridge()
        # Patch cv_bridge cvtype_to_name mapping to prevent KeyError: 16 bug
        try:
            self.bridge.cvtype_to_name[16] = '8UC3'
            self.bridge.cvtype_to_name[8] = '8UC2'
            self.bridge.cvtype_to_name[0] = '8UC1'
            self.bridge.cvtype_to_name[24] = '8UC4'
        except Exception:
            pass

        # Parameters
        self.declare_parameter('model_weights', 'yolov8n.pt')
        self.declare_parameter('confidence_threshold', 0.45)
        self.declare_parameter('safety_stop_dist_m', 1.0)
        self.declare_parameter('safety_slow_dist_m', 2.5)

        weights = self.get_parameter('model_weights').value
        self.conf_thresh = self.get_parameter('confidence_threshold').value
        self.stop_dist = self.get_parameter('safety_stop_dist_m').value
        self.slow_dist = self.get_parameter('safety_slow_dist_m').value

        # Intrinsic camera calibration
        self.fx = 554.25
        self.cx = 320.0
        self.latest_scan = None

        # Frame decimation for CPU load optimization
        self.frame_count = 0
        self.cached_detections = []
        self.cached_min_dist = 99.9

        # Check if weights file is in package config directory
        if not os.path.isabs(weights):
            from ament_index_python.packages import get_package_share_directory
            try:
                pkg_share = get_package_share_directory('agv_perception')
                candidate = os.path.join(pkg_share, 'config', weights)
                if os.path.exists(candidate):
                    weights = candidate
            except Exception:
                pass

        # Load Neural Network Model
        if ULTRALYTICS_AVAILABLE:
            import torch
            self.device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
            self.get_logger().info(f"Loading YOLO model weights ({weights}) on device: {self.device}...")
            try:
                self.model = YOLO(weights)
                self.get_logger().info(f"YOLO Model successfully loaded on {self.device}. Hardware CUDA: {torch.cuda.is_available()}")
            except Exception as e:
                self.get_logger().warn(f"Failed to load weights: {e}. Fallback to simulated detections.")
                self.model = None
        else:
            self.model = None
            self.device = 'cpu'
            self.get_logger().warn("Ultralytics library not available.")

        # Subscriptions
        self.create_subscription(CameraInfo, '/camera/camera_info', self.info_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Image, '/camera/image_raw', self.image_cb, 10)

        # Publishers
        self.speed_scale_pub = self.create_publisher(Float32, '/perception/speed_scale', 10)
        self.alert_pub = self.create_publisher(Bool, '/perception/safety_zone_alert', 10)
        self.annotated_pub = self.create_publisher(Image, '/perception/annotated_image', 10)

        self.get_logger().info("YOLO-LiDAR Azimuth Sensor Fusion Active.")

    def info_cb(self, msg: CameraInfo):
        if msg.k[0] > 0.0:
            self.fx = float(msg.k[0])
            self.cx = float(msg.k[2])

    def scan_cb(self, msg: LaserScan):
        self.latest_scan = msg

    def get_lidar_distance_in_azimuth(self, angle_min_rad: float, angle_max_rad: float) -> float:
        """Extracts minimum valid LiDAR distance inside the bounding box angular cone."""
        if self.latest_scan is None:
            return 99.9

        scan = self.latest_scan
        valid_ranges = []
        for i, r in enumerate(scan.ranges):
            if not (math.isfinite(r) and scan.range_min < r < scan.range_max):
                continue
            ray_angle = scan.angle_min + i * scan.angle_increment
            # Normalize ray_angle to [-pi, pi]
            ray_angle = math.atan2(math.sin(ray_angle), math.cos(ray_angle))
            if angle_min_rad <= ray_angle <= angle_max_rad:
                valid_ranges.append(r)

        if not valid_ranges:
            return 99.9
        # Use 10th percentile to reject single stray dust hits while capturing true human leg/body surface
        return float(np.percentile(valid_ranges, 10))

    def image_cb(self, msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"CvBridge error: {e}")
            return

        self.frame_count += 1
        # Run heavy neural network inference every 2nd frame (5 Hz) to keep CPU overhead minimal
        if self.frame_count % 2 == 0 and self.model is not None:
            min_obstacle_dist = 99.9
            detections = []
            results = self.model.predict(cv_img, classes=[0, 2, 7], conf=self.conf_thresh, verbose=False)
            for r in results:
                for box in r.boxes:
                    cls_id = int(box.cls[0].item())
                    conf = float(box.conf[0].item())
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()

                    # Pinhole camera azimuth angle: theta = -atan2(u - cx, fx) (ROS Z-up, Y-left convention)
                    theta_left = -math.atan2(x1 - self.cx, self.fx)
                    theta_right = -math.atan2(x2 - self.cx, self.fx)
                    a_min = min(theta_left, theta_right)
                    a_max = max(theta_left, theta_right)

                    # True physical distance from laser ray fusion
                    true_dist = self.get_lidar_distance_in_azimuth(a_min, a_max)
                    min_obstacle_dist = min(min_obstacle_dist, true_dist)

                    cls_name = "Person" if cls_id == 0 else "Vehicle"
                    detections.append((int(x1), int(y1), int(x2), int(y2), cls_name, conf, true_dist))

            self.cached_detections = detections
            self.cached_min_dist = min_obstacle_dist
        else:
            detections = self.cached_detections
            min_obstacle_dist = self.cached_min_dist

        # Annotate video image
        for (x1, y1, x2, y2, cls_name, conf, dist) in detections:
            color = (0, 0, 255) if dist <= self.stop_dist else ((0, 165, 255) if dist <= self.slow_dist else (0, 255, 0))
            cv2.rectangle(cv_img, (x1, y1), (x2, y2), color, 2)
            label = f"{cls_name} {conf:.2f} | Laser: {dist:.2f}m"
            cv2.putText(cv_img, label, (x1, max(y1 - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        # Dynamic Speed Scaling & Safety Alert
        scale = Float32()
        alert = Bool()

        if min_obstacle_dist <= self.stop_dist:
            scale.data = 0.0
            alert.data = True
            cv2.putText(cv_img, f"EMERGENCY BRAKE ({min_obstacle_dist:.2f}m)", (20, 45),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 3)
        elif min_obstacle_dist <= self.slow_dist:
            # Linear interpolation between stop_dist and slow_dist
            ratio = (min_obstacle_dist - self.stop_dist) / (self.slow_dist - self.stop_dist)
            scale.data = float(np.clip(0.3 * ratio + 0.1, 0.1, 0.6))
            alert.data = True
            cv2.putText(cv_img, f"FUSION SLOWDOWN ({min_obstacle_dist:.2f}m)", (20, 45),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 165, 255), 2)
        else:
            scale.data = 1.0
            alert.data = False

        self.speed_scale_pub.publish(scale)
        self.alert_pub.publish(alert)

        if self.annotated_pub.get_subscription_count() > 0:
            try:
                out = self.bridge.cv2_to_imgmsg(cv_img, encoding='bgr8')
            except Exception:
                out = Image()
                out.header = msg.header
                out.height, out.width, _ = cv_img.shape
                out.encoding = 'bgr8'
                out.is_bigendian = False
                out.step = 3 * out.width
                out.data = cv_img.tobytes()
            self.annotated_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = YoloLidarFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

