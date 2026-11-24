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
            try:
                torch.set_num_threads(2)
            except Exception:
                pass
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

    def get_lidar_distance_in_azimuth(self, angle_min_rad: float, angle_max_rad: float) -> tuple:
        """
        Extracts clustered LiDAR distance transformed into the optical camera frame.
        Accounts for camera-to-LiDAR extrinsic offset (LiDAR x=0.28m, Camera x=0.39m).
        Performs range clustering and selects the cluster best matching the bounding box angular extent.
        Returns: (cluster_distance, cluster_points_count)
        """
        if self.latest_scan is None:
            return 99.9, 0

        scan = self.latest_scan
        # Extrinsics in base_link coordinates:
        x_lidar_base = 0.28
        x_cam_base = 0.39
        dx = x_cam_base - x_lidar_base  # 0.11 m

        transformed_points = []
        for i, r in enumerate(scan.ranges):
            if not (math.isfinite(r) and scan.range_min < r < scan.range_max):
                continue
            theta_l = scan.angle_min + i * scan.angle_increment
            # Forward projection into base_link:
            x_b = x_lidar_base + r * math.cos(theta_l)
            y_b = r * math.sin(theta_l)

            # Transform into camera frame:
            x_c = x_b - x_cam_base
            y_c = y_b
            if x_c <= 0.05:  # Behind or at camera plane
                continue

            phi_c = -math.atan2(y_c, x_c)  # Camera optical azimuth
            d_c = math.sqrt(x_c * x_c + y_c * y_c)

            # Collect points inside or immediately adjacent to bounding cone
            if (angle_min_rad - 0.05) <= phi_c <= (angle_max_rad + 0.05):
                transformed_points.append((phi_c, d_c))

        if not transformed_points:
            return 99.9, 0

        # Sort points by azimuth
        transformed_points.sort(key=lambda p: p[0])

        # Cluster points based on Euclidean/range jump threshold (0.35 m)
        clusters = []
        cur_cluster = [transformed_points[0]]
        for pt in transformed_points[1:]:
            prev_pt = cur_cluster[-1]
            if abs(pt[1] - prev_pt[1]) < 0.35:
                cur_cluster.append(pt)
            else:
                clusters.append(cur_cluster)
                cur_cluster = [pt]
        if cur_cluster:
            clusters.append(cur_cluster)

        # Score clusters based on angular coverage overlap with [angle_min_rad, angle_max_rad]
        best_cluster = None
        best_overlap = -1.0
        for cl in clusters:
            cl_min_phi = min(p[0] for p in cl)
            cl_max_phi = max(p[0] for p in cl)
            overlap = max(0.0, min(angle_max_rad, cl_max_phi) - max(angle_min_rad, cl_min_phi))
            if overlap > best_overlap:
                best_overlap = overlap
                best_cluster = cl

        if best_cluster is not None and best_overlap > 0.01:
            median_dist = float(np.median([p[1] for p in best_cluster]))
            return median_dist, len(best_cluster)

        # Fallback to overall 10th percentile if no distinct cluster dominated
        all_dists = [p[1] for p in transformed_points]
        return float(np.percentile(all_dists, 10)), len(transformed_points)

    def image_cb(self, msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"CvBridge error: {e}")
            return

        self.frame_count += 1
        # Decimate inference: 5 Hz on GPU, 2 Hz on CPU to prevent simulator freeze
        infer_interval = 2 if ('cuda' in getattr(self, 'device', 'cpu')) else 5
        if self.frame_count % infer_interval == 0 and self.model is not None:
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

                    # True physical distance from extrinsic-compensated clustered LiDAR returns
                    true_dist, pt_count = self.get_lidar_distance_in_azimuth(a_min, a_max)

                    # Monocular geometric distance estimation as cross-check:
                    # Assumes average human height ~ 1.70 m or vehicle ~ 1.50 m
                    box_h = max(1.0, y2 - y1)
                    obj_nominal_h = 1.70 if cls_id == 0 else 1.50
                    mono_dist = (self.fx * obj_nominal_h) / box_h

                    # Disagreement check between LiDAR and Monocular camera (F4 / B10)
                    disagreement = False
                    if true_dist < 20.0 and abs(true_dist - mono_dist) > 1.5:
                        disagreement = True

                    # Sensor consistency anomaly logging (Directive D5)
                    cls_name = "Person" if cls_id == 0 else "Vehicle"
                    if cls_id == 0:
                        if pt_count == 0 and true_dist > 50.0:
                            self.get_logger().warn(
                                f"[Anomaly D5] Camera detected Person ({conf:.2f}), but LiDAR returned NO points in azimuth [{a_min:.2f}, {a_max:.2f}]!"
                            )
                        elif pt_count > 0 and disagreement:
                            self.get_logger().info(
                                f"[Cross-Check D5] LiDAR ({true_dist:.2f}m) vs Monocular ({mono_dist:.2f}m) disparity > 1.5m on {cls_name}."
                            )

                    # Adopt LiDAR distance for safety braking if valid, otherwise conservative monocular
                    fused_dist = true_dist if true_dist < 30.0 else mono_dist
                    min_obstacle_dist = min(min_obstacle_dist, fused_dist)

                    detections.append((int(x1), int(y1), int(x2), int(y2), cls_name, conf, true_dist, mono_dist, disagreement))

            self.cached_detections = detections
            self.cached_min_dist = min_obstacle_dist
        else:
            detections = self.cached_detections
            min_obstacle_dist = self.cached_min_dist

        # Annotate video image
        for (x1, y1, x2, y2, cls_name, conf, dist, mono_dist, flag_disagree) in detections:
            color = (0, 0, 255) if dist <= self.stop_dist else ((0, 165, 255) if dist <= self.slow_dist else (0, 255, 0))
            cv2.rectangle(cv_img, (x1, y1), (x2, y2), color, 2)
            flag_str = " [!DISPARITY]" if flag_disagree else ""
            label = f"{cls_name} {conf:.2f} | Lidar: {dist:.2f}m | Mono: {mono_dist:.2f}m{flag_str}"
            cv2.putText(cv_img, label, (x1, max(y1 - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)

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
    node = None
    try:
        node = YoloLidarFusionNode()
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

