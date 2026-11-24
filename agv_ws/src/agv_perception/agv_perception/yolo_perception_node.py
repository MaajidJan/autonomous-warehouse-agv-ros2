#!/usr/bin/env python3
"""
Autonomous Warehouse AGV - Dynamic Perception & Safety Slowdown Node
Ingests camera stream, executes pre-trained YOLO inference (person, forklift, cargo),
and enforces dynamic safety slowdown envelopes.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32
from cv_bridge import CvBridge
import cv2
import numpy as np

try:
    from ultralytics import YOLO
    ULTRALYTICS_AVAILABLE = True
except ImportError:
    ULTRALYTICS_AVAILABLE = False


class YoloPerceptionNode(Node):
    def __init__(self):
        super().__init__('yolo_perception_node')
        self.bridge = CvBridge()

        # Declare parameters
        self.declare_parameter('confidence_threshold', 0.45)
        self.declare_parameter('warning_distance_m', 2.8)
        self.declare_parameter('emergency_distance_m', 1.2)
        self.declare_parameter('model_weights', 'yolov8n.pt')

        self.conf_thresh = self.get_parameter('confidence_threshold').value
        self.warning_dist = self.get_parameter('warning_distance_m').value
        self.emergency_dist = self.get_parameter('emergency_distance_m').value
        model_path = self.get_parameter('model_weights').value

        # Target COCO Classes: 0 = Person, 2 = Car, 5 = Bus, 7 = Truck (Forklifts/Industrial Vehicles)
        self.target_classes = {0: 'Person', 2: 'Vehicle', 7: 'Truck/Forklift'}

        # Load Pre-trained YOLO model
        if ULTRALYTICS_AVAILABLE:
            self.get_logger().info(f"Loading YOLO model weights: {model_path}...")
            self.model = YOLO(model_path)
            self.get_logger().info("YOLO Model successfully initialized on available hardware.")
        else:
            self.model = None
            self.get_logger().warn("Ultralytics library not installed. Operating in pass-through mode.")

        # Subscriptions
        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )

        # Publishers
        self.alert_pub = self.create_publisher(Bool, '/perception/safety_zone_alert', 10)
        self.speed_scale_pub = self.create_publisher(Float32, '/perception/speed_scale', 10)
        self.debug_img_pub = self.create_publisher(Image, '/perception/annotated_image', 10)

        self.get_logger().info("YOLO Perception & Dynamic Safety Node is active.")

    def estimate_distance_from_bbox(self, bbox_height_px, img_height):
        """
        Monocular pinhole geometric approximation of distance based on human torso/body height (~1.7 m).
        Z ~ (focal_length * real_height) / bbox_height
        """
        if bbox_height_px <= 0:
            return 999.0
        # Standard focal length approximation for 720p FOV 86 deg ~ 700 px
        focal_length = 700.0
        standard_obstacle_height = 1.70  # meters
        estimated_z = (focal_length * standard_obstacle_height) / bbox_height_px
        return float(np.clip(estimated_z, 0.2, 30.0))

    def image_callback(self, msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"CvBridge conversion error: {e}")
            return

        if self.model is None:
            return

        # Execute YOLO inference
        results = self.model(cv_img, conf=self.conf_thresh, verbose=False)[0]

        closest_distance = 999.0
        hazard_detected = False

        h, w, _ = cv_img.shape

        for box in results.boxes:
            cls_id = int(box.cls[0].item())
            conf = float(box.conf[0].item())

            if cls_id in self.target_classes:
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                bbox_h = y2 - y1
                dist = self.estimate_distance_from_bbox(bbox_h, h)

                if dist < closest_distance:
                    closest_distance = dist

                label = f"{self.target_classes[cls_id]} {conf:.2f} ({dist:.1f}m)"
                color = (0, 0, 255) if dist < self.emergency_dist else (0, 165, 255)

                cv2.rectangle(cv_img, (x1, y1), (x2, y2), color, 2)
                cv2.putText(cv_img, label, (x1, max(y1 - 10, 15)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        # Dynamic Speed Scaling Logic
        scale_msg = Float32()
        alert_msg = Bool()

        if closest_distance <= self.emergency_dist:
            # Immediate Emergency Brake Slowdown
            scale_msg.data = 0.0
            alert_msg.data = True
            hazard_detected = True
            cv2.putText(cv_img, "EMERGENCY SAFETY STOP", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
        elif closest_distance <= self.warning_dist:
            # Linear speed taper in warning envelope
            t = (closest_distance - self.emergency_dist) / (self.warning_dist - self.emergency_dist)
            scale_msg.data = float(np.clip(0.3 * t + 0.1, 0.1, 0.5))
            alert_msg.data = True
            hazard_detected = True
            cv2.putText(cv_img, f"CAUTION: SLOWDOWN ZONE ({closest_distance:.1f}m)", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 165, 255), 2)
        else:
            scale_msg.data = 1.0
            alert_msg.data = False

        self.alert_pub.publish(alert_msg)
        self.speed_scale_pub.publish(scale_msg)

        # Publish annotated visualization image
        if self.debug_img_pub.get_subscription_count() > 0:
            out_msg = self.bridge.cv2_to_imgmsg(cv_img, encoding='bgr8')
            self.debug_img_pub.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloPerceptionNode()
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

