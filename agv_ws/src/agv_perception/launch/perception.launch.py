import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    confidence = LaunchConfiguration('confidence', default='0.45')
    weights = LaunchConfiguration('weights', default='yolov8n.pt')

    # True Camera-LiDAR Azimuth Sensor Fusion Node
    yolo_fusion_node = Node(
        package='agv_perception',
        executable='yolo_lidar_fusion_node',
        name='yolo_lidar_fusion_node',
        output='screen',
        parameters=[{
            'confidence_threshold': confidence,
            'model_weights': weights,
            'safety_slow_dist_m': 2.5,
            'safety_stop_dist_m': 1.0
        }]
    )

    return LaunchDescription([
        DeclareLaunchArgument('confidence', default_value='0.45', description='YOLO Detection Confidence Threshold'),
        DeclareLaunchArgument('weights', default_value='yolov8n.pt', description='Pre-trained YOLO weights'),
        yolo_fusion_node
    ])

