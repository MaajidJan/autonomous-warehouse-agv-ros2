import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    marker_id = LaunchConfiguration('marker_id', default='42')
    target_dist = LaunchConfiguration('target_distance', default='0.25')

    docking_node = Node(
        package='agv_docking',
        executable='aruco_dock_node',
        name='aruco_dock_node',
        output='screen',
        parameters=[{
            'target_marker_id': marker_id,
            'target_dock_distance_m': target_dist,
            'marker_size_m': 0.15,
            'lateral_tolerance_m': 0.008,
            'heading_tolerance_rad': 0.02,
            'enable_docking': False
        }]
    )

    station_plc_node = Node(
        package='agv_docking',
        executable='station_conveyor_plc',
        name='station_conveyor_plc',
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('marker_id', default_value='42', description='Target ArUco marker ID'),
        DeclareLaunchArgument('target_distance', default_value='0.25', description='Target docking stopping distance (m)'),
        docking_node,
        station_plc_node
    ])

