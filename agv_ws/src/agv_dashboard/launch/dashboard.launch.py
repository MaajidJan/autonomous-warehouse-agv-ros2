import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    dashboard_node = Node(
        package='agv_dashboard',
        executable='dashboard_node',
        name='agv_unified_dashboard',
        output='screen'
    )

    return LaunchDescription([
        dashboard_node
    ])

