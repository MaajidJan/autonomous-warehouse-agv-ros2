from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    native_hmi_node = Node(
        package='agv_mission_control',
        executable='agv_mission_control_node',
        name='agv_native_mission_control',
        output='screen'
    )

    return LaunchDescription([
        native_hmi_node
    ])

