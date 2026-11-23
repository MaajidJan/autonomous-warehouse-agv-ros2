import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_agv_navigation = get_package_share_directory('agv_navigation')
    default_ekf_config = os.path.join(pkg_agv_navigation, 'config', 'ekf.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    ekf_params_file = LaunchConfiguration('ekf_params_file', default=default_ekf_config)

    # Robot Localization Extended Kalman Filter Node
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_params_file,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('odometry/filtered', '/odometry/filtered')
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'ekf_params_file',
            default_value=default_ekf_config,
            description='Path to EKF configuration YAML file'
        ),
        ekf_node
    ])

