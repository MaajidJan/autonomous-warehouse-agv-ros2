import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    pkg_agv_navigation = get_package_share_directory('agv_navigation')

    default_params_file = os.path.join(pkg_agv_navigation, 'config', 'nav2_params.yaml')
    default_map_file = os.path.join(pkg_agv_navigation, 'maps', 'warehouse_map.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    autostart = LaunchConfiguration('autostart', default='true')
    params_file = LaunchConfiguration('params_file', default=default_params_file)
    map_yaml_file = LaunchConfiguration('map', default=default_map_file)

    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
            'map': map_yaml_file
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation (Gazebo) clock'),
        DeclareLaunchArgument('autostart', default_value='true', description='Automatically start lifecycle nodes'),
        DeclareLaunchArgument('params_file', default_value=default_params_file, description='Nav2 parameter file'),
        DeclareLaunchArgument('map', default_value=default_map_file, description='Full path to warehouse map yaml'),
        nav2_bringup_launch
    ])

