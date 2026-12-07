import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_agv_bringup = get_package_share_directory('agv_bringup')
    pkg_agv_sim = get_package_share_directory('agv_sim')

    # Default file paths
    default_rviz_config = os.path.join(pkg_agv_bringup, 'config', 'agv.rviz')

    # Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    gui = LaunchConfiguration('gui', default='false')
    rviz = LaunchConfiguration('rviz', default='false')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')

    # 1. Warehouse Simulation with Assignment #02 Compliance (Single source of truth for transforms)
    # publish_odom_tf:=true (Gazebo diff-drive plugin owns odom->base_footprint)
    # use_realism:=false (prevent duplicate odom publisher)
    # use_static_map_odom:=true (static identity transform map->odom as documented simulation baseline)
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_sim, 'launch', 'warehouse_simulation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'gui': gui,
            'x_pose': x_pose,
            'y_pose': y_pose,
            'publish_odom_tf': 'true',
            'cmd_vel_topic': 'cmd_vel',
            'odom_topic': 'odom',
            'use_realism': 'false',
            'use_static_map_odom': 'true'
        }.items()
    )

    # 2. RViz2 Visualizer (Optional: enabled via rviz:=true)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(rviz),
        arguments=['-d', default_rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        additional_env={
            'XDG_RUNTIME_DIR': '/tmp/runtime-agv',
            'QT_QPA_PLATFORM': 'xcb',
        }
    )

    delayed_rviz = TimerAction(period=7.0, actions=[rviz_node])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation (Gazebo) clock'),
        DeclareLaunchArgument('gui', default_value='false', description='Launch Gazebo 3D Client GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Launch RViz2 with agv.rviz config'),
        DeclareLaunchArgument('x_pose', default_value='0.0', description='Initial spawn X coordinate'),
        DeclareLaunchArgument('y_pose', default_value='0.0', description='Initial spawn Y coordinate'),
        sim_launch,
        delayed_rviz
    ])
