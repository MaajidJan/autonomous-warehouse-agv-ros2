import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_agv_bringup = get_package_share_directory('agv_bringup')
    pkg_agv_sim = get_package_share_directory('agv_sim')
    pkg_agv_navigation = get_package_share_directory('agv_navigation')
    pkg_agv_perception = get_package_share_directory('agv_perception')
    pkg_agv_docking = get_package_share_directory('agv_docking')
    pkg_agv_dashboard = get_package_share_directory('agv_dashboard')
    pkg_agv_mission_control = get_package_share_directory('agv_mission_control')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    # Default file paths
    default_rviz_config = os.path.join(pkg_agv_bringup, 'config', 'agv_complete.rviz')
    default_map_file = os.path.join(pkg_agv_navigation, 'maps', 'warehouse_map.yaml')
    default_nav2_params = os.path.join(pkg_agv_navigation, 'config', 'nav2_params.yaml')

    # Launch Configurations (Use Python-compliant 'True'/'False' capitalization for Nav2 eval)
    use_sim_time = LaunchConfiguration('use_sim_time', default='True')
    use_native_app = LaunchConfiguration('native_app', default='True')
    use_gui = LaunchConfiguration('gui', default='True')
    use_dashboard = LaunchConfiguration('dashboard', default='False')
    use_rviz = LaunchConfiguration('rviz', default='False')
    use_slam = LaunchConfiguration('slam', default='False')
    use_perception = LaunchConfiguration('perception', default='True')
    use_docking = LaunchConfiguration('docking', default='True')
    map_yaml_file = LaunchConfiguration('map', default=default_map_file)
    nav2_params_file = LaunchConfiguration('params_file', default=default_nav2_params)

    # 1. Gazebo 3D Warehouse Simulation + Kinematics Spawner
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_sim, 'launch', 'warehouse_simulation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'gui': use_gui,
            'publish_odom_tf': 'false',
            'cmd_vel_topic': 'cmd_vel_actuator',
            'odom_topic': 'odom_raw',
            'use_static_map_odom': 'false',
            'use_realism': 'false'
        }.items()
    )

    # 2. State Estimation Sensor Fusion (EKF robot_localization)
    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_navigation, 'launch', 'ekf.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # 3. Autonomous Navigation Framework (Nav2 Bringup handles AMCL, Planner, Controller, and SLAM)
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': 'True',
            'params_file': nav2_params_file,
            'map': map_yaml_file,
            'slam': use_slam
        }.items()
    )

    # 4. Perception & Dynamic Safety Slowdown (YOLOv8)
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_perception, 'launch', 'perception.launch.py')
        ),
        condition=IfCondition(use_perception)
    )

    # 5. Flexible ArUco Precision Docking Server
    docking_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_docking, 'launch', 'docking.launch.py')
        ),
        condition=IfCondition(use_docking)
    )

    # 6. Operator RViz2 Mission Control Console
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', default_rviz_config],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # 7. Native C++ Industrial AGV Mission Control Center (High-Performance Zero-GIL Mode)
    native_app_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_mission_control, 'launch', 'mission_control.launch.py')
        ),
        condition=IfCondition(use_native_app)
    )

    # 8. Python Dashboard (Optional Fallback)
    dashboard_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_dashboard, 'launch', 'dashboard.launch.py')
        ),
        condition=IfCondition(use_dashboard)
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='True', description='Use simulation (Gazebo) clock'),
        DeclareLaunchArgument('gui', default_value='True', description='Open Gazebo 3D Simulation GUI window'),
        DeclareLaunchArgument('native_app', default_value='True', description='Open Native C++ Industrial Mission Control Station'),
        DeclareLaunchArgument('dashboard', default_value='False', description='Open Python Dashboard fallback'),
        DeclareLaunchArgument('rviz', default_value='False', description='Open RViz2 console (Set True if 3D RViz desired)'),
        DeclareLaunchArgument('slam', default_value='False', description='Enable SLAM Toolbox mapping mode'),
        DeclareLaunchArgument('perception', default_value='True', description='Enable YOLO dynamic perception node'),
        DeclareLaunchArgument('docking', default_value='True', description='Enable ArUco visual servoing docking'),
        DeclareLaunchArgument('map', default_value=default_map_file, description='Path to warehouse map yaml'),
        DeclareLaunchArgument('params_file', default_value=default_nav2_params, description='Nav2 parameter yaml'),

        sim_launch,
        ekf_launch,
        nav2_bringup_launch,
        perception_launch,
        docking_launch,
        rviz_node,
        native_app_launch,
        dashboard_launch
    ])
