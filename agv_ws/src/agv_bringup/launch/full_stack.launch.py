import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, SetEnvironmentVariable, TimerAction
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

    # Ensure 0700 XDG_RUNTIME_DIR so Qt5/RViz/Gazebo never emit QStandardPaths warnings
    xdg_dir = '/tmp/runtime-agv'
    os.makedirs(xdg_dir, mode=0o700, exist_ok=True)
    try:
        os.chmod(xdg_dir, 0o700)
    except OSError:
        pass

    # Default file paths
    default_rviz_config = os.path.join(pkg_agv_bringup, 'config', 'agv_complete.rviz')
    default_map_file = os.path.join(pkg_agv_navigation, 'maps', 'warehouse_map.yaml')
    default_nav2_params = os.path.join(pkg_agv_navigation, 'config', 'nav2_params.yaml')

    # Launch Configurations
    use_sim_time = LaunchConfiguration('use_sim_time', default='True')
    gui = LaunchConfiguration('gui', default='True')
    native_app = LaunchConfiguration('native_app', default='True')
    use_dashboard = LaunchConfiguration('dashboard', default='False')
    use_rviz = LaunchConfiguration('rviz', default='False')
    use_slam = LaunchConfiguration('slam', default='False')
    use_perception = LaunchConfiguration('perception', default='True')
    use_docking = LaunchConfiguration('docking', default='True')
    map_yaml_file = LaunchConfiguration('map', default=default_map_file)
    nav2_params_file = LaunchConfiguration('params_file', default=default_nav2_params)

    # 1. Gazebo 3D Warehouse Simulation
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_sim, 'launch', 'warehouse_simulation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'gui': gui,
            'publish_odom_tf': 'false',
            'cmd_vel_topic': 'cmd_vel',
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

    # 3. Autonomous Navigation Framework (Nav2)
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

    # 4. Perception & Safety Slowdown (DIP + YOLOv8 + 2D LiDAR Rays)
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_perception, 'launch', 'perception.launch.py')
        ),
        condition=IfCondition(use_perception)
    )

    # 5. ArUco Precision Docking & Physical Cargo Lift Node
    docking_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_docking, 'launch', 'docking.launch.py')
        ),
        condition=IfCondition(use_docking)
    )

    # 6. RViz2 Console (GPU-accelerated with patched glsl120 map shader)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', default_rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        additional_env={
            'XDG_RUNTIME_DIR': xdg_dir,
            'QT_QPA_PLATFORM': 'xcb',
        }
    )

    # 7. Native C++ Mission Control Station
    native_app_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_mission_control, 'launch', 'mission_control.launch.py')
        ),
        condition=IfCondition(native_app)
    )

    # 8. Python Dashboard Fallback
    dashboard_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_dashboard, 'launch', 'dashboard.launch.py')
        ),
        condition=IfCondition(use_dashboard)
    )

    # Start GUI consoles after 9.0s once Gazebo spawned robot & map->odom->base_footprint TF is live
    delayed_gui_consoles = TimerAction(
        period=9.0,
        actions=[rviz_node, native_app_launch, dashboard_launch]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='True', description='Use simulation (Gazebo) clock'),
        DeclareLaunchArgument('headless', default_value='False', description='Run purely headless (no GUI, no app, gzserver only)'),
        DeclareLaunchArgument('gui', default_value='True', description='Open Gazebo 3D Simulation GUI'),
        DeclareLaunchArgument('native_app', default_value='True', description='Open C++ Mission Control app'),
        DeclareLaunchArgument('dashboard', default_value='False', description='Open Python Dashboard fallback'),
        DeclareLaunchArgument('rviz', default_value='False', description='Open RViz2 console'),
        DeclareLaunchArgument('slam', default_value='False', description='Enable SLAM Toolbox mapping mode'),
        DeclareLaunchArgument('perception', default_value='True', description='Enable DIP + YOLO + LiDAR dynamic perception node'),
        DeclareLaunchArgument('docking', default_value='True', description='Enable ArUco visual servoing docking'),
        DeclareLaunchArgument('map', default_value=default_map_file, description='Path to warehouse map yaml'),
        DeclareLaunchArgument('params_file', default_value=default_nav2_params, description='Nav2 parameter yaml'),
        SetEnvironmentVariable('XDG_RUNTIME_DIR', xdg_dir),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA'),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),

        sim_launch,
        ekf_launch,
        nav2_bringup_launch,
        perception_launch,
        docking_launch,
        delayed_gui_consoles,
    ])
