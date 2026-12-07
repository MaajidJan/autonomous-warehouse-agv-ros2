import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_agv_description = get_package_share_directory('agv_description')
    pkg_agv_sim = get_package_share_directory('agv_sim')

    # Ensure clean 0700 XDG runtime directory for Qt5 / Gazebo / RViz GUI apps
    xdg_dir = '/tmp/runtime-agv'
    os.makedirs(xdg_dir, mode=0o700, exist_ok=True)
    try:
        os.chmod(xdg_dir, 0o700)
    except OSError:
        pass

    # Simulation Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    gui = LaunchConfiguration('gui', default='false')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    z_pose = LaunchConfiguration('z_pose', default='0.05')
    publish_odom_tf = LaunchConfiguration('publish_odom_tf', default='true')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic', default='cmd_vel')
    odom_topic = LaunchConfiguration('odom_topic', default='odom')
    use_static_map_odom = LaunchConfiguration('use_static_map_odom', default='true')

    world_path = os.path.join(pkg_agv_sim, 'worlds', 'warehouse.world')
    xacro_path = os.path.join(pkg_agv_description, 'urdf', 'agv.urdf.xacro')

    gazebo_resource_path = f"/usr/share/gazebo-11:{pkg_agv_sim}"
    gazebo_model_path = (
        f"/usr/share/gazebo-11/models:"
        f"{os.path.join(pkg_agv_sim, 'models')}:"
        f"{os.path.dirname(pkg_agv_description)}:"
        f"/home/agv/agv_ws/src/aws-robomaker-small-warehouse-world/models"
    )

    # 1. Start Gazebo Server & Client with guaranteed local shader/resource paths & offline URI
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_path, 'verbose': 'false', 'gui': gui}.items()
    )

    # 2. Process Xacro into robot_description XML wrapped as String ParameterValue
    robot_description_content = ParameterValue(
        Command([
            'xacro ', xacro_path,
            ' publish_odom_tf:=', publish_odom_tf,
            ' cmd_vel_topic:=', cmd_vel_topic,
            ' odom_topic:=', odom_topic
        ]),
        value_type=str
    )

    # 3. Publish Robot State and TF tree
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description_content
        }]
    )

    # 4. Spawn Robot into Gazebo (generous timeout prevents race during heavy startup)
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_agv_entity',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'warehouse_agv',
            '-x', x_pose,
            '-y', y_pose,
            '-z', z_pose,
            '-timeout', '120'
        ]
    )

    # 5. Static transform map -> odom (simulation assumption for Assignment #02 compliance)
    static_map_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_odom_broadcaster',
        arguments=['--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'map', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_static_map_odom)
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation (Gazebo) clock'),
        DeclareLaunchArgument('gui', default_value='false', description='Launch Gazebo 3D Client GUI'),
        DeclareLaunchArgument('x_pose', default_value='0.0', description='Initial spawn X coordinate'),
        DeclareLaunchArgument('y_pose', default_value='0.0', description='Initial spawn Y coordinate'),
        DeclareLaunchArgument('z_pose', default_value='0.05', description='Initial spawn Z coordinate'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true', description='Whether diff-drive plugin publishes odom->base_footprint TF'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel', description='Input velocity topic for diff drive'),
        DeclareLaunchArgument('odom_topic', default_value='odom', description='Output odometry topic from diff drive'),
        DeclareLaunchArgument('use_realism', default_value='false', description='Legacy realism flag'),
        DeclareLaunchArgument('use_static_map_odom', default_value='true', description='Publish static map->odom identity transform'),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', gazebo_resource_path),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('XDG_RUNTIME_DIR', xdg_dir),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA'),
        gazebo,
        robot_state_publisher,
        spawn_entity,
        static_map_odom_tf
    ])
