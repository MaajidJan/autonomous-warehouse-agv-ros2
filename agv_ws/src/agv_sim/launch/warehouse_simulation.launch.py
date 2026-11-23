import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_agv_description = get_package_share_directory('agv_description')
    pkg_agv_sim = get_package_share_directory('agv_sim')

    # Simulation Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    gui = LaunchConfiguration('gui', default='false')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    z_pose = LaunchConfiguration('z_pose', default='0.05')
    publish_odom_tf = LaunchConfiguration('publish_odom_tf', default='true')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic', default='cmd_vel')
    odom_topic = LaunchConfiguration('odom_topic', default='odom')
    use_realism = LaunchConfiguration('use_realism', default='false')
    use_static_map_odom = LaunchConfiguration('use_static_map_odom', default='true')

    world_path = os.path.join(pkg_agv_sim, 'worlds', 'warehouse.world')
    xacro_path = os.path.join(pkg_agv_description, 'urdf', 'agv.urdf.xacro')

    # 1. Start Gazebo Server & Client
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_path, 'verbose': 'true', 'gui': gui}.items()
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

    # 4. Spawn Robot into Gazebo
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
            '-z', z_pose
        ]
    )

    # 5. Sim-to-Real Physics & Power Realism Node (Optional, OFF by default for Assignment #02)
    sim_realism_node = Node(
        package='agv_sim',
        executable='sim_realism_node.py',
        name='sim_realism_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_realism)
    )

    # 6. Static transform map -> odom (simulation assumption for Assignment #02 compliance)
    static_map_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_odom_broadcaster',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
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
        DeclareLaunchArgument('use_realism', default_value='false', description='Enable sim_realism_node (optional)'),
        DeclareLaunchArgument('use_static_map_odom', default_value='true', description='Publish static map->odom identity transform'),
        gazebo,
        robot_state_publisher,
        spawn_entity,
        sim_realism_node,
        static_map_odom_tf
    ])
