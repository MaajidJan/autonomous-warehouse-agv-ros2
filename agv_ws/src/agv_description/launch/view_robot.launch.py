import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_agv_description = get_package_share_directory('agv_description')
    
    # Path to master xacro
    default_xacro_path = os.path.join(pkg_agv_description, 'urdf', 'agv.urdf.xacro')
    default_rviz_path = os.path.join(pkg_agv_description, 'config', 'model_preview.rviz')
    
    xacro_model = LaunchConfiguration('model')
    rviz_config = LaunchConfiguration('rvizconfig')
    
    # Process xacro into robot_description XML wrapped as String ParameterValue
    robot_description_content = ParameterValue(
        Command(['xacro ', xacro_model]),
        value_type=str
    )
    
    # Node: Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content}]
    )
    
    # Node: Joint State Publisher GUI
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )
    
    # Node: RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config]
    )
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value=default_xacro_path,
            description='Absolute path to robot URDF/Xacro file'
        ),
        DeclareLaunchArgument(
            'rvizconfig',
            default_value=default_rviz_path,
            description='Absolute path to RViz config file'
        ),
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])
