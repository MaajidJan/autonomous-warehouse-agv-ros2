import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_agv_sim = get_package_share_directory('agv_sim')
    pkg_agv_navigation = get_package_share_directory('agv_navigation')
    pkg_agv_perception = get_package_share_directory('agv_perception')
    pkg_agv_docking = get_package_share_directory('agv_docking')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # 1. Gazebo Warehouse Simulation & Kinematics Spawner
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_sim, 'launch', 'warehouse_simulation.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # 2. Sensor Fusion EKF Node (robot_localization)
    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv_navigation, 'launch', 'ekf.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation (Gazebo) clock'),
        sim_launch,
        ekf_launch
    ])

