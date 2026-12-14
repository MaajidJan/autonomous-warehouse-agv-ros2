from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'agv_docking'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maajid Jan',
    maintainer_email='dev@agv.internal',
    description='Flexible visual servoing docking system using ArUco fiducials and closed-loop alignment for Autonomous Warehouse AGV',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_dock_node = agv_docking.aruco_dock_node:main',
            'agv_cargo_node = agv_docking.agv_cargo_node:main',
            'station_conveyor_plc = agv_docking.station_conveyor_plc:main',
        ],
    },
)

