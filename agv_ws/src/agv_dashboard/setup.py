import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'agv_dashboard'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maajid Jan',
    maintainer_email='agv-dev@warehouse.industrial',
    description='All-in-One Industrial Mission Control Station and HMI Dashboard for Autonomous Warehouse AGV',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dashboard_node = agv_dashboard.dashboard_node:main',
        ],
    },
)

