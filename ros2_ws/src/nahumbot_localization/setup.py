from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'nahumbot_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='NahumBot Team',
    maintainer_email='dev@nahumbot.local',
    description='GPS, IMU/brujula (BerryGPS-IMU), LiDAR, SLAM y logger de trayectoria.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gps_node = nahumbot_localization.gps_node:main',
            'imu_node = nahumbot_localization.imu_node:main',
            'ldlidar_node = nahumbot_localization.ldlidar_node:main',
            'lidar_sim_node = nahumbot_localization.lidar_sim_node:main',
            'trajectory_logger_node = nahumbot_localization.trajectory_logger_node:main',
        ],
    },
)
