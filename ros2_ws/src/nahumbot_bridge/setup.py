from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'nahumbot_bridge'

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
    description='Puente FastAPI/WebSocket entre la interfaz web actual y ROS 2.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'web_bridge_node = nahumbot_bridge.web_bridge_node:main',
        ],
    },
)
