from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'nahumbot_vision'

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
    description='Captura de camara, deteccion de basura plastica y control visual.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node = nahumbot_vision.camera_node:main',
            'trash_detector_node = nahumbot_vision.trash_detector_node:main',
            'visual_servoing_node = nahumbot_vision.visual_servoing_node:main',
        ],
    },
)
