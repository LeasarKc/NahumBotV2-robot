from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'nahumbot_collector'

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
    description='Control del mecanismo de recoleccion (compuerta con servos).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'collector_node = nahumbot_collector.collector_node:main',
        ],
    },
)
