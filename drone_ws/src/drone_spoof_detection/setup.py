import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'drone_spoof_detection'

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
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='PX4 SITL telemetry to ROS 2 and MQTT with IMU dead-reckoning GPS-spoofing detection.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'spoof_detector = drone_spoof_detection.spoof_detector_node:main',
            'gps_spoof_injector = drone_spoof_detection.gps_spoof_injector:main',
            'mqtt_telemetry_bridge = drone_spoof_detection.mqtt_telemetry_bridge:main',
            'mission = drone_spoof_detection.mission:main',
        ],
    },
)
