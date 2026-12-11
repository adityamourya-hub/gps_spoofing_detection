"""Project 3: PX4 SITL telemetry -> ROS 2 / MQTT, with IMU-dead-reckoning GPS-spoof detection.

Prerequisites (separate terminals):
    1) cd PX4-Autopilot && make px4_sitl gz_x500          # PX4 + Gazebo Harmonic quadcopter
    2) mosquitto -v                                         # MQTT broker (or any broker)
Then:
    ros2 launch drone_spoof_detection spoof_detection.launch.py attack:=drag
    ros2 run drone_spoof_detection mission                   # fly the box (MAVLink / MAVSDK)
    mosquitto_sub -t 'drones/#' -v                           # watch what the ground sees

attack:=none|jump|ramp|drag   (none -> detector reads the real GPS topic directly)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('drone_spoof_detection'), 'config', 'detector.yaml')
    attack = LaunchConfiguration('attack')
    attacking = PythonExpression(["'", attack, "' != 'none'"])
    gps_topic = PythonExpression([
        "'/fmu/out/vehicle_gps_position' if '", attack, "' == 'none' else '/spoof/vehicle_gps_position'"])

    # PX4 (uxrce_dds_client) <-UDP 8888-> MicroXRCEAgent <-DDS-> ROS 2
    agent = ExecuteProcess(cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'], output='screen',
                           condition=IfCondition(LaunchConfiguration('start_agent')))

    injector = Node(package='drone_spoof_detection', executable='gps_spoof_injector',
                    output='screen', parameters=[cfg, {'profile': attack}],
                    condition=IfCondition(attacking))

    detector = Node(package='drone_spoof_detection', executable='spoof_detector',
                    output='screen', parameters=[cfg, {'gps_topic': gps_topic}])

    bridge = Node(package='drone_spoof_detection', executable='mqtt_telemetry_bridge',
                  output='screen',
                  parameters=[cfg, {'mqtt_host': LaunchConfiguration('mqtt_host')}])

    return LaunchDescription([
        DeclareLaunchArgument('attack', default_value='drag'),
        DeclareLaunchArgument('start_agent', default_value='true'),
        DeclareLaunchArgument('mqtt_host', default_value='localhost'),
        agent, injector, detector, bridge,
    ])
