import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('rover_bridge'), 'config', 'bridge.yaml')
    port = LaunchConfiguration('serial_port')
    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        Node(
            package='rover_bridge',
            executable='esp32_bridge',
            name='esp32_bridge',
            parameters=[config, {'serial_port': port}],
            output='screen',
        ),
    ])
