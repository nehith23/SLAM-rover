"""
Sensors plus odometry. One argument picks where the sensor data comes from:

    ros2 launch rover_localization rover.launch.py sim:=true
    ros2 launch rover_localization rover.launch.py sim:=true world:=open gui:=false
    ros2 launch rover_localization rover.launch.py sim:=false serial_port:=/dev/ttyUSB0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def share(pkg, *parts):
        return os.path.join(get_package_share_directory(pkg), *parts)

    cfg = LaunchConfiguration
    config = share('rover_localization', 'config', 'localization.yaml')
    sim_time = {'use_sim_time': ParameterValue(cfg('sim'), value_type=bool)}
    robot = ParameterValue(Command(['xacro ', share('rover_sim', 'urdf', 'rover.urdf.xacro')]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('sim', description='true for Gazebo, false for the real rover'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value='room'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),

        # Source: simulation
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share('rover_sim', 'launch', 'sim.launch.py')),
            launch_arguments={'gui': cfg('gui'), 'world': cfg('world')}.items(),
            condition=IfCondition(cfg('sim'))),
        # Source: hardware
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share('rover_bridge', 'launch', 'bridge.launch.py')),
            launch_arguments={'serial_port': cfg('serial_port')}.items(),
            condition=UnlessCondition(cfg('sim'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}],
             remappings=[('joint_states', '/wheel_states')],
             condition=UnlessCondition(cfg('sim'))),

        # Shared
        Node(package='rover_localization', executable='wheel_odometry', name='wheel_odometry',
             parameters=[config, sim_time], output='screen'),
        Node(package='rover_localization', executable='gyro_bias', name='gyro_bias',
             parameters=[config, sim_time], output='screen'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[config, sim_time], output='screen'),
    ])
