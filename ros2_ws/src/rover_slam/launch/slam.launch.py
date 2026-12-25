"""
Rover plus RTAB-Map.

    ros2 launch rover_slam slam.launch.py sim:=true
    ros2 launch rover_slam slam.launch.py sim:=true gui:=false            # RViz only
    ros2 launch rover_slam slam.launch.py sim:=true new_map:=false        # carry on with the last map

depth_topic picks the depth source. /camera/depth/image_raw is Gazebo's perfect depth.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rover_slam')
    cfg = LaunchConfiguration
    sim_time = {'use_sim_time': ParameterValue(cfg('sim'), value_type=bool)}

    def rtabmap(condition, args):
        return Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
            parameters=[os.path.join(share, 'config', 'rtabmap.yaml'), sim_time,
                        {'database_path': cfg('database')}],
            remappings=[('rgb/image', '/camera/image_raw'),
                        ('rgb/camera_info', '/camera/camera_info'),
                        ('depth/image', cfg('depth_topic')),
                        ('map', '/map')],
            arguments=args + ['--ros-args', '--log-level', 'rtabmap:=warn'],
            condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('sim', description='true for Gazebo, false for the real rover'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('world', default_value='room'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('new_map', default_value='true', description='true wipes the previous map'),
        DeclareLaunchArgument('database', default_value=os.path.expanduser('~/.ros/rover_map.db')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('rover_localization'), 'launch', 'rover.launch.py')),
            launch_arguments={'sim': cfg('sim'), 'gui': cfg('gui'), 'world': cfg('world')}.items()),
        rtabmap(IfCondition(cfg('new_map')), ['--delete_db_on_start']),
        rtabmap(UnlessCondition(cfg('new_map')), []),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'rviz', 'slam.rviz')],
             parameters=[sim_time], output='log', condition=IfCondition(cfg('rviz'))),
    ])
