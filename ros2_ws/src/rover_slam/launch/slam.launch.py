"""
Rover plus RTAB-Map.

    ros2 launch rover_slam slam.launch.py sim:=true
    ros2 launch rover_slam slam.launch.py sim:=true gui:=false            # RViz only
    ros2 launch rover_slam slam.launch.py sim:=true new_map:=false        # carry on with the last map
    ros2 launch rover_slam slam.launch.py sim:=true localize:=true        # use the last map, do not change it

localize:=true assumes the rover starts where the mapping run started. If it does not, it must
see a mapped place before its position is right.

    ros2 launch rover_slam slam.launch.py sim:=true mono_depth:=true      # learned depth, needs rover_depth's setup

Without mono_depth the depth is Gazebo's, which is perfect and which the real rover does not have.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rover_slam')
    cfg = LaunchConfiguration
    sim_time = {'use_sim_time': ParameterValue(cfg('sim'), value_type=bool)}

    def by_depth(mono, perfect):
        return ParameterValue(PythonExpression(
            ["'", mono, "' if '", cfg('mono_depth'), "' == 'true' else '", perfect, "'"]), value_type=str)

    # Learned depth gets worse quickly with distance. Mapping obstacles only within 2 m, and asking for
    # more evidence per cell, took good wall cells from 68 to 83 % and stray ones from 131 to 13.
    grid = {'Grid/RangeMax': by_depth('2.0', '3.0'), 'GridGlobal/ProbHit': by_depth('0.65', '0.7')}

    def rtabmap(when, args, extra=None):
        return Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
            parameters=[os.path.join(share, 'config', 'rtabmap.yaml'), sim_time,
                        {'database_path': cfg('database')}, grid, extra or {}],
            remappings=[('rgb/image', '/camera/image_raw'),
                        ('rgb/camera_info', '/camera/camera_info'),
                        ('depth/image', cfg('depth_topic')),
                        ('map', '/map')],
            arguments=args + ['--ros-args', '--log-level', 'rtabmap:=warn'],
            condition=IfCondition(PythonExpression(when)))

    return LaunchDescription([
        DeclareLaunchArgument('sim', description='true for Gazebo, false for the real rover'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('world', default_value='room'),
        DeclareLaunchArgument('mono_depth', default_value='false', description='true estimates depth from the camera'),
        DeclareLaunchArgument('depth_backend', default_value='depth_anything'),
        DeclareLaunchArgument('depth_python', default_value=os.path.expanduser('~/rover_depth_env/bin/python')),
        DeclareLaunchArgument('depth_topic', default_value=PythonExpression([
            "'/camera/depth_mono/image_raw' if '", cfg('mono_depth'), "' == 'true' else '/camera/depth/image_raw'"])),
        DeclareLaunchArgument('new_map', default_value='true', description='true wipes the previous map'),
        DeclareLaunchArgument('localize', default_value='false', description='true keeps the last map fixed'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(share, 'rviz', 'slam.rviz')),
        DeclareLaunchArgument('database', default_value=os.path.expanduser('~/.ros/rover_map.db')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('rover_localization'), 'launch', 'rover.launch.py')),
            launch_arguments={'sim': cfg('sim'), 'gui': cfg('gui'), 'world': cfg('world')}.items()),
        # Runs under another Python, the one that has torch
        ExecuteProcess(
            cmd=[cfg('depth_python'), '-m', 'rover_depth.depth_node', '--ros-args', '--params-file',
                 os.path.join(get_package_share_directory('rover_depth'), 'config', 'depth.yaml'),
                 '-p', ['use_sim_time:=', cfg('sim')], '-p', ['backend:=', cfg('depth_backend')]],
            output='screen', condition=IfCondition(cfg('mono_depth'))),
        rtabmap(["'", cfg('localize'), "' != 'true' and '", cfg('new_map'), "' == 'true'"], ['--delete_db_on_start']),
        rtabmap(["'", cfg('localize'), "' != 'true' and '", cfg('new_map'), "' != 'true'"], []),
        rtabmap(["'", cfg('localize'), "' == 'true'"], [],
                {'Mem/IncrementalMemory': 'false', 'Mem/InitWMWithAllNodes': 'true', 'RGBD/StartAtOrigin': 'true'}),
        Node(package='rviz2', executable='rviz2', arguments=['-d', cfg('rviz_config')],
             parameters=[sim_time], output='log', condition=IfCondition(cfg('rviz'))),
    ])
