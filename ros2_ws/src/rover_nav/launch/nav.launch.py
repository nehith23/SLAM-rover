"""
Everything: rover, EKF, RTAB-Map on the saved map, Nav2 and RViz.

    ros2 launch rover_nav nav.launch.py sim:=true

Run rover_slam's map_tour once first, it creates the map. Then use "2D Goal Pose" in RViz.
Add localize:=false to map and navigate at the same time, starting from an empty map.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rover_nav')
    cfg = LaunchConfiguration
    sim_time = {'use_sim_time': ParameterValue(cfg('sim'), value_type=bool)}

    def include(pkg, name, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), 'launch', name)),
            launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument('sim', description='true for Gazebo, false for the real rover'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('localize', default_value='true', description='false maps while navigating'),
        DeclareLaunchArgument('mono_depth', default_value='false', description='true estimates depth from the camera'),
        DeclareLaunchArgument('depth_backend', default_value='depth_anything'),
        DeclareLaunchArgument('depth_python', default_value=os.path.expanduser('~/rover_depth_env/bin/python')),
        DeclareLaunchArgument('depth_topic', default_value=PythonExpression([
            "'/camera/depth_mono/image_raw' if '", cfg('mono_depth'), "' == 'true' else '/camera/depth/image_raw'"])),

        include('rover_slam', 'slam.launch.py', {
            'sim': cfg('sim'), 'gui': cfg('gui'), 'rviz': cfg('rviz'), 'localize': cfg('localize'),
            'depth_topic': cfg('depth_topic'), 'mono_depth': cfg('mono_depth'),
            'depth_backend': cfg('depth_backend'), 'depth_python': cfg('depth_python'), 'rviz_config': os.path.join(share, 'rviz', 'nav.rviz')}),

        # Depth image to points, so Nav2 sees things that are not on the map
        Node(package='rtabmap_util', executable='point_cloud_xyz', name='depth_to_points', output='screen',
             parameters=[sim_time, {'decimation': 4, 'max_depth': 2.6, 'approx_sync': False}],
             remappings=[('depth/image', cfg('depth_topic')),
                         ('depth/camera_info', '/camera/camera_info'),
                         ('cloud', '/camera/points')]),

        include('nav2_bringup', 'navigation_launch.py', {
            'use_sim_time': cfg('sim'), 'params_file': os.path.join(share, 'config', 'nav2.yaml')}),
    ])
