"""
Starts Gazebo with the room and the rover, and publishes the same topics as the real robot.

    ros2 launch rover_sim sim.launch.py
    ros2 launch rover_sim sim.launch.py gui:=false        # no window, lighter
    ros2 launch rover_sim sim.launch.py world:=open       # bare floor, for square_test
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# Horizontal field of view in radians. The C270 calibration gives fx = 1428.8 at 1280 wide.
# Replace after recalibrating at 640x480 (handoff 9.2a).
CAM_HFOV = 0.842


def generate_launch_description():
    share = get_package_share_directory('rover_sim')
    bridge_yaml = os.path.join(get_package_share_directory('rover_bridge'), 'config', 'bridge.yaml')
    sim_time = {'use_sim_time': True}
    cfg = LaunchConfiguration

    robot = ParameterValue(Command(['xacro ', os.path.join(share, 'urdf', 'rover.urdf.xacro'),
                                    f' cam_hfov:={CAM_HFOV}']), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': PythonExpression([
                "'-r ' + ('' if '", cfg('gui'), "'.lower() == 'true' else '-s ') + '", os.path.join(share, 'worlds', ''), cfg('world'), ".sdf'"]),
            'gz_version': '6',
            'on_exit_shutdown': 'true',
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value='room', description='room, or open for the odometry test'),
        DeclareLaunchArgument('x', default_value='0.2'),
        DeclareLaunchArgument('y', default_value='-0.6'),
        DeclareLaunchArgument('yaw', default_value='3.14159'),
        gazebo,
        # Wheel transforms come from /wheel_states, exactly as they will on hardware.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[sim_time, {'robot_description': robot}],
             remappings=[('joint_states', '/wheel_states')]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'rover',
                        '-x', cfg('x'), '-y', cfg('y'), '-z', '0.002', '-Y', cfg('yaw')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[sim_time],
             arguments=[
                 '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                 '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                 '/sim/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
                 '/sim/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
                 '/sim/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                 '/sim/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                 '/sim/camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
                 '/sim/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
             ],
             remappings=[
                 ('/sim/camera/image', '/camera/image_raw'),
                 ('/sim/camera/depth_image', '/camera/depth/image_raw'),
             ]),
        Node(package='rover_sim', executable='sim_sensors', name='esp32_bridge', output='screen',
             parameters=[bridge_yaml, sim_time, {
                 'camera_hfov': CAM_HFOV,
                 # Faults the real robot will have. Both values are guesses, set them to 0 for a perfect robot.
                 'gyro_z_bias': 0.02,           # rad/s, about 1.1 deg/s
                 'wheel_mismatch': 0.005,       # left wheel reads 0.5 % long, 0.15 mm on a 30 mm radius
             }]),
    ])
