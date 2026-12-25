#!/usr/bin/env python3
"""
/wheel_states (JointState) in, /wheel/odom (Odometry) out.

The EKF uses only the velocities. The pose is wheels alone, kept for comparison.
It publishes no transform: odom -> base_footprint belongs to the EKF.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from rover_localization.odometry_math import body_motion, integrate


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        p = self.declare_parameter
        self.radius = p('wheel_radius', 0.030).value
        self.track = p('track_width', 0.142).value
        self.joints = [p('left_joint', 'wheel_left_joint').value, p('right_joint', 'wheel_right_joint').value]
        self.var_vx = p('vx_std', 0.01).value ** 2
        self.var_wz = p('yaw_rate_std', 0.1).value ** 2
        self.prev = None
        self.pose = (0.0, 0.0, 0.0)
        self.pub = self.create_publisher(Odometry, '/wheel/odom', 20)
        self.create_subscription(JointState, '/wheel_states', self.on_wheels, 50)

    def on_wheels(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        try:
            pos = [m.position[m.name.index(j)] for j in self.joints]
        except ValueError:
            self.get_logger().warn(f'/wheel_states has no {self.joints}', throttle_duration_sec=5.0)
            return
        prev, self.prev = self.prev, (t, pos)
        if prev is None or not 0.0 < t - prev[0] < 1.0:
            return
        dt = t - prev[0]
        ds, dyaw = body_motion(pos[0] - prev[1][0], pos[1] - prev[1][1], self.radius, self.track)
        self.pose = integrate(*self.pose, ds, dyaw)

        o = Odometry()
        o.header.stamp = m.header.stamp
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.pose[0], self.pose[1]
        o.pose.pose.orientation.z = math.sin(self.pose[2] / 2)
        o.pose.pose.orientation.w = math.cos(self.pose[2] / 2)
        o.twist.twist.linear.x = ds / dt
        o.twist.twist.angular.z = dyaw / dt
        cov = [0.0] * 36
        cov[0] = cov[7] = self.var_vx
        cov[14] = cov[21] = cov[28] = 1e6
        cov[35] = self.var_wz
        o.twist.covariance = cov
        o.pose.covariance = [1e6 if i % 7 == 0 else 0.0 for i in range(36)]
        self.pub.publish(o)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
