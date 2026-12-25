#!/usr/bin/env python3
"""
/imu/data_raw in, /imu/data out with the gyro's resting offset removed.

It learns the offset whenever the wheels have been still for a second, so keep the rover
still for about 2 s after start. Nothing is published until the first estimate exists:
an uncorrected MPU6050 can read several deg/s at rest, which is worse than no gyro.
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

from rover_localization.odometry_math import StillnessBias


class GyroBias(Node):
    def __init__(self):
        super().__init__('gyro_bias')
        p = self.declare_parameter
        self.est = StillnessBias(p('still_time_s', 1.0).value, p('min_samples', 200).value, p('window', 1000).value)
        self.prev_pos = None
        self.announced = False
        self.pub = self.create_publisher(Imu, '/imu/data', 50)
        self.create_subscription(JointState, '/wheel_states', self.on_wheels, 50)
        self.create_subscription(Imu, '/imu/data_raw', self.on_imu, 50)

    @staticmethod
    def sec(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def on_wheels(self, m):
        pos = list(m.position)
        # one encoder count is 0.0011 rad, so this allows a single count of flicker
        moving = self.prev_pos is not None and any(abs(a - b) > 0.0015 for a, b in zip(pos, self.prev_pos))
        self.prev_pos = pos
        self.est.wheels(self.sec(m.header.stamp), moving)

    def on_imu(self, m):
        w = m.angular_velocity
        b = self.est.gyro(self.sec(m.header.stamp), (w.x, w.y, w.z))
        if b is None:
            self.get_logger().info('Waiting for the rover to stand still to measure gyro offset',
                                   throttle_duration_sec=5.0)
            return
        if not self.announced:
            self.announced = True
            self.get_logger().info('Gyro offset (deg/s): ' + ', '.join(f'{math.degrees(v):+.3f}' for v in b))
        w.x -= b[0]
        w.y -= b[1]
        w.z -= b[2]
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = GyroBias()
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
