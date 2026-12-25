#!/usr/bin/env python3
"""
Stands in for esp32_bridge in simulation. Same topics, rates, frames and parameters:

  /wheel_states      sensor_msgs/JointState   50 Hz   angle rounded to whole encoder counts
  /imu/data_raw      sensor_msgs/Imu          200 Hz  noise and 16 bit rounding added
  /camera/camera_info  sensor_msgs/CameraInfo         intrinsics worked out from the field of view

Gazebo Fortress fills camera_info with fixed defaults (fx 277, cx 160) whatever the image
size, which would quietly bend every map. So only its timestamp is used.

It runs under the node name esp32_bridge and loads rover_bridge's own bridge.yaml, so
counts_per_rev, noise and ranges have one source of truth for sim and hardware.

Faults it adds: a constant gyro z bias, and a left wheel whose size is slightly off.
Not modelled: bias drift, wheel slip on bad floors, clock error, the MPU6050 filter delay, dropped lines.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Imu, JointState

from rover_sim.sensor_model import G, RateGate, pinhole, quantize_angle, quantize_imu


class SimSensorsNode(Node):
    def __init__(self):
        super().__init__('esp32_bridge')
        p = self.declare_parameter
        p('counts_per_rev', 5600)
        p('left_joint', 'wheel_left_joint')
        p('right_joint', 'wheel_right_joint')
        p('imu_frame_id', 'imu_link')
        p('accel_range_g', 4)
        p('gyro_range_dps', 500)
        p('gyro_noise_std', 5.7e-4)
        p('accel_noise_std', 0.026)
        p('encoder_rate_hz', 50.0)
        p('noise_seed', 1)
        p('camera_hfov', 0.842)
        p('gyro_z_bias', 0.0)
        p('wheel_mismatch', 0.0)

        def gp(n):
            return self.get_parameter(n).value

        self.cpr = gp('counts_per_rev')
        self.joints = [gp('left_joint'), gp('right_joint')]
        self.imu_frame = gp('imu_frame_id')
        self.accel_lsb = G * gp('accel_range_g') / 32768.0
        self.gyro_lsb = math.radians(gp('gyro_range_dps')) / 32768.0
        self.gyro_std = gp('gyro_noise_std')
        self.accel_std = gp('accel_noise_std')
        self.gyro_z_bias = gp('gyro_z_bias')
        self.wheel_scale = [1.0 + gp('wheel_mismatch'), 1.0]
        gv, av = self.gyro_std ** 2, self.accel_std ** 2
        self.gyro_cov = [gv, 0.0, 0.0, 0.0, gv, 0.0, 0.0, 0.0, gv]
        self.accel_cov = [av, 0.0, 0.0, 0.0, av, 0.0, 0.0, 0.0, av]
        self.rng = np.random.default_rng(gp('noise_seed'))

        self.gate = RateGate(int(1e9 / gp('encoder_rate_hz')))
        self.last_t = None
        self.last_counts = None

        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.wheel_pub = self.create_publisher(JointState, '/wheel_states', qos)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', qos)
        self.create_subscription(JointState, '/sim/joint_states', self.on_joints, qos)
        self.create_subscription(Imu, '/sim/imu', self.on_imu, qos)
        self.hfov = gp('camera_hfov')
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', qos)
        self.create_subscription(CameraInfo, '/sim/camera/camera_info', self.on_camera_info, qos)

    def on_joints(self, m: JointState):
        t = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        if not self.gate.ready(t):
            return
        try:
            counts = [quantize_angle(m.position[m.name.index(j)] * k, self.cpr)
                      for j, k in zip(self.joints, self.wheel_scale)]
        except ValueError:
            return
        prev_t, prev = self.last_t, self.last_counts
        self.last_t, self.last_counts = t, counts
        if prev_t is None or t <= prev_t:
            return
        k = 2.0 * math.pi / self.cpr
        dt = (t - prev_t) * 1e-9
        out = JointState()
        out.header.stamp = m.header.stamp
        out.name = self.joints
        out.position = [c * k for c in counts]
        out.velocity = [(c - q) * k / dt for c, q in zip(counts, prev)]
        self.wheel_pub.publish(out)

    def on_imu(self, m: Imu):
        n = self.rng.normal(size=6)
        out = Imu()
        out.header.stamp = m.header.stamp
        out.header.frame_id = self.imu_frame
        out.orientation_covariance[0] = -1.0      # no orientation, same as the real bridge
        w, a = m.angular_velocity, m.linear_acceleration
        out.angular_velocity.x = quantize_imu(w.x + n[0] * self.gyro_std, self.gyro_lsb)
        out.angular_velocity.y = quantize_imu(w.y + n[1] * self.gyro_std, self.gyro_lsb)
        out.angular_velocity.z = quantize_imu(w.z + self.gyro_z_bias + n[2] * self.gyro_std, self.gyro_lsb)
        out.linear_acceleration.x = quantize_imu(a.x + n[3] * self.accel_std, self.accel_lsb)
        out.linear_acceleration.y = quantize_imu(a.y + n[4] * self.accel_std, self.accel_lsb)
        out.linear_acceleration.z = quantize_imu(a.z + n[5] * self.accel_std, self.accel_lsb)
        out.angular_velocity_covariance = self.gyro_cov
        out.linear_acceleration_covariance = self.accel_cov
        self.imu_pub.publish(out)


    def on_camera_info(self, m: CameraInfo):
        fx, fy, cx, cy = pinhole(m.width, m.height, self.hfov)
        out = CameraInfo()
        out.header = m.header
        out.width, out.height = m.width, m.height
        out.distortion_model = 'plumb_bob'
        out.d = [0.0] * 5
        out.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        out.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        out.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SimSensorsNode()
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
