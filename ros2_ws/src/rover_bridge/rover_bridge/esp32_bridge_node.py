#!/usr/bin/env python3
"""
ESP32 bridge node: owns the serial port and publishes

  /wheel_states      sensor_msgs/JointState   50 Hz   wheel angle (rad, continuous) + rate (rad/s)
  /imu/data_raw      sensor_msgs/Imu          200 Hz  raw accel + gyro, no orientation, no bias removal
  /imu/temperature   sensor_msgs/Temperature  200 Hz  MPU6050 die temperature (for bias vs temperature)

Replaces wheel_odometry_node.py. Two nodes can't share /dev/ttyUSB0, so
encoders and IMU come through this single node.

Timestamps: every message is stamped with the ESP32 read time mapped onto
the host clock (protocol.ClockSync), not the host arrival time. IMU stamps
also have the MPU6050 DLPF group delay subtracted.

Run:
    ros2 launch rover_bridge bridge.launch.py
or
    ros2 run rover_bridge esp32_bridge --ros-args -p serial_port:=/dev/ttyUSB0
"""

import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, Temperature
import serial

from rover_bridge.protocol import (
    ChecksumError, ClockSync, EncoderSample, ImuSample, MicrosUnwrapper,
    StatusLine, parse_line,
)

G = 9.80665


class Esp32BridgeNode(Node):
    def __init__(self):
        super().__init__('esp32_bridge')

        p = self.declare_parameter
        p('serial_port', '/dev/ttyUSB0')
        p('baud_rate', 921600)
        p('counts_per_rev', 5600)            # verify with the one-turn wheel check (handoff 9.4)
        p('left_joint', 'wheel_left_joint')  # M1; confirm against physical wiring
        p('right_joint', 'wheel_right_joint')  # M2
        p('imu_frame_id', 'imu_link')
        p('accel_range_g', 4)                # must match firmware ACCEL_FS_VAL
        p('gyro_range_dps', 500)             # must match firmware GYRO_FS_VAL
        p('imu_filter_delay_s', 0.0048)      # MPU6050 DLPF_CFG=3 gyro delay, datasheet reg 26
        # Placeholder white noise per sample, from datasheet noise density x sqrt(bandwidth).
        # Real MPU6050 boards are usually worse. Replace with your Allan variance numbers.
        p('gyro_noise_std', 5.7e-4)          # rad/s
        p('accel_noise_std', 0.026)          # m/s^2
        p('clock_sync_window_s', 10.0)

        gp = lambda n: self.get_parameter(n).value
        self.port = gp('serial_port')
        self.baud = gp('baud_rate')
        self.rad_per_count = 2.0 * math.pi / gp('counts_per_rev')
        self.joint_names = [gp('left_joint'), gp('right_joint')]
        self.imu_frame = gp('imu_frame_id')
        self.accel_scale = G * gp('accel_range_g') / 32768.0
        self.gyro_scale = math.radians(gp('gyro_range_dps')) / 32768.0
        self.imu_delay_ns = int(gp('imu_filter_delay_s') * 1e9)
        gv = gp('gyro_noise_std') ** 2
        av = gp('accel_noise_std') ** 2
        self.gyro_cov = [gv, 0.0, 0.0, 0.0, gv, 0.0, 0.0, 0.0, gv]
        self.accel_cov = [av, 0.0, 0.0, 0.0, av, 0.0, 0.0, 0.0, av]

        sensor_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                                history=HistoryPolicy.KEEP_LAST)
        self.wheel_pub = self.create_publisher(JointState, '/wheel_states', sensor_qos)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', sensor_qos)
        self.temp_pub = self.create_publisher(Temperature, '/imu/temperature', sensor_qos)

        self.unwrap = MicrosUnwrapper()
        self.sync = ClockSync(gp('clock_sync_window_s'))
        self._reset_encoder_state()
        self.cum_angle = [0.0, 0.0]   # kept across ESP32 resets, so positions stay continuous

        self.stats = {'enc': 0, 'imu': 0, 'bad': 0, 'checksum': 0, 'resets': 0}
        self.create_timer(5.0, self._report_stats)

        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.5)
        except serial.SerialException as e:
            self.get_logger().error(
                f'Could not open {self.port}: {e}. Check the port name '
                f'(ls /dev/ttyUSB* /dev/ttyACM*) and that no serial monitor has it open.')
            raise
        self.ser.reset_input_buffer()

        self._stop = False
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f'ESP32 bridge reading {self.port} at {self.baud} baud')

    # ------------------------------------------------------------------ state
    def _reset_encoder_state(self):
        self.last_enc_t = None
        self.last_counts = None

    def _on_esp_reset(self, why: str):
        self.stats['resets'] += 1
        self.get_logger().warn(
            f'ESP32 reset detected ({why}). Re-baselining encoders and clock sync. '
            f'If this happens when the motors start, suspect a brownout (handoff 7: '
            f'220uF across VM/GND).')
        self.unwrap.reset()
        self.sync.reset()
        self._reset_encoder_state()

    # ------------------------------------------------------------------ io
    def _read_loop(self):
        while not self._stop and rclpy.ok():
            try:
                raw = self.ser.readline()
            except serial.SerialException as e:
                self.get_logger().error(f'Serial read error: {e}')
                break
            host_ns = self.get_clock().now().nanoseconds
            if not raw:
                continue
            try:
                sample = parse_line(raw.decode('ascii', errors='replace'))
            except ChecksumError:
                self.stats['checksum'] += 1
                continue
            except ValueError:
                self.stats['bad'] += 1   # boot ROM noise after a reset lands here
                continue
            self._handle(sample, host_ns)

    def _handle(self, s, host_ns: int):
        if isinstance(s, StatusLine):
            if s.text.startswith('boot'):
                self._on_esp_reset('boot message')
            level = self.get_logger().warn if 'fail' in s.text or 'lost' in s.text \
                else self.get_logger().info
            if s.text.startswith('stat'):
                self.get_logger().debug(f'ESP32: {s.text}')
            else:
                level(f'ESP32: {s.text}')
            return

        t_us, reset = self.unwrap.update(s.t_us)
        if reset:
            self._on_esp_reset('timestamp went backwards')
            t_us, _ = self.unwrap.update(s.t_us)
        self.sync.update(t_us, host_ns)

        if isinstance(s, EncoderSample):
            self._handle_encoders(s, t_us)
        elif isinstance(s, ImuSample):
            self._handle_imu(s, t_us)

    # ------------------------------------------------------------------ encoders
    def _handle_encoders(self, s: EncoderSample, t_us: int):
        counts = (s.count_m1, s.count_m2)
        if self.last_enc_t is None:
            self.last_enc_t, self.last_counts = t_us, counts
            return
        dt = (t_us - self.last_enc_t) * 1e-6
        if dt <= 0.0:
            return
        d_angle = [(counts[i] - self.last_counts[i]) * self.rad_per_count for i in range(2)]
        for i in range(2):
            self.cum_angle[i] += d_angle[i]

        msg = JointState()
        msg.header.stamp = Time(nanoseconds=self.sync.to_host_ns(t_us)).to_msg()
        msg.name = self.joint_names
        msg.position = list(self.cum_angle)
        msg.velocity = [d / dt for d in d_angle]
        self.wheel_pub.publish(msg)
        self.stats['enc'] += 1
        self.last_enc_t, self.last_counts = t_us, counts

    # ------------------------------------------------------------------ imu
    def _handle_imu(self, s: ImuSample, t_us: int):
        stamp = Time(nanoseconds=self.sync.to_host_ns(t_us) - self.imu_delay_ns).to_msg()

        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance[0] = -1.0   # no orientation estimate
        msg.angular_velocity.x = s.gx * self.gyro_scale
        msg.angular_velocity.y = s.gy * self.gyro_scale
        msg.angular_velocity.z = s.gz * self.gyro_scale
        msg.angular_velocity_covariance = self.gyro_cov
        msg.linear_acceleration.x = s.ax * self.accel_scale
        msg.linear_acceleration.y = s.ay * self.accel_scale
        msg.linear_acceleration.z = s.az * self.accel_scale
        msg.linear_acceleration_covariance = self.accel_cov
        self.imu_pub.publish(msg)

        t = Temperature()
        t.header = msg.header
        t.temperature = s.temp / 340.0 + 36.53   # MPU6050 register map, TEMP_OUT
        self.temp_pub.publish(t)
        self.stats['imu'] += 1

    # ------------------------------------------------------------------ misc
    def _report_stats(self):
        st = self.stats
        self.get_logger().info(
            f"last 5 s: enc {st['enc'] / 5:.0f} Hz, imu {st['imu'] / 5:.0f} Hz, "
            f"checksum errors {st['checksum']}, bad lines {st['bad']}, resets {st['resets']}")
        if st['checksum'] > 5:
            self.get_logger().warn('Checksum errors climbing: try 460800 baud on both sides.')
        if st['imu'] == 0 and st['enc'] > 0:
            self.get_logger().warn('Encoders streaming but no IMU data: check ESP32 status lines.')
        for k in st:
            st[k] = 0

    def destroy_node(self):
        self._stop = True
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if getattr(self, 'ser', None) is not None and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
