#!/usr/bin/env python3
"""
Wheel odometry publisher, host side.

Reads the ESP32's "<micros_at_read>,<countM1>,<countM2>\\n" serial stream
and publishes sensor_msgs/JointState on /wheel_states with per-wheel
angular position (radians, continuous, not wrapped) and angular velocity
(rad/s).

Deliberately publishes JointState here, not a full nav_msgs/Odometry.
Odometry needs wheel separation (track width) to turn per-wheel motion
into a body-frame pose, and that number doesn't exist yet, the deck
plate isn't finalized. This node publishes the raw per-wheel motion;
a separate differential-drive node converts that into Odometry once
the physical geometry is known. Don't guess a track width here to skip
that step, a wrong constant baked in now is worse than a missing step.

Run standalone for now:
    python3 wheel_odometry_node.py --ros-args -p serial_port:=/dev/ttyUSB0

Move into a proper ROS 2 package under ros2_ws/src once this is confirmed
working, this is deliberately a single runnable file until then.
"""

import math
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial


COUNTS_PER_REV = 5600  # 14 CPR at the motor shaft x4 quadrature x100 gear ratio
RADIANS_PER_COUNT = 2.0 * math.pi / COUNTS_PER_REV
MICROS_ROLLOVER = 2**32  # ESP32 micros() is a 32-bit counter, wraps ~every 71.6 min


class WheelOdometryNode(Node):
    def __init__(self):
        super().__init__('wheel_odometry_node')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)

        port = self.get_parameter('serial_port').get_parameter_value().string_value
        baud = self.get_parameter('baud_rate').get_parameter_value().integer_value

        self.publisher = self.create_publisher(JointState, '/wheel_states', 10)

        try:
            self.ser = serial.Serial(port, baud, timeout=1.0)
        except serial.SerialException as e:
            self.get_logger().error(
                f"Could not open serial port {port}: {e}. "
                f"Check the port name (ls /dev/ttyUSB* or /dev/ttyACM*) and that "
                f"nothing else, like Arduino IDE's Serial Monitor, has it open."
            )
            raise

        # Running state for delta computation between consecutive readings
        self._last_t_us = None
        self._last_count_m1 = 0
        self._last_count_m2 = 0
        self._cumulative_angle_m1 = 0.0
        self._cumulative_angle_m2 = 0.0

        self._stop = False
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(f"Wheel odometry node started, reading {port} at {baud} baud.")

    def _read_loop(self):
        """Reads serial lines as fast as they arrive and publishes immediately,
        rather than resampling on a fixed ROS timer, avoids adding aliasing
        or latency on top of the firmware's own timing."""
        while not self._stop and rclpy.ok():
            try:
                raw_line = self.ser.readline()
                if not raw_line:
                    continue  # timeout with no data, just loop again
                line = raw_line.decode('utf-8', errors='ignore').strip()
                if not line:
                    continue

                parts = line.split(',')
                if len(parts) != 3:
                    # Malformed line, e.g. a boot message after a reset. Skip it,
                    # don't crash the node over one bad line.
                    self.get_logger().debug(f"Skipping malformed line: {line!r}")
                    continue

                t_us = int(parts[0])
                count_m1 = int(parts[1])
                count_m2 = int(parts[2])

            except (ValueError, UnicodeDecodeError) as e:
                self.get_logger().debug(f"Skipping unparseable line: {e}")
                continue
            except serial.SerialException as e:
                self.get_logger().error(f"Serial read error: {e}")
                break

            self._process_reading(t_us, count_m1, count_m2)

    def _process_reading(self, t_us: int, count_m1: int, count_m2: int):
        if self._last_t_us is None:
            # First reading, nothing to compute a delta against yet.
            self._last_t_us = t_us
            self._last_count_m1 = count_m1
            self._last_count_m2 = count_m2
            return

        # Handle micros() rollover: if the new timestamp is smaller than the
        # last one, the 32-bit counter wrapped around during this interval.
        if t_us >= self._last_t_us:
            delta_t_us = t_us - self._last_t_us
        else:
            delta_t_us = (t_us + MICROS_ROLLOVER) - self._last_t_us

        delta_t = delta_t_us / 1_000_000.0

        if delta_t <= 0.0:
            # Shouldn't happen given the rollover handling above, but guard
            # against a divide-by-zero if it ever does.
            self._last_t_us = t_us
            self._last_count_m1 = count_m1
            self._last_count_m2 = count_m2
            return

        delta_count_m1 = count_m1 - self._last_count_m1
        delta_count_m2 = count_m2 - self._last_count_m2

        delta_angle_m1 = delta_count_m1 * RADIANS_PER_COUNT
        delta_angle_m2 = delta_count_m2 * RADIANS_PER_COUNT

        angular_velocity_m1 = delta_angle_m1 / delta_t
        angular_velocity_m2 = delta_angle_m2 / delta_t

        self._cumulative_angle_m1 += delta_angle_m1
        self._cumulative_angle_m2 += delta_angle_m2

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()  # host arrival time, for ROS message ordering only
        msg.name = ['wheel_left_joint', 'wheel_right_joint']  # confirm left/right assignment matches your physical wiring
        msg.position = [self._cumulative_angle_m1, self._cumulative_angle_m2]
        msg.velocity = [angular_velocity_m1, angular_velocity_m2]
        self.publisher.publish(msg)

        self._last_t_us = t_us
        self._last_count_m1 = count_m1
        self._last_count_m2 = count_m2

    def destroy_node(self):
        self._stop = True
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
