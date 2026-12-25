#!/usr/bin/env python3
"""
S0 and S1 acceptance test. Start the sim first, then:

    ros2 run rover_sim drive_check

Drives 1 m forward and turns one full circle on the spot, scores both against Gazebo's
true pose, and measures topic rates in sim time.
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState

WHEEL_R, TRACK = 0.030, 0.142


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class DriveCheck(Node):
    def __init__(self):
        super().__init__('drive_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pose = None
        self.yaw_total = 0.0
        self.wheels = None
        self.stamps = {}
        self.create_subscription(Odometry, '/sim/ground_truth', self.on_truth, 10)
        self.create_subscription(JointState, '/wheel_states', self.on_wheels, 50)
        for topic, typ in [('/imu/data_raw', Imu), ('/camera/image_raw', Image),
                           ('/camera/depth/image_raw', Image), ('/camera/camera_info', CameraInfo)]:
            # Reliable on purpose: best effort drops big images and would under-report the rate
            self.create_subscription(typ, topic, lambda m, t=topic: self.tick(t, m), 50)

    def tick(self, topic, m):
        self.stamps.setdefault(topic, []).append(sec(m.header.stamp))

    def on_wheels(self, m):
        self.tick('/wheel_states', m)
        self.wheels = list(m.position)

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        if self.pose:
            d = yaw - self.pose[2]
            self.yaw_total += math.atan2(math.sin(d), math.cos(d))
        self.pose = (p.x, p.y, yaw)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def drive(self, v, w, seconds):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        t0 = self.now_s()
        while self.now_s() - t0 < seconds:
            self.cmd.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            for _ in range(20):
                rclpy.spin_once(self, timeout_sec=0.0)

    def leg(self, v, w, seconds):
        p0, y0, w0 = self.pose, self.yaw_total, self.wheels
        self.drive(v, w, seconds)
        self.drive(0, 0, 1.5)
        p1, y1, w1 = self.pose, self.yaw_total, self.wheels
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        fwd = dx * math.cos(p0[2]) + dy * math.sin(p0[2])
        side = -dx * math.sin(p0[2]) + dy * math.cos(p0[2])
        dl, dr = ((w1[i] - w0[i]) * WHEEL_R for i in (0, 1))
        return fwd, side, math.degrees(y1 - y0), (dl + dr) / 2, math.degrees((dr - dl) / TRACK)


def main(args=None):
    rclpy.init(args=args)
    n = DriveCheck()
    for _ in range(600):
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.pose and n.wheels and n.now_s() > 0:
            break
    else:
        print('No data after 30 s. Is the sim running and not paused?')
        sys.exit(1)

    n.drive(0, 0, 1.0)
    n.stamps.clear()
    ok = True

    fwd, side, yaw, wd, _ = n.leg(0.2, 0.0, 5.0)
    good = abs(fwd - 1.0) < 0.05 and abs(side) < 0.02 and abs(yaw) < 2.0
    ok &= good
    print(f"{'PASS' if good else 'FAIL'}  straight: moved {fwd:.3f} m, {side * 1000:+.1f} mm sideways, {yaw:+.2f} deg. Wheels say {wd:.3f} m")

    fwd, side, yaw, _, wy = n.leg(0.0, 1.0, 2 * math.pi)
    shift = math.hypot(fwd, side)
    good = abs(yaw - 360) < 18 and shift < 0.03
    ok &= good
    print(f"{'PASS' if good else 'FAIL'}  turn: {yaw:.1f} deg, centre moved {shift * 1000:.1f} mm. Wheels say {wy:.1f} deg")

    for topic, want, tol in [('/wheel_states', 50, 1), ('/imu/data_raw', 200, 4), ('/camera/image_raw', 30, 4),
                             ('/camera/depth/image_raw', 30, 4), ('/camera/camera_info', 30, 4)]:
        s = n.stamps.get(topic, [])
        hz = (len(s) - 1) / (s[-1] - s[0]) if len(s) > 1 and s[-1] > s[0] else 0.0
        good = abs(hz - want) <= tol
        ok &= good
        print(f"{'PASS' if good else 'FAIL'}  {topic}: {hz:.1f} Hz in sim time (want about {want})")

    print('All good.' if ok else 'Something failed, see above.')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
