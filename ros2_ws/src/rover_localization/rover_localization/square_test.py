#!/usr/bin/env python3
"""
S2 acceptance test, simulation only. Start with world:=open, then:

    ros2 run rover_localization square_test

Drives a 3 m square steered by the EKF estimate alone, then scores the EKF and the
wheels-only odometry against Gazebo's true pose. Saves square_test.png and square_test.csv
in the current folder.
"""
import csv
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

from rover_localization.odometry_math import wrap

SOURCES = {'truth': '/sim/ground_truth', 'ekf': '/odometry/filtered', 'wheels': '/wheel/odom'}


class SquareTest(Node):
    def __init__(self):
        super().__init__('square_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.side = float(self.declare_parameter('side', 3.0).value)
        self.speed = float(self.declare_parameter('speed', 0.2).value)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.raw, self.origin, self.log = {}, {}, []
        for name, topic in SOURCES.items():
            self.create_subscription(Odometry, topic, lambda m, n=name: self.on_odom(n, m), 50)

    def on_odom(self, name, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.raw[name] = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        if self.origin and name == 'truth':
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.log.append([t] + [v for n in SOURCES for v in self.rel(n)])

    def rel(self, name):
        """Pose measured from where the test started."""
        x, y, a = self.raw[name]
        x0, y0, a0 = self.origin[name]
        dx, dy = x - x0, y - y0
        return (dx * math.cos(a0) + dy * math.sin(a0), -dx * math.sin(a0) + dy * math.cos(a0), wrap(a - a0))

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def step(self, v=0.0, w=0.0):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self.cmd.publish(m)
        rclpy.spin_once(self, timeout_sec=0.05)
        for _ in range(30):
            rclpy.spin_once(self, timeout_sec=0.0)

    def wait(self, seconds):
        t0 = self.now_s()
        while self.now_s() - t0 < seconds:
            self.step()

    def turn_to(self, heading):
        while True:
            e = wrap(heading - self.rel('ekf')[2])
            if abs(e) < math.radians(0.3):
                break
            self.step(0.0, max(0.08, min(1.0, 2.0 * abs(e))) * math.copysign(1, e))
        self.wait(0.7)

    def drive_to(self, gx, gy, heading):
        while True:
            x, y, a = self.rel('ekf')
            dx, dy = gx - x, gy - y
            ahead = dx * math.cos(heading) + dy * math.sin(heading)
            side = -dx * math.sin(heading) + dy * math.cos(heading)
            if ahead < 0.005:
                break
            w = 2.0 * wrap(heading - a) + 3.0 * side
            self.step(min(self.speed, max(0.03, 1.0 * ahead)), max(-0.6, min(0.6, w)))
        self.wait(0.7)


def main(args=None):
    rclpy.init(args=args)
    n = SquareTest()
    for _ in range(1200):
        rclpy.spin_once(n, timeout_sec=0.05)
        if len(n.raw) == 3:
            break
    else:
        print(f'Missing data: {[SOURCES[k] for k in SOURCES if k not in n.raw]}. Is the launch running?')
        sys.exit(1)

    n.wait(3.0)                       # stand still so the gyro offset is measured
    n.origin = dict(n.raw)
    s = n.side
    for i, (gx, gy) in enumerate([(s, 0), (s, s), (0, s), (0, 0)]):
        h = wrap(i * math.pi / 2)
        n.turn_to(h)
        n.drive_to(gx, gy, h)
        print(f'side {i + 1} of 4 done', flush=True)
    n.turn_to(0.0)
    n.wait(1.0)

    length = 4 * s
    tx, ty, ta = n.rel('truth')
    print(f'\nDrove {length:.0f} m. True finish is {math.hypot(tx, ty) * 1000:.0f} mm from the start.')
    err = {}
    for name in ('ekf', 'wheels'):
        x, y, a = n.rel(name)
        err[name] = math.hypot(x - tx, y - ty)
        print(f'{name:>7}: position error {err[name] * 1000:6.0f} mm ({100 * err[name] / length:.2f} % of distance), '
              f'heading error {math.degrees(wrap(a - ta)):+.2f} deg')
    ok = err['ekf'] / length < 0.01
    print('PASS  EKF drift is under 1 %' if ok else 'FAIL  EKF drift is over 1 %')

    with open('square_test.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t'] + [f'{k}_{c}' for k in SOURCES for c in ('x', 'y', 'yaw')])
        w.writerows(n.log)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 7))
        for i, (label, style) in enumerate([('True path', dict(color='#222222', lw=5, alpha=.3)),
                                            ('EKF: wheels + gyro', dict(color='#1f6feb', lw=1.8)),
                                            ('Wheels only', dict(color='#d9480f', lw=1.8, ls='--'))]):
            ax.plot([r[1 + 3 * i] for r in n.log], [r[2 + 3 * i] for r in n.log], label=label, **style)
        ax.plot(0, 0, 'o', color='#222222')
        ax.annotate('start', (0, 0), textcoords='offset points', xytext=(8, 8))
        ax.set_aspect('equal')
        ax.set_xlabel('x (m)')
        ax.set_ylabel('y (m)')
        ax.set_title(f'{s:g} m square in simulation: EKF off by {err["ekf"] * 1000:.0f} mm, '
                     f'wheels only by {err["wheels"] * 1000:.0f} mm')
        ax.grid(alpha=.25)
        ax.legend(loc='center')
        fig.tight_layout()
        fig.savefig('square_test.png', dpi=150)
        print('Saved square_test.png and square_test.csv')
    except ImportError:
        print('Saved square_test.csv. Install python3-matplotlib for the plot.')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
