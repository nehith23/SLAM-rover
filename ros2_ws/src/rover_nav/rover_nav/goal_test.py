#!/usr/bin/env python3
"""
S4 test, simulation only. Start nav.launch.py with sim:=true on a saved map, then:

    ros2 run rover_nav goal_test

Sends four goals round the room. On the way to the third it reads Nav2's plan and drops a box
that is not on the map right on that line. Scores where the rover really stopped and how close it came to anything.
Saves nav_run.png in the current folder.
"""
import math
import os
import subprocess
import sys

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter

from rover_slam.room_truth import distance_to_obstacles, footprints

START = (0.2, -0.6, math.pi)
# World x, y, heading
GOALS = [(1.7, -0.2, math.pi / 2), (1.5, 1.0, math.pi), (-1.6, 0.95, -math.pi / 2), (0.2, -0.6, math.pi)]
BOX_GOAL = 2                       # dropped during this leg, once the rover has moved this far:
BOX_AFTER = 0.3
BOX_AHEAD = 0.8
BOX_HALF = 0.11
OUTLINE = [(x, y) for x in np.linspace(-0.150, 0.032, 8) for y in (-0.075, 0.075)] + \
          [(x, y) for x in (-0.150, 0.032) for y in np.linspace(-0.075, 0.075, 6)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def to_world(x, y):
    c, s = math.cos(START[2]), math.sin(START[2])
    return START[0] + x * c - y * s, START[1] + x * s + y * c


def to_map(x, y, a):
    dx, dy = x - START[0], y - START[1]
    c, s = math.cos(START[2]), math.sin(START[2])
    return dx * c + dy * s, -dx * s + dy * c, wrap(a - START[2])


class GoalTest(Node):
    def __init__(self):
        super().__init__('goal_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.truth = None
        self.path = []             # x, y, yaw, leg
        self.leg = 0
        self.plan = None
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_subscription(Odometry, '/sim/ground_truth', self.on_truth, 50)

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.truth = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        self.path.append(self.truth + (self.leg,))

    def on_plan(self, m):
        self.plan = (self.leg, [to_world(q.pose.position.x, q.pose.position.y) for q in m.poses])

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, goal, on_tick=lambda: None, limit=120.0):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        x, y, a = to_map(*goal)
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        sent = self.client.send_goal_async(g)
        rclpy.spin_until_future_complete(self, sent)
        handle = sent.result()
        if not handle.accepted:
            return False
        result, t0 = handle.get_result_async(), self.now_s()
        while not result.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            on_tick()
            if self.now_s() - t0 > limit:
                handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, result, timeout_sec=20.0)
                return False
        return result.result().status == GoalStatus.STATUS_SUCCEEDED


def main(args=None):
    rclpy.init(args=args)
    n = GoalTest()
    print('Waiting for Nav2...', flush=True)
    if not n.client.wait_for_server(timeout_sec=120.0):
        print('Nav2 did not start. Look for errors in the launch terminal.')
        sys.exit(1)
    while n.truth is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    if math.hypot(n.truth[0] - START[0], n.truth[1] - START[1]) > 0.05:
        print('The rover has already moved. Restart the launch first.')
        sys.exit(1)

    room = footprints(os.path.join(get_package_share_directory('rover_sim'), 'worlds', 'room.sdf'))
    box = []
    box_from = [0]
    old_plan = []

    def drop_box():
        leg = [p for p in n.path if p[3] == BOX_GOAL]
        if box or not leg:
            return
        x, y, _ = n.truth
        if math.hypot(x - leg[0][0], y - leg[0][1]) < BOX_AFTER or not n.plan or n.plan[0] != BOX_GOAL:
            return
        pts = np.array(n.plan[1])
        pts = pts[int(np.argmin(np.hypot(pts[:, 0] - x, pts[:, 1] - y))):]
        along = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
        if along[-1] < BOX_AHEAD + 0.6:
            return
        bx, by = (float(v) for v in pts[int(np.searchsorted(along, BOX_AHEAD))])
        old_plan.append(pts)
        box.append((bx, by, 0.0, BOX_HALF, BOX_HALF, False))
        box_from[0] = len(n.path)
        subprocess.Popen(['ros2', 'run', 'ros_gz_sim', 'create', '-name', 'surprise_box',
                          '-file', os.path.join(get_package_share_directory('rover_nav'), 'models', 'surprise_box.sdf'),
                          '-x', str(bx), '-y', str(by), '-z', '0.11'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print(f'  dropped a box on the plan, {BOX_AHEAD} m ahead, at ({bx:.2f}, {by:.2f})', flush=True)

    ok, stops = True, []
    for i, goal in enumerate(GOALS):
        n.leg = i
        reached = n.go(goal, drop_box if i == BOX_GOAL else (lambda: None))
        t0 = n.now_s()
        while n.now_s() - t0 < 0.5:
            rclpy.spin_once(n, timeout_sec=0.05)
        x, y, a = n.truth
        d, da = math.hypot(x - goal[0], y - goal[1]), math.degrees(wrap(a - goal[2]))
        good = reached and d < 0.12
        ok &= good
        stops.append((x, y))
        print(f"{'PASS' if good else 'FAIL'}  goal {i + 1}: stopped {d * 1000:.0f} mm and {abs(da):.1f} deg from it"
              + ('' if reached else ', and Nav2 gave up'), flush=True)

    p = np.array(n.path)[::5]
    ids = np.arange(len(n.path))[::5]
    clear = np.full(len(p), np.inf)
    box_clear = np.inf
    for ox, oy in OUTLINE:
        wx = p[:, 0] + ox * np.cos(p[:, 2]) - oy * np.sin(p[:, 2])
        wy = p[:, 1] + ox * np.sin(p[:, 2]) + oy * np.cos(p[:, 2])
        clear = np.minimum(clear, distance_to_obstacles(wx, wy, room))
        if box:
            after = ids >= box_from[0]
            d = distance_to_obstacles(wx[after], wy[after], box)
            clear[after] = np.minimum(clear[after], d)
            box_clear = min(box_clear, float(d.min()))
    good = clear.min() > 0.0 and bool(box)
    ok &= good
    print(f"{'PASS' if good else 'FAIL'}  closest the rover's body came to anything: {clear.min() * 1000:.0f} mm, "
          + (f'to the box: {box_clear * 1000:.0f} mm' if box else 'but the box was never dropped'))

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle, Rectangle
        from matplotlib.transforms import Affine2D
        fig, ax = plt.subplots(figsize=(9, 7.6))
        for k, (x, y, a, hx, hy, circle) in enumerate(room + box):
            new = k >= len(room)
            kw = dict(fc='#e8590c' if new else '#495057', ec='none', label='Box not on the map' if new else None)
            ax.add_patch(Circle((x, y), hx, **kw) if circle else
                         Rectangle((-hx, -hy), 2 * hx, 2 * hy,
                                   transform=Affine2D().rotate(a).translate(x, y) + ax.transData, **kw))
        if old_plan:
            ax.plot(*old_plan[0].T, color='#e8590c', lw=2, ls=':', label='Plan before the box')
        ax.plot(p[:, 0], p[:, 1], color='#1f6feb', lw=2, label='Path driven')
        ax.plot(*zip(*[g[:2] for g in GOALS]), 'o', ms=16, mfc='none', mec='#2f9e44', mew=2, label='Goal')
        for i, g in enumerate(GOALS):
            ax.annotate(str(i + 1), g[:2], textcoords='offset points', xytext=(11, 9), color='#2f9e44', weight='bold')
        ax.set(xlim=(-2.62, 2.62), ylim=(-2.12, 2.12), aspect='equal', xlabel='x (m)', ylabel='y (m)',
               title='Nav2 in simulation: four goals and one surprise obstacle')
        ax.legend(loc='upper center', bbox_to_anchor=(.5, -.09), ncol=4, frameon=False)
        fig.tight_layout()
        fig.savefig('nav_run.png', dpi=150)
        print('Saved nav_run.png')
    except ImportError:
        print('Install python3-matplotlib for nav_run.png')
    print('All good.' if ok else 'Something failed, see above.')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
