#!/usr/bin/env python3
"""
S3 test, simulation only. Start slam.launch.py with sim:=true, then:

    ros2 run rover_slam map_tour

Drives a fixed loop round the furnished room, steered by the SLAM pose, looking around at
each corner. Then it scores the map against the real room and saves, in the current folder:
    room_map.pgm, room_map.yaml   the map, ready for Nav2
    room_map.png                  the map with the true furniture outlines and both paths
    room_paths.csv                SLAM, true and EKF poses over time
"""
import math
import os
import sys

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformException, TransformListener

from rover_slam.room_truth import distance_to_obstacles, distance_to_surface, footprints

# World coordinates. True means turn a full circle there to look around.
ROUTE = [(0.2, -0.6, True), (-1.55, -0.7, True), (-1.6, 0.95, True), (0.55, 1.0, False),
         (1.55, 0.9, True), (1.7, -0.2, False), (1.72, -1.0, True), (1.7, -0.2, False),
         (0.75, -0.25, False), (0.2, -0.6, False), (-0.6, -0.7, False), (-1.0, -0.7, False)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class MapTour(Node):
    def __init__(self):
        super().__init__('map_tour', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.speed = float(self.declare_parameter('speed', 0.2).value)
        self.turn = float(self.declare_parameter('turn_rate', 0.6).value)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.truth = self.start = self.grid = None
        self.paths = []
        self.last_log = -1.0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(Odometry, '/sim/ground_truth', self.on_truth, 20)
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.truth = (p.x, p.y, 2 * math.atan2(q.z, q.w))

    def on_map(self, m):
        self.grid = m

    def slam_world(self, frame='map'):
        """Pose in world coordinates. Both map and odom start where the rover started."""
        try:
            t = self.tf.lookup_transform(frame, 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return None
        x, y, a = t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)
        x0, y0, a0 = self.start
        return (x0 + x * math.cos(a0) - y * math.sin(a0), y0 + x * math.sin(a0) + y * math.cos(a0), wrap(a + a0))

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def step(self, v=0.0, w=0.0):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self.cmd.publish(m)
        rclpy.spin_once(self, timeout_sec=0.05)
        for _ in range(30):
            rclpy.spin_once(self, timeout_sec=0.0)
        p = self.slam_world()
        t = self.now_s()
        if p and t - self.last_log > 0.2:
            self.last_log = t
            self.paths.append(p + self.truth + self.slam_world('odom') + (t,))
        return p

    def wait(self, seconds):
        t0 = self.now_s()
        while self.now_s() - t0 < seconds:
            self.step()

    def look_around(self):
        turned, last = 0.0, self.slam_world()[2]
        while turned < 2 * math.pi:
            p = self.step(0.0, self.turn)
            d = wrap(p[2] - last)
            turned, last = turned + d, p[2]
        self.wait(0.5)

    def go(self, gx, gy):
        deadline = self.now_s() + 60.0
        while True:
            x, y, a = self.step(*getattr(self, '_next', (0.0, 0.0)))
            dist, err = math.hypot(gx - x, gy - y), wrap(math.atan2(gy - y, gx - x) - a)
            if dist < 0.05:
                break
            if self.now_s() > deadline:
                raise RuntimeError(f'Stuck on the way to ({gx}, {gy})')
            w = max(-self.turn, min(self.turn, 2.0 * err))
            v = 0.0 if abs(err) > 0.35 else min(self.speed, 0.04 + dist)
            self._next = (v, w)
        self._next = (0.0, 0.0)
        self.wait(0.3)


def score(n, world_file):
    g = n.grid
    res, w, h = g.info.resolution, g.info.width, g.info.height
    data = np.array(g.data, dtype=np.int16).reshape(h, w)
    cx = g.info.origin.position.x + (np.arange(w) + 0.5) * res
    cy = g.info.origin.position.y + (np.arange(h) + 0.5) * res
    mx, my = np.meshgrid(cx, cy)
    x0, y0, a0 = n.start
    wx = x0 + mx * math.cos(a0) - my * math.sin(a0)
    wy = y0 + mx * math.sin(a0) + my * math.cos(a0)
    shapes = footprints(world_file)

    occ, free = data >= 50, (data >= 0) & (data < 50)
    err = distance_to_surface(wx[occ], wy[occ], shapes)
    gx, gy = np.meshgrid(np.arange(-2.475, 2.5, 0.05), np.arange(-1.975, 2.0, 0.05))
    open_floor = distance_to_obstacles(gx, gy, shapes) > 0.05
    ci = np.floor(((gx - x0) * math.cos(a0) + (gy - y0) * math.sin(a0) - g.info.origin.position.x) / res).astype(int)
    ri = np.floor((-(gx - x0) * math.sin(a0) + (gy - y0) * math.cos(a0) - g.info.origin.position.y) / res).astype(int)
    inside = (ci >= 0) & (ci < w) & (ri >= 0) & (ri < h)
    seen_free = np.zeros(gx.shape, bool)
    seen_free[inside] = free[ri[inside], ci[inside]]

    p = np.array(n.paths)
    pos = np.hypot(p[:, 0] - p[:, 3], p[:, 1] - p[:, 4])
    ekf = np.hypot(p[:, 6] - p[:, 3], p[:, 7] - p[:, 4])
    np.savetxt('room_paths.csv', p, delimiter=',', fmt='%.5f', comments='',
               header='slam_x,slam_y,slam_yaw,true_x,true_y,true_yaw,ekf_x,ekf_y,ekf_yaw,t')
    return dict(ekf_rmse=float(np.sqrt((ekf ** 2).mean())), wall_median=float(np.median(err)), wall_good=float(np.mean(err <= 0.075)),
                covered=float(seen_free[open_floor].mean()), pose_rmse=float(np.sqrt((pos ** 2).mean())),
                pose_max=float(pos.max())), (wx, wy, data, shapes, p)


def save(n, s, extra):
    g = n.grid
    wx, wy, data, shapes, p = extra
    img = np.full(data.shape, 205, np.uint8)
    img[(data >= 0) & (data < 50)] = 254
    img[data >= 50] = 0
    with open('room_map.pgm', 'wb') as f:
        f.write(f'P5\n{data.shape[1]} {data.shape[0]}\n255\n'.encode() + np.flipud(img).tobytes())
    o = g.info.origin.position
    with open('room_map.yaml', 'w') as f:
        f.write(f'image: room_map.pgm\nmode: trinary\nresolution: {g.info.resolution:.4f}\n'
                f'origin: [{o.x:.4f}, {o.y:.4f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle, Rectangle
        from matplotlib.transforms import Affine2D
    except ImportError:
        print('Install python3-matplotlib for room_map.png')
        return
    fig, ax = plt.subplots(figsize=(9, 7.6))
    ax.set_facecolor('#c9ccd1')
    size = (g.info.resolution * 72 * 9 / 5.9) ** 2
    for mask, c in ((img == 254, '#ffffff'), (img == 0, '#111111')):
        ax.scatter(wx[mask], wy[mask], s=size, c=c, marker='s', linewidths=0)
    for i, (x, y, a, hx, hy, circle) in enumerate(shapes):
        kw = dict(fill=False, ec='#d9480f', lw=1.3, label='True outline' if i == 0 else None)
        ax.add_patch(Circle((x, y), hx, **kw) if circle else
                     Rectangle((-hx, -hy), 2 * hx, 2 * hy,
                               transform=Affine2D().rotate(a).translate(x, y) + ax.transData, **kw))
    ax.plot(p[:, 3], p[:, 4], color='#2f9e44', lw=4, alpha=.45, label='True path')
    ax.plot(p[:, 0], p[:, 1], color='#1f6feb', lw=1.5, label='SLAM path')
    ax.set(xlim=(-2.75, 2.75), ylim=(-2.25, 2.25), aspect='equal', xlabel='x (m)', ylabel='y (m)',
           title=f"RTAB-Map in simulation: path error {s['pose_rmse'] * 1000:.0f} mm RMS, "
                 f"walls off by {s['wall_median'] * 1000:.0f} mm (median)")
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.09), ncol=3, frameon=False)
    fig.tight_layout()
    fig.savefig('room_map.png', dpi=150)


def main(args=None):
    rclpy.init(args=args)
    n = MapTour()
    print('Waiting for the first map...', flush=True)
    for _ in range(2400):
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.truth and n.start is None:
            n.start = n.truth
        if n.grid and n.truth and n.tf.can_transform('map', 'base_footprint', rclpy.time.Time()):
            break
    else:
        print('No /map after 2 minutes. Look for errors in the launch terminal.')
        sys.exit(1)
    if math.hypot(n.start[0] - 0.2, n.start[1] + 0.6) > 0.05:
        print('The rover has already moved. Restart the launch first.')
        sys.exit(1)

    n.wait(3.0)
    try:
        for i, (x, y, look) in enumerate(ROUTE):
            n.go(x, y)
            if look:
                n.look_around()
            print(f'point {i + 1} of {len(ROUTE)}', flush=True)
        n.wait(4.0)
    finally:
        n.cmd.publish(Twist())

    world = os.path.join(get_package_share_directory('rover_sim'), 'worlds', 'room.sdf')
    s, extra = score(n, world)
    save(n, s, extra)
    print(f"\nEKF alone: {s['ekf_rmse'] * 1000:.0f} mm RMS")
    ok = True
    for good, text in [
            (s['pose_rmse'] < 0.05, f"path error {s['pose_rmse'] * 1000:.0f} mm RMS, {s['pose_max'] * 1000:.0f} mm worst (want under 50 RMS)"),
            (s['wall_good'] > 0.9, f"{100 * s['wall_good']:.0f} % of wall cells within 75 mm of a real surface (want over 90)"),
            (s['covered'] > 0.8, f"{100 * s['covered']:.0f} % of the open floor mapped (want over 80)")]:
        ok &= good
        print(('PASS  ' if good else 'FAIL  ') + text)
    print('Saved room_map.pgm, room_map.yaml and room_map.png')
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
