#!/usr/bin/env python3
"""
How good is the learned depth? Simulation only: compares it with Gazebo's true depth.

    ros2 run rover_depth depth_eval          # while map_tour drives, so it sees the whole room

Scores 150 frames, then saves depth_eval.png and depth_eval.csv in the current folder.
"""
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

BINS = [0.2, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0]


class DepthEval(Node):
    def __init__(self):
        super().__init__('depth_eval', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.want = int(self.declare_parameter('frames', 150).value)
        self.buf, self.rows, self.best = {}, [], None
        for key, topic in (('true', '/camera/depth/image_raw'), ('raw', '/camera/depth_mono/unscaled'),
                           ('mono', '/camera/depth_mono/image_raw'), ('rgb', '/camera/image_raw')):
            self.create_subscription(Image, topic, lambda m, k=key: self.on(k, m), 60)

    def on(self, key, m):
        t = (m.header.stamp.sec, m.header.stamp.nanosec)
        self.buf.setdefault(t, {})[key] = m
        if len(self.buf[t]) == 4:
            self.score(self.buf.pop(t))
        for old in sorted(self.buf)[:-60]:
            del self.buf[old]

    def score(self, s):
        a = {k: np.frombuffer(s[k].data, np.float32).reshape(s[k].height, s[k].width) for k in ('true', 'raw', 'mono')}
        ok = np.isfinite(a['true']) & (a['true'] > BINS[0]) & (a['true'] < BINS[-1])
        row = []
        for k in ('raw', 'mono'):
            good = ok & (a[k] > 0)
            rel = (a[k][good] - a['true'][good]) / a['true'][good]
            which = np.digitize(a['true'][good], BINS) - 1
            row += [np.abs(rel).mean(), rel.mean()]
            row += [np.median(rel[which == b]) if (which == b).sum() > 200 else np.nan for b in range(len(BINS) - 1)]
        row.append((ok & (a['mono'] > 0)).sum() / max(ok.sum(), 1))
        self.rows.append(row)
        spread = np.nanstd(a['true'][ok])
        if self.best is None or spread > self.best[0]:
            rgb = np.frombuffer(s['rgb'].data, np.uint8).reshape(s['rgb'].height, s['rgb'].width, 3)
            self.best = (spread, rgb.copy(), a['true'].copy(), a['mono'].copy())
        if len(self.rows) % 25 == 0:
            print(f'{len(self.rows)} of {self.want} frames', flush=True)


def main(args=None):
    rclpy.init(args=args)
    n = DepthEval()
    last = time.time()
    while len(n.rows) < n.want and time.time() - last < 60.0:
        before = len(n.rows)
        rclpy.spin_once(n, timeout_sec=0.05)
        if len(n.rows) > before:
            last = time.time()
    if not n.rows:
        print('No matching frames. Is the sim running with mono_depth:=true?')
        sys.exit(1)
    r = np.array(n.rows)
    nb = len(BINS) - 1
    raw, mono = r[:, :2 + nb], r[:, 2 + nb:4 + 2 * nb]
    print(f'\n{len(r)} frames\n                 mean error   mean bias')
    print(f'model as it is     {100 * raw[:, 0].mean():6.1f} %   {100 * raw[:, 1].mean():+6.1f} %')
    print(f'fixed with floor   {100 * mono[:, 0].mean():6.1f} %   {100 * mono[:, 1].mean():+6.1f} %')
    print(f'pixels kept        {100 * r[:, -1].mean():6.1f} %\n\nbias by true distance, fixed with floor:')
    with np.errstate(all='ignore'):
        for b in range(nb):
            col = mono[:, 2 + b]
            if np.isfinite(col).any():
                print(f'  {BINS[b]:.1f} to {BINS[b + 1]:.1f} m   {100 * np.nanmean(col):+6.1f} %')
    np.savetxt('depth_eval.csv', r, delimiter=',', fmt='%.5f')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    _, rgb, true, est = n.best
    est = np.where(est > 0, est, np.nan)
    true = np.where(np.isfinite(true), true, np.nan)
    top = float(np.nanpercentile(true, 98))
    fig, ax = plt.subplots(1, 4, figsize=(17, 3.7), constrained_layout=True)
    ax[0].imshow(rgb)
    ax[0].set_title('Camera image')
    for a, im, name in ((ax[1], true, 'True depth'), (ax[2], est, 'Learned depth')):
        h = a.imshow(im, cmap='viridis_r', vmin=0, vmax=top)
        a.set_title(name)
    fig.colorbar(h, ax=ax[1:3], label='m', shrink=.85)
    h = ax[3].imshow(100 * (est - true) / true, cmap='RdBu', vmin=-25, vmax=25)
    ax[3].set_title('Error (red is too near)')
    fig.colorbar(h, ax=ax[3], label='%', shrink=.85)
    for a in ax:
        a.axis('off')
    fig.savefig('depth_eval.png', dpi=130)
    print('Saved depth_eval.png and depth_eval.csv')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
