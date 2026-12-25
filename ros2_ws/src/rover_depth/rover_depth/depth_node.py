#!/usr/bin/env python3
"""
/camera/image_raw in, /camera/depth_mono/image_raw out (32FC1, metres, same timestamp).

Runs under ~/rover_depth_env's Python, because that is where torch is. slam.launch.py and
nav.launch.py start it with mono_depth:=true.

-p backend:=stand_in replaces the network with Gazebo's depth, wrongly scaled and smeared.
It exists to test everything around the model on a machine without a GPU.
"""
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from rover_depth.floor_geometry import correct, drop_edges


class DepthAnything:
    def __init__(self, model_dir, h, w):
        import torch
        from transformers import AutoModelForDepthEstimation
        self.torch, self.size = torch, (h, w)
        self.dev = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.model = AutoModelForDepthEstimation.from_pretrained(os.path.expanduser(model_dir)).to(self.dev).eval()
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=self.dev).view(1, 3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225], device=self.dev).view(1, 3, 1, 1)
        self.name = self.dev + (f' ({torch.cuda.get_device_name(0)})' if self.dev == 'cuda' else '')

    def __call__(self, rgb):
        t, F = self.torch, self.torch.nn.functional
        with t.inference_mode():
            x = t.from_numpy(rgb.copy()).to(self.dev).permute(2, 0, 1)[None].float() / 255.0
            x = F.interpolate(x, self.size, mode='bicubic', align_corners=False, antialias=True)
            d = self.model(pixel_values=(x - self.mean) / self.std).predicted_depth
            d = F.interpolate(d[:, None].float(), rgb.shape[:2], mode='bilinear', align_corners=False)
            return d[0, 0].cpu().numpy()


class StandIn:
    """Gazebo's depth, 30 % too short, blurred like a network's and with a slow wobble."""
    name = 'stand_in, not a real model'

    def spoil(self, d):
        d = np.where(np.isfinite(d), d, 12.0)
        for axis in (0, 1):
            d = sum(np.roll(d, k, axis) for k in range(-3, 4)) / 7.0
        v, u = np.mgrid[0:d.shape[0], 0:d.shape[1]]
        return (d / 1.3 * (1 + 0.03 * np.sin(u / 90.0) * np.cos(v / 70.0))).astype(np.float32)


class DepthNode(Node):
    def __init__(self):
        super().__init__('depth_node')

        def p(name, default):
            return self.declare_parameter(name, default).value

        backend = p('backend', 'depth_anything')
        self.period = 1.0 / p('max_rate_hz', 10.0)
        self.max_depth, self.edge = p('max_depth', 6.0), p('edge_ratio', 0.06)
        self.height = p('camera_height', 0.0746)
        self.floor = dict(z_min=p('floor_min_z', 0.23), z_max=p('floor_max_z', 0.80),
                          min_fraction=p('floor_min_fraction', 0.25), on_feet=p('on_feet', 1.5),
                          use_contacts=p('use_contacts', True))
        self.skipped = 0
        model_dir, h, w = p('model_dir', ''), p('input_height', 518), p('input_width', 686)
        self.stand_in = backend == 'stand_in'
        self.net = StandIn() if self.stand_in else DepthAnything(model_dir, h, w)
        self.get_logger().info(f'Depth model ready on {self.net.name}')

        self.k = self.pending = None
        self.last_t = -1.0
        self.count, self.busy, self.t0 = 0, 0.0, time.time()
        self.pub = self.create_publisher(Image, '/camera/depth_mono/image_raw', 10)
        self.raw_pub = self.create_publisher(Image, '/camera/depth_mono/unscaled', 2)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/depth/image_raw' if self.stand_in else '/camera/image_raw',
                                 self.on_image, 1)

    def on_info(self, m):
        self.k = m.k

    def on_image(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.k is None or 0 <= t - self.last_t < self.period * 0.95:
            return
        self.last_t = t
        t0 = time.time()
        if self.stand_in:
            d = self.net.spoil(np.frombuffer(m.data, np.float32).reshape(m.height, m.width))
        else:
            rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
            if m.encoding == 'bgr8':
                rgb = rgb[:, :, ::-1]
            elif m.encoding != 'rgb8':
                self.get_logger().error(f'Cannot use {m.encoding} images', throttle_duration_sec=5.0)
                return
            d = self.net(rgb)
        self.send(self.raw_pub, m.header, d)
        # The scale changes from view to view, so a frame without floor cannot borrow the last one
        d = correct(d, self.height, self.k[4], self.k[5], **self.floor)
        if d is None:
            self.skipped += 1
        else:
            d = drop_edges(d, self.edge)
            d[~(d < self.max_depth)] = 0.0
            self.send(self.pub, m.header, d)

        self.count += 1
        self.busy += time.time() - t0
        if time.time() - self.t0 > 10.0:
            self.get_logger().info(f'{self.count / (time.time() - self.t0):.1f} frames/s, '
                                   f'{1000 * self.busy / self.count:.0f} ms each, '
                                   f'{self.skipped} skipped for lack of floor')
            self.count, self.busy, self.skipped, self.t0 = 0, 0.0, 0, time.time()

    @staticmethod
    def send(pub, header, d):
        out = Image()
        out.header = header
        out.height, out.width = d.shape
        out.encoding, out.step = '32FC1', d.shape[1] * 4
        out.data = d.astype(np.float32).tobytes()
        pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DepthNode()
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
