"""Works out which floor cells are really blocked, straight from the world file. No ROS."""
import math
import xml.etree.ElementTree as ET

import numpy as np


def _pose(el):
    p = el.find('pose')
    return [float(v) for v in p.text.split()] if p is not None and p.text else [0.0] * 6


def footprints(sdf_path, z_low=0.02, z_high=0.15):
    """(x, y, yaw, half_x, half_y, is_circle) of every collision shape in the rover's height band."""
    out = []
    for model in ET.parse(sdf_path).getroot().iter('model'):
        mx, my, mz, _, _, ma = _pose(model)
        for c in model.iter('collision'):
            x, y, z, _, _, a = _pose(c)
            box, cyl = c.find('geometry/box/size'), c.find('geometry/cylinder')
            if box is not None:
                sx, sy, sz = (float(v) for v in box.text.split())
                hx, hy, circle = sx / 2, sy / 2, False
            elif cyl is not None:
                hx = hy = float(cyl.find('radius').text)
                sz, circle = float(cyl.find('length').text), True
            else:
                continue
            if mz + z + sz / 2 <= z_low or mz + z - sz / 2 >= z_high:
                continue
            out.append((mx + x * math.cos(ma) - y * math.sin(ma),
                        my + x * math.sin(ma) + y * math.cos(ma), ma + a, hx, hy, circle))
    return out


def distance_to_obstacles(px, py, shapes):
    """Distance from each point to the nearest obstacle, 0 inside one."""
    best = np.full(np.shape(px), np.inf)
    for x, y, a, hx, hy, circle in shapes:
        dx, dy = px - x, py - y
        if circle:
            d = np.maximum(np.hypot(dx, dy) - hx, 0)
        else:
            u = np.maximum(np.abs(dx * math.cos(a) + dy * math.sin(a)) - hx, 0)
            v = np.maximum(np.abs(-dx * math.sin(a) + dy * math.cos(a)) - hy, 0)
            d = np.hypot(u, v)
        best = np.minimum(best, d)
    return best


def distance_to_surface(px, py, shapes):
    """Distance from each point to the nearest obstacle edge, positive inside too."""
    best = np.full(np.shape(px), np.inf)
    for x, y, a, hx, hy, circle in shapes:
        dx, dy = px - x, py - y
        if circle:
            d = np.abs(np.hypot(dx, dy) - hx)
        else:
            u = np.abs(dx * math.cos(a) + dy * math.sin(a)) - hx
            v = np.abs(-dx * math.sin(a) + dy * math.cos(a)) - hy
            d = np.where((u <= 0) & (v <= 0), -np.maximum(u, v), np.hypot(np.maximum(u, 0), np.maximum(v, 0)))
        best = np.minimum(best, d)
    return best
