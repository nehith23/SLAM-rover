"""
Turns a learned depth image into metres using only the floor. No ROS, no torch.

The network gets shapes right and sizes wrong, by a different factor in every view. But the
rover knows exactly how high its level camera sits, so the floor's true depth is known in
every row: z = h * fy / (v - cy). Two steps use that:

  1. Scale the whole image so its floor lands on the true floor.
  2. Find, in each column, the row where the floor stops. Whatever stands there touches the
     floor, so its true depth is the floor's depth in that row. Correct it to match.
     Exception: furniture on feet. The floor carries on underneath, so its last row is
     further than the furniture. If the network says an object is much nearer than its
     floor row, believe the network.
"""
import numpy as np


def floor_depth(height, rows, fy, cy):
    v = np.arange(rows, dtype=np.float32)
    return np.where(v > cy + 1, height * fy / np.maximum(v - cy, 1e-3), np.inf).astype(np.float32)


def floor_scale(depth, z, z_min=0.23, z_max=0.80, min_fraction=0.25):
    """
    True / predicted depth for the floor, or None if there is not enough floor in view.
    Floor pixels all ask for one value. Obstacles stand in front of the floor, so they ask
    for larger, more spread out values. The floor is the narrowest, tallest peak.
    """
    rows = np.where((z >= z_min) & (z <= z_max))[0]
    if len(rows) < 10:
        return None
    d = depth[rows][:, ::4]
    ok = np.isfinite(d) & (d > 0.02)
    if ok.mean() < 0.5:
        return None
    log_r = np.log(np.broadcast_to(z[rows][:, None], d.shape)[ok] / d[ok])
    step = 0.02                                       # 2 % wide bins
    lo = np.floor(log_r.min() / step) * step
    hist = np.bincount(((log_r - lo) / step).astype(int))
    peak = lo + (int(np.argmax(np.convolve(hist, [1, 1, 1], mode='same'))) + 0.5) * step
    near = np.abs(log_r - peak) < 2.5 * step
    if near.mean() < min_fraction:
        return None
    return float(np.exp(np.median(log_r[near])))


def contact_rows(depth, cy, step=4, lowest=8):
    """
    For every step-th column, the row where the floor ends and something upright begins,
    or -1. On the floor, log depth falls by 1 / (v - cy) per row. On something upright it is flat.
    """
    h, w = depth.shape
    top = int(cy) + lowest
    log_d = np.log(np.maximum(depth, 1e-3))
    log_d = log_d[:, :w // step * step].reshape(h, -1, step).mean(axis=2)
    v = np.arange(h, dtype=np.float32)[:, None]
    slope = np.zeros_like(log_d)
    slope[2:-2] = -(log_d[4:] - log_d[:-4]) / 4.0
    slope *= (v - cy)                                 # 1 on the floor, 0 on something upright
    flat = (slope < 0.5)
    out = np.full(log_d.shape[1], -1, int)
    run = np.zeros(log_d.shape[1], int)
    for row in range(h - 4, top - 1, -1):             # from the rover outwards
        run = np.where(flat[row], run + 1, 0)
        need = max(4, int(0.12 * (row - cy)))
        hit = (out < 0) & (run >= need)
        out[hit] = row + run[hit]
    return out


def correct(depth, height, fy, cy, z_min=0.23, z_max=0.80, min_fraction=0.25, use_contacts=True, on_feet=1.5):
    """Depth in metres, or None if the floor is not visible."""
    h, w = depth.shape
    z = floor_depth(height, h, fy, cy)
    s = floor_scale(depth, z, z_min, z_max, min_fraction)
    if s is None:
        return None
    d = depth * s
    if not use_contacts:
        return d
    step = 4
    rows = contact_rows(d, cy, step)
    cols = np.arange(len(rows)) * step + step // 2
    here = np.full(len(rows), np.nan, np.float32)     # what the image says stands there
    for i in np.where(rows > 0)[0]:
        a = max(rows[i] - max(8, int(0.15 * (rows[i] - cy))), 0)
        here[i] = np.median(d[a:max(rows[i] - 2, a + 1), cols[i] - 2:cols[i] + 2])
    with np.errstate(invalid='ignore'):
        fix = np.where(rows > 0, z[np.maximum(rows, 0)] / here, np.nan)
    fix[~(fix > 0.4)] = np.nan
    fix[fix > on_feet] = 1.0
    good = np.isfinite(fix)
    if good.sum() < 5:
        return d
    pad = np.pad(np.log(fix), 4, constant_values=np.nan)
    windows = np.lib.stride_tricks.sliding_window_view(pad, 9)
    enough = np.isfinite(windows).sum(axis=1) >= 3
    smooth = np.full(len(fix), np.nan)
    smooth[enough] = np.nanmedian(windows[enough], axis=1)
    typical = float(np.nanmedian(smooth)) if np.isfinite(smooth).any() else 0.0
    has = np.isfinite(smooth) & np.isfinite(here)

    def spread(x):
        x = np.repeat(x, step)
        return np.pad(x, (0, w - len(x)), mode='edge')

    column_fix, column_here, has = spread(np.where(has, smooth, typical)), spread(np.where(has, here, 0)), spread(has)
    base = spread(np.where(rows > 0, rows, int(cy) + 8))
    v = np.arange(h)[:, None]
    # The thing standing on the floor gets its own column's correction, all else the typical one
    with np.errstate(divide='ignore', invalid='ignore'):
        same = has & (np.abs(np.log(d / np.maximum(column_here, 1e-3))) < 0.25)
    out = d * np.exp(np.where(same, column_fix, typical))
    on_floor = v >= base
    return np.where(on_floor, np.broadcast_to(z[:, None], d.shape), out).astype(np.float32)


def drop_edges(depth, ratio):
    """Learned depth smears object edges into the air. Blank pixels where depth jumps."""
    bad = np.zeros(depth.shape, bool)
    for axis in (0, 1):
        a = depth if axis == 0 else depth.T
        b = bad if axis == 0 else bad.T
        # Going down the image the floor itself changes fast, so allow twice as much there
        b[1:-1] |= np.abs(a[2:] - a[:-2]) > (2 - axis) * ratio * np.minimum(a[2:], a[:-2])
    out = depth.copy()
    out[bad] = 0.0                                    # 0 means "no reading" to RTAB-Map
    return out
