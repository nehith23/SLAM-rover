import numpy as np

from rover_depth.floor_geometry import contact_rows, correct, drop_edges, floor_depth, floor_scale

H, FY, CY = 0.0746, 714.6, 240.0
Z = floor_depth(H, 480, FY, CY)


def scene(wall=1.5, box=None):
    d = np.minimum(np.broadcast_to(Z[:, None], (480, 640)), wall).copy()
    if box:
        z_box, u0, u1 = box
        d[:, u0:u1] = np.minimum(d[:, u0:u1], z_box)
    return d.astype(np.float32)


def noisy(d, scale):
    return (d / scale * (1 + np.random.default_rng(0).normal(0, 0.005, d.shape))).astype(np.float32)


def test_scale_with_and_without_a_box_in_view():
    for s in (0.2, 1.0, 1.4):
        assert abs(floor_scale(noisy(scene(), s), Z) / s - 1) < 0.01
    assert abs(floor_scale(noisy(scene(box=(0.35, 100, 356)), 1.3), Z) / 1.3 - 1) < 0.02


def test_no_floor_means_no_depth():
    assert correct(np.full((480, 640), np.nan, np.float32), H, FY, CY) is None


def test_contact_row_is_where_the_wall_meets_the_floor():
    true_row = CY + H * FY / 1.0
    rows = contact_rows(scene(wall=1.0), CY)
    assert abs(np.median(rows) - true_row) <= 4


def test_wall_placed_too_far_is_pulled_back():
    d = scene(wall=1.0)
    d[d == 1.0] = 1.4                      # the network's mistake
    out = correct(noisy(d, 2.0), H, FY, CY)
    assert abs(np.median(out[50:200]) - 1.0) < 0.07


def test_sofa_on_feet_stays_put():
    d = scene(wall=2.6)
    front = Z > 0.7                        # floor visible under a sofa whose front is at 0.7 m
    row = int(CY + 0.4 * H * FY / 0.7)
    d[:row] = np.where(front[:row, None], 0.7, d[:row])
    out = correct(noisy(d, 1.0), H, FY, CY)
    assert abs(np.median(out[50:200]) - 0.7) < 0.05


def test_edges_are_dropped_but_floor_is_kept():
    out = drop_edges(scene(box=(0.4, 200, 400)), 0.06)
    assert out[300, 200] == 0
    assert (out[300:, :190] > 0).mean() > 0.99
