import math

from rover_nav.goal_test import to_map


def test_start_is_map_origin():
    x, y, a = to_map(0.2, -0.6, math.pi)
    assert abs(x) < 1e-9 and abs(y) < 1e-9 and abs(a) < 1e-9


def test_ahead_is_positive_x():
    x, y, _ = to_map(-0.8, -0.6, 0)          # rover starts facing world -x
    assert abs(x - 1.0) < 1e-9 and abs(y) < 1e-9
