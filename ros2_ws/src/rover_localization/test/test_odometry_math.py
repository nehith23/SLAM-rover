import math

from rover_localization.odometry_math import StillnessBias, body_motion, integrate


def test_straight_and_spin():
    ds, dyaw = body_motion(10.0, 10.0, 0.03, 0.142)
    assert abs(ds - 0.3) < 1e-12 and dyaw == 0
    ds, dyaw = body_motion(-1.0, 1.0, 0.03, 0.142)
    assert ds == 0 and dyaw > 0          # right wheel forward turns left


def test_full_circle_returns_home():
    p = (0.0, 0.0, 0.0)
    for _ in range(1000):
        p = integrate(*p, 0.001, 2 * math.pi / 1000)
    assert math.hypot(p[0], p[1]) < 1e-9


def test_bias_learned_only_when_still():
    e = StillnessBias(1.0, 200, 1000)
    for i in range(800):                 # 4 s still
        t = i * 0.005
        e.wheels(t, False)
        b = e.gyro(t, (0.0, 0.0, 0.02))
        assert (b is None) == (t < 1.0 + 199 * 0.005 - 1e-9)
    for i in range(800, 1200):           # turning
        e.wheels(i * 0.005, True)
        b = e.gyro(i * 0.005, (0.0, 0.0, 1.0))
    assert abs(b[2] - 0.02) < 1e-9


def test_no_bias_without_wheel_data():
    e = StillnessBias(1.0, 10, 100)
    assert all(e.gyro(i * 0.005, (0.0, 0.0, 0.5)) is None for i in range(1000))
