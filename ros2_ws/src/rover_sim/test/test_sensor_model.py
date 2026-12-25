import math

from rover_sim.sensor_model import RateGate, pinhole, quantize_angle, quantize_imu


def test_one_turn_is_counts_per_rev():
    assert quantize_angle(2 * math.pi + 1e-9, 5600) == 5600
    assert quantize_angle(-1e-9, 5600) == -1


def test_imu_rounds_and_clips():
    lsb = math.radians(500) / 32768
    assert abs(quantize_imu(0.1, lsb) - 0.1) <= lsb / 2
    assert quantize_imu(100.0, lsb) == 32767 * lsb


def test_rate_gate_50hz_from_400hz_and_reset():
    g = RateGate(20_000_000)
    assert sum(g.ready(i * 2_500_000) for i in range(400)) == 50
    assert g.ready(0)


def test_pinhole_matches_c270_calibration():
    fx, fy, cx, cy = pinhole(1280, 720, 0.842)
    assert abs(fx - 1428.8) < 5
    assert (cx, cy) == (640, 360)
