"""Pure functions that make perfect Gazebo readings look like the ESP32's. No ROS in here."""
import math

G = 9.80665


def quantize_angle(angle_rad: float, counts_per_rev: int) -> int:
    """Wheel angle to whole encoder counts."""
    return math.floor(angle_rad / (2.0 * math.pi) * counts_per_rev)


def quantize_imu(value: float, lsb: float) -> float:
    """Round to the MPU6050's 16 bit step and clip at full scale."""
    raw = max(-32768, min(32767, round(value / lsb)))
    return raw * lsb


def pinhole(width: int, height: int, hfov_rad: float):
    """fx, fy, cx, cy of an ideal camera with square pixels."""
    f = (width / 2.0) / math.tan(hfov_rad / 2.0)
    return f, f, width / 2.0, height / 2.0


class RateGate:
    """Lets through one sample per period, on a fixed grid of sim time."""

    def __init__(self, period_ns: int):
        self.period = period_ns
        self.slot = None

    def ready(self, t_ns: int) -> bool:
        slot = t_ns // self.period
        if self.slot is not None and slot == self.slot:
            return False
        self.slot = slot          # also handles sim time jumping back after a world reset
        return True
