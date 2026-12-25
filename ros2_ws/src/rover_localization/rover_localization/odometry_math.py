"""Pure functions, no ROS."""
import math
from collections import deque


def body_motion(d_left: float, d_right: float, radius: float, track: float):
    """Wheel angle changes (rad) to forward distance (m) and heading change (rad)."""
    sl, sr = d_left * radius, d_right * radius
    return (sl + sr) / 2.0, (sr - sl) / track


def integrate(x, y, yaw, ds, dyaw):
    """Move along the arc, using the heading halfway through the step."""
    mid = yaw + dyaw / 2.0
    return x + ds * math.cos(mid), y + ds * math.sin(mid), wrap(yaw + dyaw)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class StillnessBias:
    """Averages the gyro only while the wheels are still, and keeps the last good value."""

    def __init__(self, still_time_s, min_samples, window):
        self.still_time = still_time_s
        self.min_samples = min_samples
        self.samples = deque(maxlen=window)
        self.sums = [0.0, 0.0, 0.0]
        self.still_since = None
        self.last_wheel_t = None
        self.bias = None

    def wheels(self, t, moving):
        self.last_wheel_t = t
        if moving:
            self.still_since = None
            self.samples.clear()
            self.sums = [0.0, 0.0, 0.0]
        elif self.still_since is None:
            self.still_since = t

    def gyro(self, t, w):
        # No recent wheel data means we cannot know we are still
        fresh = self.last_wheel_t is not None and t - self.last_wheel_t < 0.2
        if self.still_since is not None and fresh and t - self.still_since >= self.still_time:
            if len(self.samples) == self.samples.maxlen:
                old = self.samples[0]
                self.sums = [s - o for s, o in zip(self.sums, old)]
            self.samples.append(tuple(w))
            self.sums = [s + v for s, v in zip(self.sums, w)]
            if len(self.samples) >= self.min_samples:
                self.bias = [s / len(self.samples) for s in self.sums]
        return self.bias
