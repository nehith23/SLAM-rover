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
    """
    Averages the gyro only while the wheels are still, and keeps the last good value.

    Wheel data arrives late, so by the time it says "moving" the gyro has already measured some
    of the movement. New samples therefore wait for `guard_s` before they count, and are thrown
    away if the rover moves in that time.
    """

    def __init__(self, still_time_s, min_samples, window, guard_s=0.3):
        self.still_time, self.min_samples, self.guard = still_time_s, min_samples, guard_s
        self.window = window
        self.still_since = None
        self.last_wheel_t = None
        self.bias = None
        self._forget()

    def _forget(self):
        self.waiting = deque()
        self.samples = deque()
        self.sums = [0.0, 0.0, 0.0]

    def wheels(self, t, moving):
        self.last_wheel_t = t
        if moving:
            self.still_since = None
            self._forget()
        elif self.still_since is None:
            self.still_since = t

    def gyro(self, t, w):
        # No recent wheel data means we cannot know we are still
        fresh = self.last_wheel_t is not None and t - self.last_wheel_t < 0.2
        if self.still_since is not None and fresh and t - self.still_since >= self.still_time:
            self.waiting.append((t, tuple(w)))
        while self.waiting and fresh and t - self.waiting[0][0] >= self.guard:
            v = self.waiting.popleft()[1]
            self.samples.append(v)
            self.sums = [s + x for s, x in zip(self.sums, v)]
            if len(self.samples) > self.window:
                self.sums = [s - x for s, x in zip(self.sums, self.samples.popleft())]
            if len(self.samples) >= self.min_samples:
                self.bias = [s / len(self.samples) for s in self.sums]
        return self.bias
