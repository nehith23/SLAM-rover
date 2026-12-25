"""
Pure Python pieces of the ESP32 bridge: line parsing, micros() unwrapping
with reset detection, and ESP32-to-host clock mapping.

No ROS imports here on purpose, so all of it is unit tested without a
ROS install (see test/test_protocol.py).
"""

from collections import deque
from dataclasses import dataclass
from typing import Optional, Union

MICROS_WRAP = 2 ** 32


# ----------------------------------------------------------------------------
# Parsing
# ----------------------------------------------------------------------------

@dataclass
class EncoderSample:
    t_us: int
    count_m1: int
    count_m2: int


@dataclass
class ImuSample:
    t_us: int
    ax: int
    ay: int
    az: int
    gx: int
    gy: int
    gz: int
    temp: int


@dataclass
class StatusLine:
    t_us: int
    text: str


Sample = Union[EncoderSample, ImuSample, StatusLine]


class ChecksumError(ValueError):
    pass


def xor_checksum(payload: str) -> int:
    cs = 0
    for ch in payload.encode('ascii'):
        cs ^= ch
    return cs


def parse_line(line: str) -> Sample:
    """Parse one '$<payload>*HH' line. Raises ValueError (or its subclass
    ChecksumError) on anything malformed, the caller counts and skips it."""
    line = line.strip()
    if not line.startswith('$'):
        raise ValueError('no start marker')
    star = line.rfind('*')
    if star < 0 or len(line) - star != 3:
        raise ValueError('no checksum')
    payload = line[1:star]
    expected = int(line[star + 1:], 16)
    if xor_checksum(payload) != expected:
        raise ChecksumError('checksum mismatch')

    kind, _, rest = payload.partition(',')
    if kind == 'S':
        t, _, text = rest.partition(',')
        return StatusLine(int(t), text)

    fields = [int(v) for v in rest.split(',')]
    if kind == 'E' and len(fields) == 3:
        return EncoderSample(*fields)
    if kind == 'I' and len(fields) == 8:
        return ImuSample(*fields)
    raise ValueError(f'bad record {kind!r} with {len(fields)} fields')


# ----------------------------------------------------------------------------
# micros() unwrapping
# ----------------------------------------------------------------------------

class MicrosUnwrapper:
    """Turns the ESP32's 32 bit micros() into a monotonic 64 bit count.

    A backwards jump is either a genuine wrap (last value within
    `wrap_margin_us` of 2^32 and new value within the margin of 0) or an
    ESP32 reset. Lines arrive every few ms, so a real wrap always lands in
    that narrow window. Anything else going backwards is a reset: brownout
    when the motors start, or the auto-reset the DevKitC does when the port
    is opened.
    """

    def __init__(self, wrap_margin_us: int = 5_000_000):
        self.margin = wrap_margin_us
        self.last_raw: Optional[int] = None
        self.offset = 0

    def reset(self):
        self.last_raw = None
        self.offset = 0

    def update(self, raw: int):
        """Returns (unwrapped_us, reset_detected)."""
        if self.last_raw is None:
            self.last_raw = raw
            return raw + self.offset, False
        if raw < self.last_raw:
            if self.last_raw > MICROS_WRAP - self.margin and raw < self.margin:
                self.offset += MICROS_WRAP
            else:
                self.reset()
                self.last_raw = raw
                return raw, True
        self.last_raw = raw
        return raw + self.offset, False


# ----------------------------------------------------------------------------
# Clock mapping
# ----------------------------------------------------------------------------

class ClockSync:
    """Maps ESP32 time to host time.

    For every line: host_rx = esp_t + offset + latency, latency >= 0 and
    jittery (USB polling, scheduler). The minimum of (host_rx - esp_t) over
    a window is the offset plus the smallest latency seen, which is close to
    constant, so it gives stamps with ESP32-grade relative timing and a small
    fixed bias. The window is finite because the ESP32 crystal drifts against
    the host clock (tens of ppm, so ~0.4 ms per 10 s at 40 ppm).
    """

    def __init__(self, window_s: float = 10.0):
        self.window_ns = int(window_s * 1e9)
        self._q: deque = deque()   # (esp_ns, diff_ns), diff increasing

    def reset(self):
        self._q.clear()

    def update(self, esp_us: int, host_ns: int) -> None:
        esp_ns = esp_us * 1000
        diff = host_ns - esp_ns
        while self._q and self._q[-1][1] >= diff:
            self._q.pop()
        self._q.append((esp_ns, diff))
        while self._q and esp_ns - self._q[0][0] > self.window_ns:
            self._q.popleft()

    @property
    def ready(self) -> bool:
        return bool(self._q)

    def to_host_ns(self, esp_us: int) -> int:
        if not self._q:
            raise RuntimeError('ClockSync has no samples yet')
        return esp_us * 1000 + self._q[0][1]
