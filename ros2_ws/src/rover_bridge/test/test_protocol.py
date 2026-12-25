import random

import pytest

from rover_bridge.protocol import (
    MICROS_WRAP, ChecksumError, ClockSync, EncoderSample, ImuSample,
    MicrosUnwrapper, StatusLine, parse_line, xor_checksum,
)


def frame(payload: str) -> str:
    return f'${payload}*{xor_checksum(payload):02X}\n'


# ---------------------------------------------------------------- parsing
def test_parse_encoder():
    assert parse_line(frame('E,123456,-40,5600')) == EncoderSample(123456, -40, 5600)


def test_parse_imu():
    s = parse_line(frame('I,99,1,-2,8192,-65,0,32767,-1200'))
    assert s == ImuSample(99, 1, -2, 8192, -65, 0, 32767, -1200)


def test_parse_status_keeps_commas():
    assert parse_line(frame('S,5,stat imu_ok=1,x')) == StatusLine(5, 'stat imu_ok=1,x')


def test_checksum_catches_dropped_digit():
    good = frame('I,1000,10,20,30,40,50,60,70')
    corrupted = good.replace(',20,', ',2,')
    with pytest.raises(ChecksumError):
        parse_line(corrupted)


@pytest.mark.parametrize('line', [
    '', 'garbage', 'ets Jun  8 2016 00:22:57', '$E,1,2*', frame('E,1,2'),
    frame('I,1,2,3'), frame('X,1,2,3'),
])
def test_rejects_malformed(line):
    with pytest.raises(ValueError):
        parse_line(line)


# ---------------------------------------------------------------- unwrapping
def test_unwrap_across_rollover():
    u = MicrosUnwrapper()
    t0, r0 = u.update(MICROS_WRAP - 10_000)
    t1, r1 = u.update(10_000)
    assert not r0 and not r1
    assert t1 - t0 == 20_000


def test_reset_detected_early_in_uptime():
    u = MicrosUnwrapper()
    u.update(60_000_000)
    _, reset = u.update(300_000)
    assert reset


def test_reset_detected_late_in_uptime():
    # After 50 min uptime a reset makes time go from ~3e9 to ~3e5. A naive
    # "backwards means rollover" rule would add 71.6 min here.
    u = MicrosUnwrapper()
    u.update(3_000_000_000)
    _, reset = u.update(300_000)
    assert reset


def test_monotonic_over_two_wraps():
    u = MicrosUnwrapper()
    out = []
    t = MICROS_WRAP - 50_000
    for _ in range(int(2.2 * MICROS_WRAP / 5000)):
        out.append(u.update(t % MICROS_WRAP)[0])
        t += 5000
    assert all(b - a == 5000 for a, b in zip(out, out[1:]))


# ---------------------------------------------------------------- clock sync
def test_clock_sync_recovers_offset_under_jitter():
    rng = random.Random(0)
    offset_ns = 1_700_000_000_000_000_000
    cs = ClockSync(window_s=10.0)
    errors = []
    for k in range(5000):                    # 25 s at 200 Hz
        esp_us = 1_000_000 + k * 5000
        latency_ns = 400_000 + int(rng.expovariate(1 / 3e6))   # 0.4 ms floor + ~3 ms jitter
        cs.update(esp_us, offset_ns + esp_us * 1000 + latency_ns)
        if k > 400:
            errors.append(cs.to_host_ns(esp_us) - (offset_ns + esp_us * 1000))
    # Stamps should sit at the latency floor, not wander with the jitter.
    assert max(errors) < 600_000
    assert min(errors) >= 400_000


def test_clock_sync_tracks_drift():
    ppm = 40e-6
    cs = ClockSync(window_s=5.0)
    offset = 10**18
    for k in range(60 * 200):                # 60 s at 200 Hz
        esp_us = k * 5000
        host = offset + int(esp_us * 1000 * (1 + ppm)) + 500_000
        cs.update(esp_us, host)
    err = cs.to_host_ns(esp_us) - (offset + int(esp_us * 1000 * (1 + ppm)))
    assert abs(err - 500_000) < 250_000      # within ~0.25 ms despite 2.4 ms total drift


def test_clock_sync_reset():
    cs = ClockSync()
    cs.update(1, 10)
    cs.reset()
    assert not cs.ready
    with pytest.raises(RuntimeError):
        cs.to_host_ns(1)
