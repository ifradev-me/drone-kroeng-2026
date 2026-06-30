import pytest

from aeronusa.util.rate import Rate


def test_first_sleep_returns_period_without_blocking():
    r = Rate(10)
    assert abs(r.sleep() - 0.1) < 1e-9   # first call sets baseline, returns period


def test_maintains_target_rate():
    r = Rate(50)             # target 0.02 s/loop
    r.reset()
    r.sleep()
    dts = [r.sleep() for _ in range(8)]
    avg = sum(dts) / len(dts)
    # Throttled near 0.02 s. Band is wide: Windows' timer granularity is ~15 ms,
    # so individual sleeps are coarse - the average just proves it isn't free-running.
    assert 0.012 <= avg <= 0.05


def test_invalid_hz_raises():
    with pytest.raises(ValueError):
        Rate(0)
