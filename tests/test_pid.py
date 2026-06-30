from aeronusa.control.pid import PID


def test_proportional_only():
    pid = PID(2.0, 0.0, 0.0)
    assert pid.update(1.0, 0.1) == 2.0


def test_output_clamp():
    pid = PID(10.0, 0.0, 0.0, output_limits=(-1.0, 1.0))
    assert pid.update(5.0, 0.1) == 1.0
    assert pid.update(-5.0, 0.1) == -1.0


def test_integral_accumulates_and_clamps():
    pid = PID(0.0, 1.0, 0.0, integral_limits=(-0.5, 0.5))
    pid.update(1.0, 1.0)             # integral -> 1.0, clamped to 0.5
    assert pid.update(1.0, 1.0) == 0.5


def test_derivative_on_error():
    pid = PID(0.0, 0.0, 1.0)
    assert pid.update(0.0, 0.1) == 0.0      # first sample: no history
    assert abs(pid.update(1.0, 0.1) - 10.0) < 1e-9   # (1-0)/0.1


def test_dt_zero_holds_last_output():
    pid = PID(1.0, 0.0, 0.0)
    pid.update(1.0, 0.1)
    assert pid.update(99.0, 0.0) == pid.output


def test_reset_clears_state():
    pid = PID(0.0, 1.0, 0.0)
    pid.update(1.0, 1.0)
    pid.reset()
    assert pid._integral == 0.0
    assert pid._prev_error is None


def test_from_gains():
    from collections import namedtuple
    g = namedtuple("G", ["kp", "ki", "kd"])(2.0, 0.0, 0.0)
    pid = PID.from_gains(g)
    assert pid.update(1.0, 0.1) == 2.0
