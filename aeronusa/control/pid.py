"""
Single-axis PID controller.

Plain, dependency-free, frame-agnostic: feed it an error and a dt, get a
control output back. Use one instance per corrected axis (see settings).
The P/I/D terms are exposed as attributes so the FlightLogger can record them.
"""


class PID(object):
    """A PID controller with output clamping and integral anti-windup.

    Args:
        kp, ki, kd: gains.
        output_limits: (low, high) clamp on the output; None disables a side.
        integral_limits: (low, high) clamp on the integral accumulator to
            prevent windup; None disables a side.
    """

    def __init__(self, kp, ki, kd, output_limits=(None, None),
                 integral_limits=(None, None)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_low, self.out_high = output_limits
        self.i_low, self.i_high = integral_limits

        self._integral = 0.0
        self._prev_error = None

        # Exposed for logging/inspection.
        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0
        self.output = 0.0

    @classmethod
    def from_gains(cls, gains, output_limits=(None, None),
                   integral_limits=(None, None)):
        """Build from a settings.PIDGains namedtuple."""
        return cls(gains.kp, gains.ki, gains.kd, output_limits, integral_limits)

    def reset(self):
        """Clear integral and derivative history (call between mission phases)."""
        self._integral = 0.0
        self._prev_error = None
        self.p_term = self.i_term = self.d_term = self.output = 0.0

    def update(self, error, dt):
        """Compute the control output for the given error over dt seconds."""
        if dt <= 0.0:
            return self.output  # no time elapsed -> hold last output

        # Proportional
        self.p_term = self.kp * error

        # Integral with anti-windup clamp
        self._integral += error * dt
        self._integral = _clamp(self._integral, self.i_low, self.i_high)
        self.i_term = self.ki * self._integral

        # Derivative on error (first sample has no history)
        if self._prev_error is None:
            self.d_term = 0.0
        else:
            self.d_term = self.kd * (error - self._prev_error) / dt
        self._prev_error = error

        self.output = _clamp(self.p_term + self.i_term + self.d_term,
                             self.out_low, self.out_high)
        return self.output


def _clamp(value, low, high):
    if low is not None and value < low:
        return low
    if high is not None and value > high:
        return high
    return value
