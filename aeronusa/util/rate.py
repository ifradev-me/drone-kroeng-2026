"""Fixed-rate loop helper (think rospy.Rate, but no ROS)."""

import time


class Rate(object):
    """Maintain a target loop frequency and report the real loop dt.

    Usage:
        rate = Rate(15)
        rate.reset()
        while running:
            dt = rate.sleep()   # sleeps the remainder of the period
            ... do work, use dt for PID ...
    """

    def __init__(self, hz):
        if hz <= 0:
            raise ValueError("hz must be > 0")
        self.period = 1.0 / hz
        self._last = None

    def reset(self):
        self._last = None

    def sleep(self):
        """Sleep until the next tick. Returns actual dt since last tick (s)."""
        now = time.monotonic()
        if self._last is None:
            self._last = now
            return self.period
        remaining = self.period - (now - self._last)
        if remaining > 0:
            time.sleep(remaining)
        end = time.monotonic()
        dt = end - self._last
        self._last = end
        return dt
