"""
RPLIDAR A2 - 360 scan for corridor centering through the Double/Triple gates.

Two layers:
  * RPLidar  - thin device wrapper (pyrplidar is imported LAZILY inside start()
    so this module imports fine on the dev laptop without pyrplidar/hardware).
  * sector_distance / corridor_error - PURE functions on a scan, unit-testable
    on the laptop with synthetic scans (no device needed).

Scan convention: a scan is a list of (angle_deg, distance_mm). 0 deg = sensor
forward; angle increases clockwise. Verify LEFT/RIGHT sector angles against the
real mounting (settings.LIDAR_LEFT_DEG / LIDAR_RIGHT_DEG).

NOTE: corridor centering only works where there are walls (Double=1000mm,
Triple=2000mm). The Single Gate has no walls -> use the camera, not the lidar.
"""

import time


def _angle_in_sector(angle, center, half_width):
    """True if angle is within +/- half_width of center (degrees, wrap-safe)."""
    diff = abs(((angle - center + 180.0) % 360.0) - 180.0)
    return diff <= half_width


def sector_distance(scan, center_deg, half_width_deg, min_dist_m=0.05):
    """Median valid distance (meters) of scan points in an angular sector.

    Ignores zero/invalid returns and points closer than min_dist_m (self/noise).
    Returns None if the sector has no valid points. Median = robust to outliers.
    """
    vals = []
    for angle, dist_mm in scan:
        if dist_mm <= 0:
            continue
        d = dist_mm / 1000.0
        if d < min_dist_m:
            continue
        if _angle_in_sector(angle, center_deg, half_width_deg):
            vals.append(d)
    if not vals:
        return None
    vals.sort()
    n = len(vals)
    mid = n // 2
    if n % 2:
        return vals[mid]
    return (vals[mid - 1] + vals[mid]) / 2.0


def corridor_error(scan, left_deg, right_deg, half_width_deg, max_wall_m=2.0,
                   min_dist_m=0.05):
    """Lateral centering error from left vs right wall distances.

    Returns (found, error_m, left_m, right_m):
      * found   - True only if BOTH walls are seen within max_wall_m.
      * error_m - (right - left) / 2. error > 0 means the drone is closer to the
                  LEFT wall and should move RIGHT (+vy). Feed error_m to a PID.
    If a side is missing or beyond max_wall_m (no wall there), found is False and
    the caller should hold heading / let the camera lead.
    """
    left = sector_distance(scan, left_deg, half_width_deg, min_dist_m)
    right = sector_distance(scan, right_deg, half_width_deg, min_dist_m)
    if left is None or right is None:
        return (False, 0.0, left, right)
    if left > max_wall_m or right > max_wall_m:
        return (False, 0.0, left, right)
    return (True, (right - left) / 2.0, left, right)


class RPLidar(object):
    """Minimal pyrplidar wrapper. pyrplidar is imported lazily so importing this
    module never requires it (only start() does, on the Jetson)."""

    def __init__(self, port, baudrate=115200, motor_pwm=500):
        self.port = port
        self.baudrate = baudrate
        self.motor_pwm = motor_pwm
        self._lidar = None
        self._iter = None

    def start(self):
        from pyrplidar import PyRPlidar  # lazy: Jetson-only dependency
        self._lidar = PyRPlidar()
        self._lidar.connect(port=self.port, baudrate=self.baudrate, timeout=3)
        self._lidar.set_motor_pwm(self.motor_pwm)
        time.sleep(2)  # let the motor spin up
        # start_scan_express(mode) returns a generator factory; call it once.
        self._iter = self._lidar.start_scan_express(4)()

    def get_scan(self):
        """Collect one ~360 revolution as [(angle_deg, distance_mm), ...].

        Boundaries are detected with each measurement's start_flag. The exact
        pyrplidar measurement attribute names can vary by version - adjust here
        if needed (this is the only version-specific glue).
        """
        scan = []
        for meas in self._iter:
            scan.append((meas.angle, meas.distance))
            if getattr(meas, "start_flag", False) and len(scan) > 1:
                break
        return scan

    def stop(self):
        if self._lidar is not None:
            self._lidar.stop()
            self._lidar.set_motor_pwm(0)
            self._lidar.disconnect()
            self._lidar = None
            self._iter = None
