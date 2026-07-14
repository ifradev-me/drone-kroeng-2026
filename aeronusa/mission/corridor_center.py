"""
Corridor centering (Misi 2/3, RPLIDAR A2) - hold lateral center through the
Double/Triple gate tunnel while driving forward.

The relay: the front camera (gate_approach) gets us centered at the mouth and
commits us in; this mission then keeps us off the walls through the short
tunnel using the lidar's left/right wall distances. Single Gate has NO walls ->
use the camera, not this mission.

lidar error_m > 0 means closer to the LEFT wall -> move RIGHT (+vy).
Flip CORRIDOR_INVERT_LATERAL if it drives into a wall on the bench.
"""

import time

from aeronusa.control.pid import PID
from aeronusa.mission.base import Mission, register
from aeronusa.sensors.lidar import RPLidar, corridor_error
from aeronusa.util.applog import get_logger
from aeronusa.util.rate import Rate

log = get_logger("mission.corridor_center")


@register("corridor_center")
class CorridorCenterMission(Mission):

    def columns(self):
        return ["dt", "found", "left_m", "right_m", "error_m", "vx_cmd",
                "vy_cmd"]

    def execute(self, vehicle, logger, settings, stop_event):
        lidar = RPLidar(settings.LIDAR_PORT, settings.LIDAR_BAUD,
                        settings.LIDAR_MOTOR_PWM)
        try:
            lidar.start()
        except Exception as exc:  # device/driver errors are hardware-specific
            log.error("lidar failed to start: %s", exc)
            return False
        try:
            return self._center(vehicle, lidar, logger, settings, stop_event)
        finally:
            lidar.stop()

    def _center(self, vehicle, lidar, logger, settings, stop_event):
        lat_pid = PID.from_gains(
            settings.CORRIDOR_LATERAL_PID,
            output_limits=(-settings.MAX_VELOCITY_MS, settings.MAX_VELOCITY_MS))
        lat_sign = -1.0 if settings.CORRIDOR_INVERT_LATERAL else 1.0
        forward = settings.CORRIDOR_FORWARD_MS
        
        ever_found = False
        slow_forward = forward * getattr(settings, 'CORRIDOR_SLOW_FACTOR', 0.5)

        rate = Rate(settings.LOOP_HZ)
        rate.reset()
        deadline = time.time() + settings.CORRIDOR_SECONDS
        log.info("centering through corridor for %.1f s", settings.CORRIDOR_SECONDS)

        while time.time() < deadline and not stop_event.is_set():
            dt = rate.sleep()
            vehicle.pump()

            scan = lidar.get_latest_scan()
            if scan is None:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                continue
                
            found, error_m, left, right = corridor_error(
                scan, settings.LIDAR_LEFT_DEG, settings.LIDAR_RIGHT_DEG,
                settings.LIDAR_SECTOR_HALF_DEG, settings.LIDAR_MAX_WALL_M,
                getattr(settings, 'LIDAR_MIN_DIST_M', 0.05))

            if not found:
                # No two walls in view: keep going straight, hold lateral.
                speed = slow_forward if ever_found else forward
                
                vehicle.send_velocity_body(speed, 0.0, 0.0)
                lat_pid.reset()
                logger.log({"dt": round(dt, 4), "found": 0,
                            "left_m": round(left, 3) if left else "",
                            "right_m": round(right, 3) if right else "",
                            "vx_cmd": round(speed, 3), "vy_cmd": 0.0})
                continue

            ever_found = True
            vy = lat_sign * lat_pid.update(error_m, dt)
            vehicle.send_velocity_body(forward, vy, 0.0)
            logger.log({"dt": round(dt, 4), "found": 1,
                        "left_m": round(left, 3), "right_m": round(right, 3),
                        "error_m": round(error_m, 4),
                        "vx_cmd": round(forward, 3), "vy_cmd": round(vy, 3)})

        vehicle.send_velocity_body(0.0, 0.0, 0.0)
        log.info("corridor centering complete")
        return not stop_event.is_set()
