"""
Altitude-hold smoke test - the first end-to-end mission.

Purpose: exercise the whole stack against SITL (connect -> GUIDED -> arm ->
takeoff -> streamed velocity setpoints -> land) and prove the PID +
FlightLogger + Rate plumbing works BEFORE any camera/lidar exists.

This is NOT a competition mission; it is the "hello world" of this codebase
and the template every real mission phase will follow.
"""

import time

from aeronusa.control.pid import PID
from aeronusa.mission.base import Mission, register, wait_for_altitude
from aeronusa.util.applog import get_logger
from aeronusa.util.rate import Rate

log = get_logger("mission.altitude_hold")


@register("altitude_hold")
class AltitudeHoldMission(Mission):

    def columns(self):
        return ["dt", "alt", "target_alt", "error", "vz_cmd", "p", "i", "d"]

    def run(self, vehicle, logger, settings, stop_event):
        target = settings.TARGET_ALTITUDE_M

        log.info("GUIDED + arm + takeoff to %.2f m", target)
        vehicle.set_mode("GUIDED")
        vehicle.arm()
        vehicle.takeoff(target)

        if not wait_for_altitude(vehicle, target, settings, stop_event):
            log.warning("did not reach target altitude in time; landing")
            vehicle.land()
            return

        pid = PID.from_gains(
            settings.ALTITUDE_PID,
            output_limits=(-settings.MAX_CLIMB_MS, settings.MAX_CLIMB_MS))

        rate = Rate(settings.LOOP_HZ)
        rate.reset()
        deadline = time.time() + settings.HOLD_SECONDS
        log.info("holding altitude for %.0f s", settings.HOLD_SECONDS)

        while time.time() < deadline and not stop_event.is_set():
            dt = rate.sleep()
            vehicle.pump()
            alt = vehicle.get_relative_altitude()
            if alt is None:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                continue  # no telemetry yet; keep the loop alive

            error = target - alt
            climb = pid.update(error, dt)           # +climb means "go up"
            vehicle.send_velocity_body(0.0, 0.0, -climb)  # body z is DOWN

            logger.log({
                "dt": round(dt, 4),
                "alt": round(alt, 3),
                "target_alt": target,
                "error": round(error, 3),
                "vz_cmd": round(-climb, 3),
                "p": round(pid.p_term, 4),
                "i": round(pid.i_term, 4),
                "d": round(pid.d_term, 4),
            })

        log.info("hold complete; landing")
        vehicle.land()
