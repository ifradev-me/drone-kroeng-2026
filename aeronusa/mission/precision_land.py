"""
Precision landing (bottom camera) - classical HSV path.

Center over the solid-color landing pad (red or blue), descend ONLY while
centered, and below LAND_FINAL_ALT_M hand off to the FC's LAND mode for the
final touchdown + disarm. Reuses the shared bottom-cam centering helper.
"""

import time

from aeronusa.control.pid import PID
from aeronusa.mission.base import Mission, register, ensure_airborne, open_camera_bg
from aeronusa.mission.centering import velocity_from_error
from aeronusa.sensors.camera import Camera
from aeronusa.util.applog import get_logger
from aeronusa.util.rate import Rate
from aeronusa.vision.color import HSVColor
from aeronusa.vision.target import TargetDetector

log = get_logger("mission.precision_land")


def _pad_hsv(settings):
    if settings.LANDING_PAD_COLOR == "blue":
        return settings.HSV_BLUE
    return settings.HSV_RED


@register("precision_land")
class PrecisionLandMission(Mission):

    LANDS_WHEN_DONE = True  # terminal phase: descends then commands FC LAND

    def columns(self):
        return ["dt", "found", "ex", "ey", "alt", "vx_cmd", "vy_cmd", "vz_cmd",
                "phase"]

    def run(self, vehicle, logger, settings, stop_event):
        """Override: open bottom camera via open_camera_bg() before takeoff."""
        cam = Camera(source=settings.BOTTOM_CAM_SOURCE,
                     csi=settings.BOTTOM_CAM_CSI,
                     width=settings.CSI_WIDTH, height=settings.CSI_HEIGHT,
                     fps=settings.CSI_FPS, flip_method=settings.CSI_FLIP_METHOD)
        if not open_camera_bg(vehicle, cam, settings, stop_event, log):
            return False
        log.info("camera ready; arming and taking off")
        try:
            owns_flight = settings.ALIGN_DO_TAKEOFF
            if not ensure_airborne(vehicle, settings, stop_event, owns_flight):
                log.warning("%s: did not reach altitude; aborting", self.name)
                vehicle.land()
                return False
            return self.execute(vehicle, logger, settings, stop_event, cam=cam)
            # Note: LANDS_WHEN_DONE=True, so execute() handles the final land.
        finally:
            cam.release()

    def execute(self, vehicle, logger, settings, stop_event, cam=None):
        detector = TargetDetector(HSVColor(_pad_hsv(settings)),
                                  min_area_frac=settings.TARGET_MIN_AREA_FRAC)
        if cam is None:
            cam = Camera(source=settings.BOTTOM_CAM_SOURCE,
                         csi=settings.BOTTOM_CAM_CSI,
                         width=settings.CSI_WIDTH, height=settings.CSI_HEIGHT,
                         fps=settings.CSI_FPS, flip_method=settings.CSI_FLIP_METHOD)
            try:
                cam.open()
            except IOError as exc:
                log.error("bottom camera failed to open: %s", exc)
                return False
            owned = True
        else:
            owned = False
        try:
            reached = self._descend_on_pad(vehicle, cam, detector, logger,
                                           settings, stop_event)
            log.info("final touchdown via LAND mode")
            vehicle.land()
            return reached
        finally:
            if owned:
                cam.release()

    def _descend_on_pad(self, vehicle, cam, detector, logger, settings,
                        stop_event):
        v_limit = (-settings.MAX_VELOCITY_MS, settings.MAX_VELOCITY_MS)
        lat_pid = PID.from_gains(settings.LATERAL_PID, output_limits=v_limit)
        fwd_pid = PID.from_gains(settings.FORWARD_PID, output_limits=v_limit)
        lat_sign = -1.0 if settings.ALIGN_INVERT_LATERAL else 1.0
        fwd_sign = -1.0 if settings.ALIGN_INVERT_FORWARD else 1.0

        rate = Rate(settings.LOOP_HZ)
        rate.reset()
        deadline = time.time() + settings.ALIGN_TIMEOUT_S
        log.info("descending on pad (color=%s; Ctrl+C to stop)",
                 settings.LANDING_PAD_COLOR)

        while time.time() < deadline and not stop_event.is_set():
            dt = rate.sleep()
            vehicle.pump()

            # Prefer the TF-Mini rangefinder (AGL); fall back to relative alt.
            alt = vehicle.get_rangefinder()
            if alt is None:
                alt = vehicle.get_relative_altitude()
            if alt is not None and alt <= settings.LAND_FINAL_ALT_M:
                log.info("reached final altitude %.2f m", alt)
                return True

            # Safety: if we have NO altitude at all, hold — never descend blind.
            alt_available = alt is not None

            ok, frame = cam.read()
            if not ok:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                continue

            target = detector.detect(frame)
            if not target.found:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)  # hold, don't descend
                lat_pid.reset()
                fwd_pid.reset()
                logger.log({"dt": round(dt, 4), "found": 0,
                            "alt": round(alt, 3) if alt_available else "",
                            "vz_cmd": 0.0, "phase": "search"})
                continue

            ex, ey = target.offset
            vx, vy = velocity_from_error(ex, ey, lat_pid, fwd_pid, dt,
                                         lat_sign, fwd_sign)
            centered = (abs(ex) < settings.ALIGN_TOLERANCE
                        and abs(ey) < settings.ALIGN_TOLERANCE)
            # Only descend when centered AND altitude is known.
            vz = settings.LAND_DESCENT_MS if (centered and alt_available) else 0.0
            vehicle.send_velocity_body(vx, vy, vz)

            logger.log({"dt": round(dt, 4), "found": 1,
                        "ex": round(ex, 4), "ey": round(ey, 4),
                        "alt": round(alt, 3) if alt_available else "",
                        "vx_cmd": round(vx, 3), "vy_cmd": round(vy, 3),
                        "vz_cmd": round(vz, 3),
                        "phase": "descend" if (centered and alt_available) else "center"})

        log.info("descend loop ended (timeout/stop)")
        return False
