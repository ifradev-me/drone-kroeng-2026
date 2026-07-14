"""
Payload drop (bottom camera) - classical HSV path.

Center over the solid RED box, then release the first-aid kit via the MG90S
servo (MAV_CMD_DO_SET_SERVO). Reuses the shared bottom-cam centering helper.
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

log = get_logger("mission.payload_drop")


@register("payload_drop")
class PayloadDropMission(Mission):

    def columns(self):
        return ["dt", "found", "ex", "ey", "vx_cmd", "vy_cmd", "settled",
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
            ok = self.execute(vehicle, logger, settings, stop_event, cam=cam)
            if not self.LANDS_WHEN_DONE:
                vehicle.land()
            return ok
        finally:
            cam.release()

    def execute(self, vehicle, logger, settings, stop_event, cam=None):
        detector = TargetDetector(HSVColor(settings.HSV_RED),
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
            # Make sure the latch is holding before we go hunting for the box.
            vehicle.set_servo(settings.DROP_SERVO_CHANNEL,
                              settings.DROP_SERVO_CLOSED_PWM)

            dropped = self._center_then_drop(vehicle, cam, detector, logger,
                                             settings, stop_event)
            if dropped:
                log.info("payload released")
            else:
                log.warning("could not center on the red box; NOT dropping")
            return dropped
        finally:
            if owned:
                cam.release()

    def _center_then_drop(self, vehicle, cam, detector, logger, settings,
                          stop_event):
        v_limit = (-settings.MAX_VELOCITY_MS, settings.MAX_VELOCITY_MS)
        lat_pid = PID.from_gains(settings.LATERAL_PID, output_limits=v_limit)
        fwd_pid = PID.from_gains(settings.FORWARD_PID, output_limits=v_limit)
        lat_sign = -1.0 if settings.ALIGN_INVERT_LATERAL else 1.0
        fwd_sign = -1.0 if settings.ALIGN_INVERT_FORWARD else 1.0

        rate = Rate(settings.LOOP_HZ)
        rate.reset()
        deadline = time.time() + settings.ALIGN_TIMEOUT_S
        settled = 0
        log.info("centering on the red box (Ctrl+C to stop)")

        while time.time() < deadline and not stop_event.is_set():
            dt = rate.sleep()
            vehicle.pump()

            ok, frame = cam.read()
            if not ok:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                continue

            target = detector.detect(frame)
            if not target.found:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                lat_pid.reset()
                fwd_pid.reset()
                settled = 0
                logger.log({"dt": round(dt, 4), "found": 0, "settled": 0,
                            "phase": "search"})
                continue

            ex, ey = target.offset
            vx, vy = velocity_from_error(ex, ey, lat_pid, fwd_pid, dt,
                                         lat_sign, fwd_sign)
            vehicle.send_velocity_body(vx, vy, 0.0)

            if abs(ex) < settings.ALIGN_TOLERANCE \
                    and abs(ey) < settings.ALIGN_TOLERANCE:
                settled += 1
            else:
                settled = 0

            logger.log({"dt": round(dt, 4), "found": 1,
                        "ex": round(ex, 4), "ey": round(ey, 4),
                        "vx_cmd": round(vx, 3), "vy_cmd": round(vy, 3),
                        "settled": settled, "phase": "center"})

            if settled >= settings.ALIGN_SETTLE_FRAMES:
                self._release(vehicle, logger, settings, stop_event)
                return True

        return False

    def _release(self, vehicle, logger, settings, stop_event):
        log.info("centered -> releasing payload")
        vehicle.send_velocity_body(0.0, 0.0, 0.0)
        vehicle.set_servo(settings.DROP_SERVO_CHANNEL,
                          settings.DROP_SERVO_OPEN_PWM)
        # Hold position briefly so the kit clears the bay before moving on.
        rate = Rate(settings.LOOP_HZ)
        rate.reset()
        end = time.time() + settings.DROP_SETTLE_HOLD_S
        while time.time() < end and not stop_event.is_set():
            dt = rate.sleep()
            vehicle.send_velocity_body(0.0, 0.0, 0.0)
            logger.log({"dt": round(dt, 4), "found": 1, "phase": "drop"})
