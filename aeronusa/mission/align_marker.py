"""
Align-to-marker mission: center the drone over an ArUco marker using the bottom
camera. This is the reusable core behind WP1/WP4 hold, the payload-drop line-up,
and (later) precision landing.

Control chain (the project's standard pattern):
    bottom cam -> ArUco detect -> centering_error -> PID -> body velocity -> FC

Camera->body mapping (nominal; bench-verify and flip via settings if wrong):
    marker RIGHT of center (ex > 0)      -> move RIGHT   (+vy)
    marker toward TOP of image (ey < 0)  -> move FORWARD (+vx)
assuming the bottom camera faces down with image-top toward the drone's nose.

Testing: works as a hybrid SITL test - run ArduCopter SITL for the vehicle and
point a laptop webcam (BOTTOM_CAM_CSI=False) at a printed marker; move the
marker and watch the commanded velocities respond.
"""

import time

from aeronusa.control.pid import PID
from aeronusa.mission.base import Mission, register
from aeronusa.mission.centering import velocity_from_error
from aeronusa.sensors.camera import Camera
from aeronusa.vision.aruco import ArucoDetector
from aeronusa.vision.geometry import centering_error
from aeronusa.util.applog import get_logger
from aeronusa.util.rate import Rate

log = get_logger("mission.align_marker")


@register("align_marker")
class AlignMarkerMission(Mission):

    def columns(self):
        return ["dt", "found", "marker_id", "ex", "ey",
                "vx_cmd", "vy_cmd", "settled"]

    def execute(self, vehicle, logger, settings, stop_event):
        detector = ArucoDetector(settings.ARUCO_DICT)
        cam = Camera(source=settings.BOTTOM_CAM_SOURCE,
                     csi=settings.BOTTOM_CAM_CSI,
                     width=settings.CSI_WIDTH, height=settings.CSI_HEIGHT,
                     fps=settings.CSI_FPS, flip_method=settings.CSI_FLIP_METHOD)
        try:
            cam.open()
        except IOError as exc:
            log.error("bottom camera failed to open: %s", exc)
            return False
        try:
            aligned = self._align(vehicle, cam, detector, logger, settings,
                                  stop_event)
            log.info("alignment result: %s", "ALIGNED" if aligned else "timed out")
            return aligned
        finally:
            cam.release()

    def _align(self, vehicle, cam, detector, logger, settings, stop_event):
        target_id = settings.ALIGN_TARGET_ID
        v_limit = (-settings.MAX_VELOCITY_MS, settings.MAX_VELOCITY_MS)
        lat_pid = PID.from_gains(settings.LATERAL_PID, output_limits=v_limit)
        fwd_pid = PID.from_gains(settings.FORWARD_PID, output_limits=v_limit)
        lat_sign = -1.0 if settings.ALIGN_INVERT_LATERAL else 1.0
        fwd_sign = -1.0 if settings.ALIGN_INVERT_FORWARD else 1.0

        rate = Rate(settings.LOOP_HZ)
        rate.reset()
        deadline = time.time() + settings.ALIGN_TIMEOUT_S
        settled = 0
        log.info("aligning to marker id=%d (q-less; Ctrl+C to stop)", target_id)

        while time.time() < deadline and not stop_event.is_set():
            dt = rate.sleep()
            vehicle.pump()

            ok, frame = cam.read()
            if not ok:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)  # hold on bad frame
                continue

            marker = detector.find(frame, target_id)
            if marker is None:
                # Target not visible: hold, reset PIDs to avoid integral windup.
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                lat_pid.reset()
                fwd_pid.reset()
                settled = 0
                logger.log({"dt": round(dt, 4), "found": 0,
                            "marker_id": target_id, "vx_cmd": 0.0,
                            "vy_cmd": 0.0, "settled": settled})
                continue

            ex, ey = centering_error(marker.center, frame.shape)
            vx, vy = velocity_from_error(ex, ey, lat_pid, fwd_pid, dt,
                                         lat_sign, fwd_sign)
            vehicle.send_velocity_body(vx, vy, 0.0)

            if abs(ex) < settings.ALIGN_TOLERANCE \
                    and abs(ey) < settings.ALIGN_TOLERANCE:
                settled += 1
            else:
                settled = 0

            logger.log({"dt": round(dt, 4), "found": 1, "marker_id": target_id,
                        "ex": round(ex, 4), "ey": round(ey, 4),
                        "vx_cmd": round(vx, 3), "vy_cmd": round(vy, 3),
                        "settled": settled})

            if settled >= settings.ALIGN_SETTLE_FRAMES:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                return True

        return False
