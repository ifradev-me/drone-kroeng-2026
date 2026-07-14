"""
Line following (Misi 4, bottom camera) - classical HSV path.

Follow the BLACK dashed line: strafe to keep it centered (vy), yaw to align with
its heading (yaw_rate), and creep forward (vx). Stop when the end ArUco marker
(WP5) is seen, or the line is lost for LINE_LOST_FRAMES (end of dashes), or on
timeout.

Bottom-cam mapping (image-top toward the nose):
    line RIGHT of center (offset_x > 0) -> strafe RIGHT (+vy)
    line leans RIGHT (angle > 0)        -> yaw RIGHT    (+yaw_rate)
Flip LINE_INVERT_LATERAL / LINE_INVERT_YAW on the bench if it tracks backwards.
"""

import time

from aeronusa.control.pid import PID
from aeronusa.mission.base import Mission, register, ensure_airborne, open_camera_bg
from aeronusa.sensors.camera import Camera
from aeronusa.util.applog import get_logger
from aeronusa.util.rate import Rate
from aeronusa.vision.aruco import ArucoDetector
from aeronusa.vision.color import HSVColor
from aeronusa.vision.line import LineDetector

log = get_logger("mission.line_follow")


@register("line_follow")
class LineFollowMission(Mission):

    def columns(self):
        return ["dt", "found", "offset_x", "angle", "vx_cmd", "vy_cmd",
                "yaw_cmd", "phase"]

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
        detector = LineDetector(HSVColor(settings.HSV_BLACK),
                                min_pixels=settings.LINE_MIN_PIXELS,
                                roi_top_frac=settings.LINE_ROI_TOP_FRAC)
        end_id = settings.LINE_END_MARKER_ID
        aruco = ArucoDetector(settings.ARUCO_DICT) if end_id >= 0 else None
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
            reason = self._follow(vehicle, cam, detector, aruco, logger,
                                  settings, stop_event)
            log.info("line follow ended: %s", reason)
            return reason in ("reached end marker", "line lost (end of dashes)")
        finally:
            if owned:
                cam.release()

    def _follow(self, vehicle, cam, detector, aruco, logger, settings,
                stop_event):
        lat_pid = PID.from_gains(
            settings.LATERAL_PID,
            output_limits=(-settings.MAX_VELOCITY_MS, settings.MAX_VELOCITY_MS))
        yaw_pid = PID.from_gains(
            settings.YAW_PID,
            output_limits=(-settings.MAX_YAW_RATE, settings.MAX_YAW_RATE))
        lat_sign = -1.0 if settings.LINE_INVERT_LATERAL else 1.0
        yaw_sign = -1.0 if settings.LINE_INVERT_YAW else 1.0

        rate = Rate(settings.LOOP_HZ)
        rate.reset()
        deadline = time.time() + settings.LINE_TIMEOUT_S
        misses = 0
        log.info("following the line (Ctrl+C to stop)")

        while time.time() < deadline and not stop_event.is_set():
            dt = rate.sleep()
            vehicle.pump()

            ok, frame = cam.read()
            if not ok:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                continue

            if aruco is not None and aruco.find(frame, settings.LINE_END_MARKER_ID):
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                logger.log({"dt": round(dt, 4), "found": 1, "phase": "end_marker"})
                return "reached end marker"

            line = detector.detect(frame)
            if not line.found:
                misses += 1
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                lat_pid.reset()
                yaw_pid.reset()
                logger.log({"dt": round(dt, 4), "found": 0, "phase": "search"})
                if misses >= settings.LINE_LOST_FRAMES:
                    return "line lost (end of dashes)"
                continue

            misses = 0
            offset_x = line.offset[0]
            vy = lat_sign * lat_pid.update(offset_x, dt)
            yaw_rate = yaw_sign * yaw_pid.update(line.angle_rad, dt)
            vx = settings.LINE_FOLLOW_SPEED_MS
            vehicle.send_velocity_body(vx, vy, 0.0, yaw_rate=yaw_rate)

            logger.log({"dt": round(dt, 4), "found": 1,
                        "offset_x": round(offset_x, 4),
                        "angle": round(line.angle_rad, 4),
                        "vx_cmd": round(vx, 3), "vy_cmd": round(vy, 3),
                        "yaw_cmd": round(yaw_rate, 3), "phase": "follow"})

        return "timeout/stop"
