"""
Gate approach (front camera) - classical HSV path.

Detect the orange gate opening, strafe + adjust altitude to keep it centered
while flying forward, then commit to a short blind forward burst to pass through.

Front-cam mapping (camera faces forward):
    gate RIGHT in image (ex > 0)  -> strafe RIGHT (+vy)
    gate LOW in image  (ey > 0)   -> descend      (+vz, NED down)
    forward approach = steady +vx until close, then a timed pass-through.

"Close" = solvePnP distance <= GATE_PASS_DISTANCE_M, or (fallback) the gate
fills >= GATE_PASS_AREA_FRAC of the frame. Flip GATE_INVERT_* on the bench if
the drone strafes/climbs the wrong way.
"""

import time

import cv2

from aeronusa.control.pid import PID
from aeronusa.mission.base import Mission, register, ensure_airborne, open_camera_bg
from aeronusa.sensors.camera import Camera
from aeronusa.util.applog import get_logger
from aeronusa.util.rate import Rate
from aeronusa.vision.color import HSVColor
from aeronusa.vision.gate import GateDetector, GateTypeTracker
from aeronusa.vision.geometry import camera_matrix_from_fov

log = get_logger("mission.gate_approach")


@register("gate_approach")
class GateApproachMission(Mission):

    def columns(self):
        return ["dt", "found", "ex", "ey", "dist_m", "area_frac",
                "vx_cmd", "vy_cmd", "vz_cmd", "gate_type", "phase"]

    def run(self, vehicle, logger, settings, stop_event):
        """Override: open front camera via open_camera_bg() before takeoff."""
        cam = Camera(source=settings.FRONT_CAM_SOURCE, csi=False,
                     width=settings.CSI_WIDTH, height=settings.CSI_HEIGHT)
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
        if cam is None:
            cam = Camera(source=settings.FRONT_CAM_SOURCE, csi=False,
                         width=settings.CSI_WIDTH, height=settings.CSI_HEIGHT)
            try:
                cam.open()
            except IOError as exc:
                log.error("front camera failed to open: %s", exc)
                return False
            owned = True
        else:
            owned = False
        try:
            return self._approach(vehicle, cam, logger, settings, stop_event)
        finally:
            if owned:
                cam.release()

    def _approach(self, vehicle, cam, logger, settings, stop_event):
        color = HSVColor(settings.HSV_ORANGE)
        detector = None  # built lazily once we know the frame size
        lat_pid = PID.from_gains(
            settings.LATERAL_PID,
            output_limits=(-settings.MAX_VELOCITY_MS, settings.MAX_VELOCITY_MS))
        # Vertical centering reuses the lateral gains (same "image offset ->
        # velocity" problem) but is clamped to the climb limit.
        vert_pid = PID.from_gains(
            settings.LATERAL_PID,
            output_limits=(-settings.MAX_CLIMB_MS, settings.MAX_CLIMB_MS))
        lat_sign = -1.0 if settings.GATE_INVERT_LATERAL else 1.0
        vert_sign = -1.0 if settings.GATE_INVERT_VERTICAL else 1.0

        rate = Rate(settings.LOOP_HZ)
        rate.reset()
        deadline = time.time() + settings.GATE_TIMEOUT_S
        type_tracker = GateTypeTracker(
            min_consecutive=getattr(settings, 'GATE_TYPE_MIN_FRAMES', 5))
        log.info("approaching gate (Ctrl+C to stop)")

        debug = getattr(settings, "ALIGN_DEBUG_PREVIEW", False)
        win_name = "gate_approach [DEBUG]"

        while time.time() < deadline and not stop_event.is_set():
            dt = rate.sleep()
            vehicle.pump()

            ok, frame = cam.read()
            if not ok:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                continue
            if detector is None:
                camera_matrix = camera_matrix_from_fov(
                    frame.shape[1], frame.shape[0], settings.FRONT_CAM_HFOV_DEG)
                detector = GateDetector(
                    color, min_area_frac=settings.GATE_MIN_AREA_FRAC,
                    opening_m=settings.GATE_OPENING_M,
                    camera_matrix=camera_matrix)

            det = detector.detect(frame)
            gate_type = type_tracker.update(detector.classify_type(frame))
            if det is None:
                vehicle.send_velocity_body(0.0, 0.0, 0.0)
                lat_pid.reset()
                vert_pid.reset()
                logger.log({"dt": round(dt, 4), "found": 0,
                            "gate_type": gate_type, "phase": "search"})
                continue

            ex, ey = det.offset
            area_frac = det.area / float(frame.shape[0] * frame.shape[1])
            close = (det.distance_m is not None
                     and det.distance_m <= settings.GATE_PASS_DISTANCE_M) \
                or area_frac >= settings.GATE_PASS_AREA_FRAC
            if close:
                log.info("gate close (type=%s dist=%s area=%.2f) -> pass through",
                         gate_type,
                         ("%.2f" % det.distance_m) if det.distance_m else "n/a",
                         area_frac)
                self._last_gate_type = gate_type
                self._pass_through(vehicle, logger, settings, stop_event)
                return True

            vy = lat_sign * lat_pid.update(ex, dt)
            vz = vert_sign * vert_pid.update(ey, dt)   # ey>0 (gate low) -> down
            vx = settings.GATE_APPROACH_SPEED_MS
            vehicle.send_velocity_body(vx, vy, vz)

            logger.log({"dt": round(dt, 4), "found": 1,
                        "ex": round(ex, 4), "ey": round(ey, 4),
                        "dist_m": round(det.distance_m, 3) if det.distance_m
                        else "", "area_frac": round(area_frac, 4),
                        "vx_cmd": round(vx, 3), "vy_cmd": round(vy, 3),
                        "vz_cmd": round(vz, 3),
                        "gate_type": gate_type, "phase": "approach"})

            if debug:
                cv2.imshow(win_name, frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    log.info("debug preview: 'q' pressed -> stopping")
                    stop_event.set()
                    break

        if debug:
            cv2.destroyAllWindows()
        log.info("gate approach ended (timeout/stop)")
        return False

    def _pass_through(self, vehicle, logger, settings, stop_event):
        rate = Rate(settings.LOOP_HZ)
        rate.reset()
        end = time.time() + settings.GATE_PASS_SECONDS
        speed = settings.GATE_APPROACH_SPEED_MS
        while time.time() < end and not stop_event.is_set():
            dt = rate.sleep()
            vehicle.send_velocity_body(speed, 0.0, 0.0)
            logger.log({"dt": round(dt, 4), "found": 0,
                        "vx_cmd": round(speed, 3), "phase": "pass"})
        vehicle.send_velocity_body(0.0, 0.0, 0.0)
        log.info("passed through gate")
