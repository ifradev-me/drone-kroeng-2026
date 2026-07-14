"""
Mission base class + registry.

A Mission encapsulates one autonomous behavior. Each phase implements execute()
- the control loop (use util.Rate to stay >= 10 Hz) that assumes the vehicle is
ALREADY airborne in GUIDED. The base run() wraps execute() with takeoff/land so
a phase is runnable standalone (main.py --mission <name>); the sequencer
(mission/sequence.py) calls execute() directly so the whole run flies on a
SINGLE takeoff. Missions receive the shared Vehicle, a logger, the settings
module, and a stop Event for clean shutdown (Ctrl+C / abort).

Concrete missions register themselves with @register("name").
"""

import threading
import time

from aeronusa.util.applog import get_logger
from aeronusa.util.rate import Rate

_log = get_logger("mission")
_REGISTRY = {}


def open_camera_bg(vehicle, cam, settings, stop_event, log=None):
    """Open *cam* in a daemon background thread while pumping MAVLink heartbeats.

    cv2.VideoCapture on Windows/DirectShow can take 20-30 s to init.  If the
    main thread calls cam.open() directly it blocks vehicle.pump(), which lets
    the ELS watchdog fire.  This helper moves the blocking call off the main
    thread so pump() keeps running throughout.

    Returns True on success, False if the camera never opened or raised IOError.
    Call this from a mission's run() BEFORE ensure_airborne() so the slow init
    happens on the ground before the watchdog matters.
    """
    if log is None:
        log = _log
    cam_exc = [None]

    def _open():
        try:
            cam.open()
        except IOError as exc:
            cam_exc[0] = exc

    t = threading.Thread(target=_open, daemon=True)
    t.start()
    log.info("opening camera (background thread)...")

    cam_timeout = getattr(settings, "CAM_INIT_TIMEOUT_S", 60.0)
    rate = Rate(settings.LOOP_HZ)
    rate.reset()
    deadline = time.time() + cam_timeout
    while t.is_alive() and time.time() < deadline and not stop_event.is_set():
        vehicle.pump()
        rate.sleep()

    if t.is_alive():
        log.error("camera did not open within %.0fs; aborting", cam_timeout)
        return False
    if cam_exc[0] is not None:
        log.error("camera failed to open: %s", cam_exc[0])
        return False
    log.info("camera ready")
    return True


def wait_for_altitude(vehicle, target, settings, stop_event, timeout=30):
    """Block (at loop rate) until the vehicle is within tolerance of target
    altitude, or timeout. Returns True if reached, False otherwise.

    Shared by every mission that climbs before doing its work.
    """
    rate = Rate(settings.LOOP_HZ)
    rate.reset()
    deadline = time.time() + timeout
    while time.time() < deadline and not stop_event.is_set():
        rate.sleep()
        vehicle.pump()
        alt = vehicle.get_relative_altitude()
        if alt is not None and alt >= target - settings.ALTITUDE_TOLERANCE_M:
            return True
    return False


def ensure_airborne(vehicle, settings, stop_event, do_takeoff, altitude=None):
    """Put the vehicle in GUIDED and make sure it is flying.

    do_takeoff=True  -> arm + GUIDED takeoff, wait to reach altitude (SITL /
                        standalone runs).
    do_takeoff=False -> just engage GUIDED; assume the pilot already took off
                        manually (real semi-auto flight). Returns True.

    Returns True if airborne/ready, False if the climb did not complete.
    """
    vehicle.set_mode("GUIDED")
    if not do_takeoff:
        return True
    alt = settings.TARGET_ALTITUDE_M if altitude is None else altitude
    vehicle.arm()
    vehicle.takeoff(alt)
    return wait_for_altitude(vehicle, alt, settings, stop_event)


def register(name):
    """Class decorator: register a mission under a CLI-selectable name."""
    def deco(cls):
        cls.name = name
        _REGISTRY[name] = cls
        return cls
    return deco


def get_mission(name):
    if name not in _REGISTRY:
        raise ValueError("unknown mission %r; available: %s"
                         % (name, sorted(_REGISTRY)))
    return _REGISTRY[name]


def available_missions():
    return sorted(_REGISTRY)


class Mission(object):
    name = "mission"
    # True for terminal phases that land themselves (e.g. precision_land) so the
    # standalone wrapper / sequencer does not command a second landing.
    LANDS_WHEN_DONE = False

    def columns(self):
        """CSV columns this mission logs (excluding the auto 't'/'wall')."""
        return []

    def execute(self, vehicle, logger, settings, stop_event):
        """Run the phase, assuming the vehicle is ALREADY airborne in GUIDED.

        Return True on success. Implementations MUST:
          - check stop_event frequently and exit safely if it is set,
          - stream setpoints at >= 10 Hz (use util.Rate); never block the loop,
          - NOT take off and NOT land (unless terminal + LANDS_WHEN_DONE).
        """
        raise NotImplementedError

    def run(self, vehicle, logger, settings, stop_event):
        """Standalone runner: (optional) takeoff -> execute -> land.

        Sequences bypass this and call execute() directly so the drone flies the
        whole mission on one takeoff.
        """
        owns_flight = settings.ALIGN_DO_TAKEOFF
        if not ensure_airborne(vehicle, settings, stop_event, owns_flight):
            _log.warning("%s: did not reach altitude; aborting", self.name)
            vehicle.land()
            return False
        ok = self.execute(vehicle, logger, settings, stop_event)
        if not self.LANDS_WHEN_DONE:
            vehicle.land()
        return ok
