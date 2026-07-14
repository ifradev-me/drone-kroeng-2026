import threading

from aeronusa import settings
from aeronusa.control.pid import PID
from aeronusa.mission import available_missions, get_mission
from aeronusa.mission.base import ensure_airborne
from aeronusa.mission.centering import velocity_from_error

EXPECTED = {"altitude_hold", "align_marker", "gate_approach", "payload_drop",
            "precision_land", "line_follow", "corridor_center",
            "mission_regional", "mission_final"}


def test_all_missions_registered():
    assert EXPECTED <= set(available_missions())
    for name in EXPECTED:
        assert get_mission(name)().columns() is not None


def test_velocity_from_error_signs():
    vlim = (-1.0, 1.0)
    lat = PID.from_gains(settings.LATERAL_PID, output_limits=vlim)
    fwd = PID.from_gains(settings.FORWARD_PID, output_limits=vlim)
    vx, vy = velocity_from_error(0.5, -0.5, lat, fwd, 0.1)
    assert vx > 0 and vy > 0          # marker right+top -> forward+right
    lat.reset()
    fwd.reset()
    vx, vy = velocity_from_error(-0.5, 0.5, lat, fwd, 0.1)
    assert vx < 0 and vy < 0


class _FakeVehicle(object):
    def __init__(self, alt):
        self._alt = alt
        self.armed = False
        self.took_off = False
        self.mode = None

    def set_mode(self, m):
        self.mode = m

    def arm(self):
        self.armed = True

    def takeoff(self, alt):
        self.took_off = True

    def pump(self):
        pass

    def get_relative_altitude(self):
        return self._alt


def test_ensure_airborne_guided_only():
    v = _FakeVehicle(0.0)
    assert ensure_airborne(v, settings, threading.Event(), False) is True
    assert v.mode == "GUIDED" and not v.armed and not v.took_off


def test_ensure_airborne_takeoff_reached():
    v = _FakeVehicle(settings.TARGET_ALTITUDE_M)
    assert ensure_airborne(v, settings, threading.Event(), True) is True
    assert v.armed and v.took_off


def test_ensure_airborne_not_reached():
    v = _FakeVehicle(0.0)
    stop = threading.Event()
    stop.set()
    assert ensure_airborne(v, settings, stop, True) is False

def test_mission_run_lands_on_failure():
    from aeronusa.mission.base import Mission
    class FailingMission(Mission):
        LANDS_WHEN_DONE = False
        def execute(self, vehicle, logger, settings, stop_event):
            return False # simulate failure

    v = _FakeVehicle(settings.TARGET_ALTITUDE_M)
    m = FailingMission()
    
    # Even if ALIGN_DO_TAKEOFF is False, failure should result in a land() call
    settings.ALIGN_DO_TAKEOFF = False
    
    # Monkey-patch land to track it
    land_called = False
    def mock_land():
        nonlocal land_called
        land_called = True
    v.land = mock_land
    
    # We fake ensure_airborne by overriding mode
    v.mode = "GUIDED"
    
    result = m.run(v, None, settings, threading.Event())
    
    assert result is False
    assert land_called is True
