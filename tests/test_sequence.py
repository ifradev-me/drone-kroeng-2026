import threading

import pytest

from aeronusa import settings
from aeronusa.mission import base, get_mission
from aeronusa.mission.base import Mission
from aeronusa.mission.sequence import SequenceMission, SettingsOverlay


@pytest.fixture
def stages():
    """Register disposable fake phase missions; clean them out afterwards."""
    calls = []
    seen = []        # (name, settings.TARGET_ALTITUDE_M) the stage actually saw
    created = []

    def add(tag, ok, terminal=False):
        def execute(self, vehicle, logger, settings, stop_event):
            calls.append(self.name)
            seen.append((self.name, settings.TARGET_ALTITUDE_M))
            logger.log({"dt": 0.0})        # exercises the tagged logger
            return ok

        cls = type("Fake_" + tag, (Mission,),
                   {"LANDS_WHEN_DONE": terminal,
                    "columns": lambda self: ["dt"],
                    "execute": execute})
        cls.name = "fake_" + tag
        base._REGISTRY["fake_" + tag] = cls
        created.append("fake_" + tag)
        return cls

    add.seen = seen
    yield add, calls
    for key in created:
        base._REGISTRY.pop(key, None)


class _FakeVehicle(object):
    def __init__(self):
        self.lands = 0

    def set_mode(self, m):
        pass

    def arm(self):
        pass

    def takeoff(self, alt):
        pass

    def pump(self):
        pass

    def get_relative_altitude(self):
        return settings.TARGET_ALTITUDE_M

    def land(self):
        self.lands += 1


class _FakeLogger(object):
    def __init__(self):
        self.rows = []

    def log(self, row):
        self.rows.append(row)


def _run(stage_names):
    seq = type("Seq", (SequenceMission,), {"STAGES": stage_names})()
    vehicle = _FakeVehicle()
    logger = _FakeLogger()
    seq.run(vehicle, logger, settings, threading.Event())
    return vehicle, logger


def test_happy_path_runs_in_order_and_lands(stages):
    add, calls = stages
    add("a", True)
    add("b", True)
    vehicle, logger = _run(["fake_a", "fake_b"])
    assert calls == ["fake_a", "fake_b"]
    assert vehicle.lands == 1
    assert logger.rows[0]["stage"] == "1_fake_a"


def test_abort_on_stage_failure(stages):
    add, calls = stages
    add("a", True)
    add("bad", False)
    add("b", True)
    vehicle, _ = _run(["fake_a", "fake_bad", "fake_b"])
    assert calls == ["fake_a", "fake_bad"]    # stops after the failure
    assert vehicle.lands == 1


def test_terminal_stage_lands_itself(stages):
    add, calls = stages
    add("a", True)
    add("term", True, terminal=True)
    vehicle, _ = _run(["fake_a", "fake_term"])
    assert calls == ["fake_a", "fake_term"]
    assert vehicle.lands == 0          # sequencer must not double-land


def test_final_union_columns():
    cols = get_mission("mission_final")().columns()
    assert cols[0] == "stage"
    for col in ("yaw_cmd", "left_m", "dist_m", "vz_cmd", "settled"):
        assert col in cols


def test_settings_overlay_overrides_and_falls_back():
    overlay = SettingsOverlay(settings, {"LOOP_HZ": 99.0})
    assert overlay.LOOP_HZ == 99.0                       # overridden
    assert overlay.MAX_VELOCITY_MS == settings.MAX_VELOCITY_MS  # fallback
    assert settings.LOOP_HZ != 99.0                      # base untouched


def test_per_stage_overrides_reach_the_stage(stages):
    add, _ = stages
    add("a", True)
    seq = type("Seq", (SequenceMission,),
               {"STAGES": [("fake_a", {"TARGET_ALTITUDE_M": 9.9})]})()
    seq.run(_FakeVehicle(), _FakeLogger(), settings, threading.Event())
    assert add.seen[0] == ("fake_a", 9.9)                # stage saw the override
    assert settings.TARGET_ALTITUDE_M != 9.9             # base unchanged


def test_regional_corridor_timing_differs():
    stages = get_mission("mission_regional").STAGES
    corridors = [ov.get("CORRIDOR_SECONDS") for name, ov in stages
                 if name == "corridor_center"]
    assert corridors == [3.0, 6.0]                       # Double < Triple
