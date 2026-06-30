"""
Mission sequencer: chain phases into a full KRTI run on a SINGLE takeoff.

Per docs/mission.md, code around NAMED stages, not WP numbers (the rulebook's
waypoint numbering is disputed). Each stage is a registered phase mission; the
sequencer calls its execute() directly so the drone takes off ONCE, flies every
stage in order, and lands at the end (the terminal precision_land stage lands
itself). Each stage opens/closes its own camera/lidar.

Per-stage parameters: a stage is `(mission_name, overrides)` where overrides is
a dict of settings keys -> values applied ONLY for that stage (via a thin
SettingsOverlay). This is how Double vs Triple corridors get different timing
without separate missions. A bare string == no overrides.

Two profiles are registered:
  * mission_regional - the AUTONOMOUS part of the Regional (Misi 2-3): Double
    gate -> corridor -> drop, then Triple gate -> corridor. (Misi 1 is MANUAL
    and handed off airborne at WP1, so it is not in here.)
  * mission_final    - the full run (Misi 2-5): adds line-follow, then the
    Single gate + precision landing.

Re-entry after a retry: just run the single phase mission you need to resume
from (e.g. `--mission payload_drop`) - every phase is independently runnable.
"""

from aeronusa.mission.base import (Mission, ensure_airborne, get_mission,
                                   register)
from aeronusa.util.applog import get_logger

log = get_logger("mission.sequence")


class SettingsOverlay(object):
    """Read-only view over the settings module with a few keys overridden.

    Missions read `settings.X`; an overlay returns the override for X if present,
    else falls back to the base module. The base module is never mutated, so
    overrides are scoped to a single stage.
    """

    def __init__(self, base, overrides):
        # set via __dict__ so __getattr__ never recurses on these two.
        self.__dict__["_base"] = base
        self.__dict__["_overrides"] = overrides

    def __getattr__(self, name):
        overrides = self.__dict__["_overrides"]
        if name in overrides:
            return overrides[name]
        return getattr(self.__dict__["_base"], name)


def _name_and_overrides(stage):
    """Normalize a stage entry to (name, overrides_dict)."""
    if isinstance(stage, tuple):
        return stage[0], stage[1]
    return stage, {}


class SequenceMission(Mission):
    """Base for a fixed ordered list of stages (see module docstring)."""

    STAGES = []

    def columns(self):
        # Union of every stage's columns, with a leading 'stage' tag.
        cols = ["stage"]
        seen = set(cols)
        for stage in self.STAGES:
            name, _ = _name_and_overrides(stage)
            for col in get_mission(name)().columns():
                if col not in seen:
                    seen.add(col)
                    cols.append(col)
        return cols

    def run(self, vehicle, logger, settings, stop_event):
        if not ensure_airborne(vehicle, settings, stop_event,
                               settings.ALIGN_DO_TAKEOFF):
            log.warning("did not reach altitude; aborting sequence")
            vehicle.land()
            return False

        last = None
        for index, stage in enumerate(self.STAGES):
            if stop_event.is_set():
                break
            name, overrides = _name_and_overrides(stage)
            mission = get_mission(name)()
            label = "%d_%s" % (index + 1, name)
            stage_settings = (SettingsOverlay(settings, overrides)
                              if overrides else settings)
            log.info("=== stage %s ===%s", label,
                     (" overrides=%s" % overrides) if overrides else "")
            ok = mission.execute(vehicle, _TaggedLogger(logger, label),
                                 stage_settings, stop_event)
            log.info("stage %s -> %s", label, "OK" if ok else "FAILED")
            last = mission
            if not ok:
                log.warning("aborting sequence at stage %s", label)
                break

        # Land unless the last stage that ran already landed itself.
        if last is None or not last.LANDS_WHEN_DONE:
            log.info("sequence done; landing")
            vehicle.land()
        return True


class _TaggedLogger(object):
    """Wrap a FlightLogger so every row is stamped with the current stage."""

    def __init__(self, logger, stage):
        self._logger = logger
        self._stage = stage

    def log(self, row):
        tagged = dict(row)
        tagged["stage"] = self._stage
        self._logger.log(tagged)


@register("mission_regional")
class RegionalMission(SequenceMission):
    """Misi 2-3 autonomous: Double gate + drop, then Triple gate.

    Corridor timing differs: Double tunnel is 1000 mm, Triple is 2000 mm, so the
    Triple corridor stage drives for longer.
    """

    STAGES = [
        ("gate_approach", {}),                            # Double gate mouth
        ("corridor_center", {"CORRIDOR_SECONDS": 3.0}),   # Double 1 m tunnel
        ("payload_drop", {}),
        ("gate_approach", {}),                            # Triple gate mouth
        ("corridor_center", {"CORRIDOR_SECONDS": 6.0}),   # Triple 2 m tunnel
    ]


@register("mission_final")
class FinalMission(SequenceMission):
    """Full Misi 2-5 run."""

    STAGES = [
        ("gate_approach", {}),
        ("corridor_center", {"CORRIDOR_SECONDS": 3.0}),   # Double
        ("payload_drop", {}),
        ("gate_approach", {}),
        ("corridor_center", {"CORRIDOR_SECONDS": 6.0}),   # Triple
        ("line_follow", {}),
        ("gate_approach", {}),                            # Single gate (no walls)
        ("precision_land", {}),
    ]
