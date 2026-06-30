"""Mission package: base contract, registry, and concrete missions.

Importing this package imports every concrete mission so they register
themselves into the registry (available via get_mission / available_missions).
"""

from aeronusa.mission.base import (Mission, available_missions, get_mission,
                                   register)

# Import concrete missions for their @register side effects.
from aeronusa.mission import altitude_hold  # noqa: F401
from aeronusa.mission import align_marker  # noqa: F401
from aeronusa.mission import gate_approach  # noqa: F401
from aeronusa.mission import payload_drop  # noqa: F401
from aeronusa.mission import precision_land  # noqa: F401
from aeronusa.mission import line_follow  # noqa: F401
from aeronusa.mission import corridor_center  # noqa: F401
from aeronusa.mission import sequence  # noqa: F401  (registers the sequencers)

__all__ = ["Mission", "available_missions", "get_mission", "register"]
