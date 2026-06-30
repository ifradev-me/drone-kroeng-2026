"""
Application logging (human-readable status to the console).

Distinct from FlightLogger, which records numeric flight data for plotting.
Use this for "connecting...", "armed", "reached altitude", warnings, etc.
"""

import logging
import sys

_ROOT = "aeronusa"


def setup_logging(level=logging.INFO):
    """Configure the 'aeronusa' logger once and return it."""
    logger = logging.getLogger(_ROOT)
    if logger.handlers:
        return logger
    logger.setLevel(level)
    handler = logging.StreamHandler(sys.stdout)
    handler.setFormatter(logging.Formatter(
        "%(asctime)s %(levelname)-7s %(name)s: %(message)s",
        datefmt="%H:%M:%S"))
    logger.addHandler(handler)
    return logger


def get_logger(name=None):
    """Get a child logger, e.g. get_logger('mission.altitude_hold')."""
    if name:
        return logging.getLogger(_ROOT + "." + name)
    return logging.getLogger(_ROOT)
