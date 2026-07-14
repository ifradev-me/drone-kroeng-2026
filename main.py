#!/usr/bin/env python3
"""
AeroNusa entry point.

Examples:
    python3 main.py --mode test                              # vs ArduCopter SITL
    python3 main.py --mode test --mission altitude_hold
    python3 main.py --mode flight --debug_path logs/flight1.csv
    python3 main.py --mode test --connect udp:127.0.0.1:14550

The SAME code runs sim and hardware; only --mode (the connection) changes.
"""

import argparse
import logging
import os
import signal
import threading
import time

from aeronusa import settings
from aeronusa.control.vehicle import Vehicle
from aeronusa.mission import available_missions, get_mission
from aeronusa.util.applog import setup_logging
from aeronusa.util.flight_logger import FlightLogger
from aeronusa.control.watchdog import HeartbeatWatchdog


def parse_args():
    p = argparse.ArgumentParser(description="AeroNusa VTOL mission runner")
    p.add_argument("--mode", choices=["test", "flight"], default="test",
                   help="test = ArduCopter SITL, flight = real Pixhawk")
    p.add_argument("--mission", default="altitude_hold",
                   help="mission to run (available: %s)"
                        % ", ".join(available_missions()))
    p.add_argument("--connect", default=None,
                   help="override connection string (e.g. udp:127.0.0.1:14550)")
    p.add_argument("--debug_path", default=None,
                   help="flight CSV log path (default: logs/<mission>_<ts>.csv)")
    p.add_argument("--verbose", action="store_true",
                   help="debug-level console logging")
    return p.parse_args()


def resolve_connection(args):
    """Return (connection_string, baud) honoring an optional --connect override."""
    if args.connect:
        baud = settings.FLIGHT_BAUD if args.mode == "flight" else None
        return args.connect, baud
    conn = settings.connection_for(args.mode)
    return conn.string, conn.baud


def default_log_path(mission_name):
    ts = time.strftime("%Y%m%d_%H%M%S")
    return os.path.join(settings.DEFAULT_LOG_DIR,
                        "%s_%s.csv" % (mission_name, ts))


def main():
    args = parse_args()
    applog = setup_logging(logging.DEBUG if args.verbose else logging.INFO)

    conn_string, baud = resolve_connection(args)
    mission = get_mission(args.mission)()
    log_path = args.debug_path or default_log_path(args.mission)

    # Clean shutdown: Ctrl+C sets stop_event; the running mission checks it and
    # lands safely instead of dropping out of GUIDED with no setpoints.
    stop_event = threading.Event()

    def _on_sigint(signum, frame):
        applog.warning("interrupt received -> requesting safe stop")
        stop_event.set()

    signal.signal(signal.SIGINT, _on_sigint)

    applog.info("mode=%s mission=%s connect=%s", args.mode, args.mission,
                conn_string)

    vehicle = Vehicle(conn_string, baud=baud,
                      target_system=settings.TARGET_SYSTEM,
                      target_component=settings.TARGET_COMPONENT)

    logger = None
    try:
        applog.info("connecting...")
        vehicle.connect()
        applog.info("heartbeat ok (sys=%s comp=%s)",
                    vehicle.target_system, vehicle.target_component)

        logger = FlightLogger(log_path, mission.columns())
        applog.info("logging to %s", log_path)

        watchdog = HeartbeatWatchdog(vehicle,
                                       timeout_s=settings.ELS_WATCHDOG_TIMEOUT_S)
        watchdog.start()

        mission.run(vehicle, logger, settings, stop_event)
        applog.info("mission finished")
    except Exception:
        applog.exception("mission aborted with an error")
        try:
            vehicle.land()  # best-effort safety
        except Exception:
            applog.error("failed to command LAND during abort")
        raise
    finally:
        if 'watchdog' in locals():
            watchdog.stop()
        if logger is not None:
            logger.close()
        vehicle.close()


if __name__ == "__main__":
    main()
