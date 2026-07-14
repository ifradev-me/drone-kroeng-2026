"""
Emergency Landing System (ELS) watchdog.

Monitors the MAVLink connection heartbeat. If it goes stale for more than
the configured timeout, it commands the vehicle to LAND.
"""

import threading
import time

from aeronusa.util.applog import get_logger

log = get_logger("control.watchdog")


class HeartbeatWatchdog(object):
    """Force LAND if heartbeat from FC goes stale > timeout."""

    def __init__(self, vehicle, timeout_s=15.0, check_interval_s=1.0):
        self.vehicle = vehicle
        self.timeout_s = timeout_s
        self.check_interval_s = check_interval_s
        self._running = False
        self._thread = None

    def start(self):
        """Start the watchdog thread."""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()
        log.info("ELS watchdog started (timeout=%.1fs)", self.timeout_s)

    def stop(self):
        """Stop the watchdog thread."""
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=self.check_interval_s * 2)
            self._thread = None
            log.info("ELS watchdog stopped")

    def _run_loop(self):
        while self._running:
            if self.vehicle.is_link_stale(self.timeout_s):
                log.critical("ELS TRIGGERED: heartbeat lost for > %.1fs! Commanding LAND",
                             self.timeout_s)
                try:
                    self.vehicle.land()
                except Exception as exc:
                    log.error("ELS failed to command LAND: %s", exc)
                
                # We trigger once per link loss. If it recovers, the age drops and
                # it could trigger again if lost again. But if it stays lost,
                # we don't want to spam LAND commands every second, so we wait
                # until it either recovers or the process dies.
                while self._running and self.vehicle.is_link_stale(self.timeout_s):
                    time.sleep(self.check_interval_s)
                    
            time.sleep(self.check_interval_s)
