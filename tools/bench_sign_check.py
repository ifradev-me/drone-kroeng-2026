#!/usr/bin/env python3
"""
Bench sign-check helper (Finding #8).

Run with props OFF, drone held in hand (or on a test stand). Connects to the
vehicle, sends small test velocities one axis at a time, and asks the operator
to confirm the direction. If a sign is wrong, prints the setting to flip.

Usage:
    python3 tools/bench_sign_check.py --mode test      # SITL
    python3 tools/bench_sign_check.py --mode flight     # real Pixhawk

WARNING: This sends real velocity setpoints. Run with props OFF or in SITL.
"""

from __future__ import print_function

import argparse
import sys
import threading
import time

from aeronusa import settings
from aeronusa.control.vehicle import Vehicle
from aeronusa.util.applog import setup_logging

# Each check: (description, vx, vy, vz, yaw_rate, setting_to_flip)
CHECKS = [
    # --- Align / bottom-cam missions ---
    ("Marker RIGHT of center -> drone moves RIGHT (+vy)",
     0.0, 0.3, 0.0, None, "ALIGN_INVERT_LATERAL"),
    ("Marker ABOVE center (forward) -> drone moves FORWARD (+vx)",
     0.3, 0.0, 0.0, None, "ALIGN_INVERT_FORWARD"),

    # --- Gate approach (front cam) ---
    ("Gate RIGHT in image -> drone strafes RIGHT (+vy)",
     0.0, 0.3, 0.0, None, "GATE_INVERT_LATERAL"),
    ("Gate LOW in image -> drone DESCENDS (+vz)",
     0.0, 0.0, 0.3, None, "GATE_INVERT_VERTICAL"),

    # --- Line follow (bottom cam) ---
    ("Line RIGHT of center -> drone moves RIGHT (+vy)",
     0.0, 0.3, 0.0, None, "LINE_INVERT_LATERAL"),
    ("Line leans RIGHT -> drone YAWS RIGHT (+yaw_rate)",
     0.0, 0.0, 0.0, 0.3, "LINE_INVERT_YAW"),

    # --- Corridor (lidar) ---
    ("Closer to LEFT wall -> drone moves RIGHT (+vy)",
     0.0, 0.3, 0.0, None, "CORRIDOR_INVERT_LATERAL"),
]

PULSE_SECONDS = 2.0   # how long each test velocity is held
STREAM_HZ = 15.0      # setpoint stream rate


def _input_compat(prompt):
    """Wait for user input."""
    return input(prompt)


def run_check(vehicle, desc, vx, vy, vz, yaw_rate, setting_name, stop_event):
    """Send a test velocity for PULSE_SECONDS, then ask the operator."""
    print("\n" + "=" * 60)
    print("TEST: %s" % desc)
    print("  Sending: vx=%.1f  vy=%.1f  vz=%.1f  yaw_rate=%s"
          % (vx, vy, vz, yaw_rate))
    print("  Duration: %.1f s" % PULSE_SECONDS)
    print("=" * 60)

    ans = _input_compat("Press ENTER to start (or 's' to skip): ").strip().lower()
    if ans == "s":
        return None  # skipped

    deadline = time.time() + PULSE_SECONDS
    dt = 1.0 / STREAM_HZ
    while time.time() < deadline and not stop_event.is_set():
        vehicle.pump()
        vehicle.send_velocity_body(vx, vy, vz, yaw_rate)
        time.sleep(dt)

    # Stop
    vehicle.send_velocity_body(0.0, 0.0, 0.0)
    time.sleep(0.2)

    ans = _input_compat("Did the drone move in the CORRECT direction? [y/n]: ")
    ans = ans.strip().lower()
    if ans in ("y", "yes"):
        return True
    elif ans in ("n", "no"):
        return False
    else:
        print("  (unrecognized answer, treating as uncertain)")
        return None


def main():
    p = argparse.ArgumentParser(description="Bench sign-check (props OFF!)")
    p.add_argument("--mode", choices=["test", "flight"], default="test")
    p.add_argument("--connect", default=None,
                   help="override connection string")
    args = p.parse_args()

    setup_logging()

    if args.connect:
        conn_str = args.connect
        baud = settings.FLIGHT_BAUD if args.mode == "flight" else None
    else:
        conn = settings.connection_for(args.mode)
        conn_str, baud = conn.string, conn.baud

    print("\n*** BENCH SIGN-CHECK ***")
    print("*** MAKE SURE PROPS ARE OFF ***\n")

    vehicle = Vehicle(conn_str, baud=baud,
                      target_system=settings.TARGET_SYSTEM,
                      target_component=settings.TARGET_COMPONENT)
    stop_event = threading.Event()

    try:
        print("Connecting to %s ..." % conn_str)
        vehicle.connect()
        print("Connected (sys=%s)." % vehicle.target_system)

        vehicle.set_mode("GUIDED")
        vehicle.arm()
        print("Armed in GUIDED. Starting checks...\n")

        results = []
        for desc, vx, vy, vz, yr, setting in CHECKS:
            ok = run_check(vehicle, desc, vx, vy, vz, yr, setting, stop_event)
            results.append((setting, ok))

        # Summary
        print("\n" + "=" * 60)
        print("RESULTS SUMMARY")
        print("=" * 60)
        flips_needed = []
        for setting, ok in results:
            if ok is True:
                status = "OK"
            elif ok is False:
                status = "FLIP -> set %s = True" % setting
                flips_needed.append(setting)
            else:
                status = "SKIPPED"
            print("  %-30s  %s" % (setting, status))

        if flips_needed:
            print("\n*** ACTION REQUIRED: flip these in settings.py ***")
            for s in flips_needed:
                print("    %s = True" % s)
        else:
            print("\nAll signs correct (or skipped). No flips needed.")

    except KeyboardInterrupt:
        print("\nAborted by user.")
    except Exception as exc:
        print("Error: %s" % exc)
        raise
    finally:
        try:
            vehicle.land()
        except Exception:
            pass
        vehicle.close()


if __name__ == "__main__":
    main()
