"""
Central configuration for AeroNusa.

This is THE file the team edits to tune the drone. Every "knob" - loop rate,
PID gains, target altitude, connection ports, velocity limits, servo PWMs -
lives here so nobody has to hunt through the code. Keep magic numbers OUT of
the modules and put them here, each with a comment stating its unit.

NOTE (Python 3.6): the companion (Jetson) runs Python 3.6. Do not use 3.7+
only syntax in code that reaches the Jetson (no dataclasses, no walrus ':=').
"""

from collections import namedtuple
import os

IS_JETSON = os.path.exists("/etc/nv_tegra_release")



# ---------------------------------------------------------------------------
# PID gains  (one tuple per corrected axis)
# ---------------------------------------------------------------------------
# Gains map an error -> a velocity setpoint (m/s). Tune per axis.
PIDGains = namedtuple("PIDGains", ["kp", "ki", "kd"])

# Altitude hold (Z): error in meters -> vertical velocity (m/s).
ALTITUDE_PID = PIDGains(kp=0.8, ki=0.10, kd=0.05)

# Placeholders for axes that come online with CV/lidar (see roadmap):
LATERAL_PID = PIDGains(kp=0.50, ki=0.00, kd=0.05)   # corridor centering (body y)
FORWARD_PID = PIDGains(kp=0.50, ki=0.00, kd=0.05)   # gate approach (body x)
YAW_PID = PIDGains(kp=1.00, ki=0.00, kd=0.00)       # heading align (yaw rate)

# ---------------------------------------------------------------------------
# Control loop
# ---------------------------------------------------------------------------
LOOP_HZ = 15.0          # setpoint stream rate; MUST stay >= 10 Hz (GUIDED rule)
MAX_VELOCITY_MS = 1.0   # clamp on horizontal velocity setpoints (m/s)
MAX_CLIMB_MS = 0.5      # clamp on vertical velocity setpoints (m/s)
MAX_YAW_RATE = 0.5      # clamp on yaw-rate setpoints (rad/s)

# ELS watchdog: trigger LAND if FC heartbeat goes stale for this long (s).
# Camera init is handled in a background thread (see align_marker.run()), so
# this can safely stay tight. Raise only if you have a legitimate slow path
# that cannot be moved off the main thread.
ELS_WATCHDOG_TIMEOUT_S = 15.0

# ---------------------------------------------------------------------------
# Mission defaults
# ---------------------------------------------------------------------------
TARGET_ALTITUDE_M = 1       # working altitude (~1 m per rules)
ALTITUDE_TOLERANCE_M = 0.15   # "reached altitude" band (m)
HOLD_SECONDS = 15.0           # altitude-hold smoke-test duration (s)

# --- Marker alignment (align_marker mission) -------------------------------
ALIGN_TARGET_ID = 0           # ArUco id to center over (e.g. WP1)
ALIGN_TOLERANCE = 0.08        # normalized centering error counted as "centered"
ALIGN_SETTLE_FRAMES = 10      # consecutive centered frames to declare aligned
ALIGN_TIMEOUT_S = 60.0        # give up aligning after this long (s)
# Sign of the camera->body mapping. Nominal: downward cam, image-top = drone
# forward. FLIP these on the bench if the drone drives the wrong way.
ALIGN_INVERT_LATERAL = False  # ex>0 (marker right) -> +vy (move right)
ALIGN_INVERT_FORWARD = False  # ey<0 (marker toward top) -> +vx (move forward)
# Standalone runs take off themselves (for SITL). For real semi-auto flight the
# pilot takes off MANUALLY, then hands to GUIDED -> set this False.
# Shared by ALL bottom-cam centering missions (align/drop/land): ALIGN_TOLERANCE,
# ALIGN_SETTLE_FRAMES, ALIGN_TIMEOUT_S, ALIGN_INVERT_*, ALIGN_DO_TAKEOFF.
ALIGN_DO_TAKEOFF = True
ALIGN_DEBUG_PREVIEW = True    # show cv2 live window while testing (set False on Jetson or when running via SSH)

# --- Gate approach (gate_approach mission, front cam) -----------------------
GATE_APPROACH_SPEED_MS = 0.4   # steady forward speed while approaching (m/s)
GATE_PASS_DISTANCE_M = 1.5     # closer than this (solvePnP) -> commit to pass
GATE_PASS_AREA_FRAC = 0.35     # fallback: gate fills this frac of frame -> commit
GATE_PASS_SECONDS = 2.0        # blind forward burst to clear the gate (s)
GATE_TIMEOUT_S = 60.0
GATE_INVERT_LATERAL = False    # ex>0 (gate right in image)  -> +vy (strafe right)
GATE_INVERT_VERTICAL = False   # ey>0 (gate low in image)    -> +vz (descend)

# --- Payload drop + precision landing (bottom cam) -------------------------
LANDING_PAD_COLOR = "red"      # "red" or "blue" - the landing pad's solid color
LAND_DESCENT_MS = 0.3          # descent rate while centered over pad (m/s, down)
LAND_FINAL_ALT_M = 0.4         # hand off to FC LAND mode below this altitude (m)
DROP_SETTLE_HOLD_S = 1.5       # hold over the box while the payload clears (s)

# --- Line following (line_follow mission, bottom cam) ----------------------
LINE_FOLLOW_SPEED_MS = 0.3     # forward speed while following the line (m/s)
LINE_LOST_FRAMES = 15          # consecutive misses = end of line -> stop
LINE_END_MARKER_ID = -1        # ArUco id marking the line end (WP5); -1 = none
LINE_TIMEOUT_S = 90.0
LINE_INVERT_LATERAL = False    # offset_x>0 (line right) -> +vy (move right)
LINE_INVERT_YAW = False        # angle>0 (line leans right) -> +yaw_rate (turn right)

# --- RPLIDAR A2 corridor centering (corridor_center mission) ----------------
LIDAR_PORT = "/dev/ttyUSB0"    # RPLIDAR USB device on the Jetson
LIDAR_BAUD = 115200            # A2 = 115200 (A3/S1 differ - verify your unit)
LIDAR_MOTOR_PWM = 500
LIDAR_MIN_DIST_M = 0.05        # ignore noise/self returns closer than this
LIDAR_LEFT_DEG = 270.0         # scan angle looking LEFT (verify mounting!)
LIDAR_RIGHT_DEG = 90.0         # scan angle looking RIGHT
LIDAR_SECTOR_HALF_DEG = 20.0   # half-width of each wall sector
LIDAR_MAX_WALL_M = 2.0         # ignore returns farther than this (no wall there)
CORRIDOR_LATERAL_PID = PIDGains(kp=0.8, ki=0.0, kd=0.05)  # error_m -> vy
CORRIDOR_FORWARD_MS = 0.3      # forward speed through the corridor (m/s)
CORRIDOR_SLOW_FACTOR = 0.5     # multiply speed by this if walls lost mid-corridor
CORRIDOR_SECONDS = 4.0         # drive the centering this long (tune to corridor)
CORRIDOR_INVERT_LATERAL = False

# ---------------------------------------------------------------------------
# Payload servo (MG90S latch)  -- VERIFY channel/PWMs on the real airframe
# ---------------------------------------------------------------------------
DROP_SERVO_CHANNEL = 9        # FC servo output the latch is wired to
DROP_SERVO_OPEN_PWM = 1900    # PWM that releases the payload
DROP_SERVO_CLOSED_PWM = 1100  # PWM that holds the payload

# ---------------------------------------------------------------------------
# Connections
# ---------------------------------------------------------------------------
# test   = ArduCopter SITL on the dev laptop
# flight = real Pixhawk over the Jetson UART (TELEM2)
SITL_CONNECTION = "tcp:127.0.0.1:5760"   # sim_vehicle.py default MAVLink port
FLIGHT_CONNECTION = "/dev/ttyTHS1"       # Jetson Nano UART (after nvgetty off)
FLIGHT_BAUD = 921600                     # MUST match SERIAL2_BAUD on the Pixhawk

# MAVLink target (ArduPilot default system id = 1)
TARGET_SYSTEM = 1
TARGET_COMPONENT = 1

Connection = namedtuple("Connection", ["string", "baud"])


def connection_for(mode):
    """Return a Connection(string, baud) for a run mode ('test' or 'flight')."""
    if mode == "test":
        return Connection(SITL_CONNECTION, None)
    if mode == "flight":
        return Connection(FLIGHT_CONNECTION, FLIGHT_BAUD)
    raise ValueError("unknown mode %r (expected 'test' or 'flight')" % mode)


# ---------------------------------------------------------------------------
# Cameras
# ---------------------------------------------------------------------------
# Front cam (Logitech C270, USB) - gate detection/approach.
FRONT_CAM_SOURCE = 0          # V4L2 / DirectShow device index (varies per host)

# Bottom cam (IMX219-160, CSI) - ArUco / red box / line / landing pad.
# CSI MUST use GStreamer (rule #5); caps below are deliberate (thermal/memory).
BOTTOM_CAM_CSI = IS_JETSON         # True on the Jetson; set False to use a USB cam in dev
BOTTOM_CAM_SOURCE = 0         # USB index when BOTTOM_CAM_CSI is False
CSI_WIDTH = 1280
CSI_HEIGHT = 720
CSI_FPS = 21                  # keep <= 21; do NOT raise casually
CSI_FLIP_METHOD = 0           # nvvidconv flip-method (0..7) per mounting
# Max time (s) to wait for the camera background thread to open the device.
# Windows/DirectShow can take 20-30 s; CSI on the Jetson is much faster (<2 s).
CAM_INIT_TIMEOUT_S = 60.0

# ---------------------------------------------------------------------------
# ArUco
# ---------------------------------------------------------------------------
ARUCO_DICT = "4x4_50"         # VERIFY against the KRTI rulebook before flying
ARUCO_MARKER_BIG_M = 0.50     # large marker (500 mm) - visible from far
ARUCO_MARKER_SMALL_M = 0.10   # small marker (100 mm) - precise when close

# ---------------------------------------------------------------------------
# Vision - classical HSV pipeline (Blok 1)
# ---------------------------------------------------------------------------
# Morphology params
COLOR_BLUR_KSIZE = 5
COLOR_MORPH_OPEN_KSIZE = 3
COLOR_MORPH_CLOSE_KSIZE = 5

# CALIBRATE these ranges per session/lighting with tools/color_calibrate.py.
# OpenCV HSV scale: H 0-179, S 0-255, V 0-255. Each color is a list of
# (lower, upper) ranges; multiple ranges handle hue wraparound (red near H=0).
# Field colors: orange (gate frames, waypoints, path line) on green; red/blue pad.
HSV_ORANGE = [((10, 90, 80), (25, 255, 255))]
HSV_RED = [((0, 120, 80), (10, 255, 255)),
           ((170, 120, 80), (179, 255, 255))]
HSV_BLUE = [((100, 120, 60), (130, 255, 255))]
# Black dashed line (Misi 4): black = low Value, any Hue/Sat. Tune the V upper
# bound to the field floor brightness (raise it in shade, lower it in glare).
HSV_BLACK = [((0, 0, 0), (179, 255, 60))]

GATE_OPENING_M = 1.5          # interior gate opening side (1500 mm) for pose
GATE_MIN_AREA_FRAC = 0.01     # min orange blob (frac of frame) to count as gate
LINE_MIN_PIXELS = 200         # min orange pixels to call the path line "found"
LINE_ROI_TOP_FRAC = 0.0       # ignore this top fraction of the frame (0 = use all)
TARGET_MIN_AREA_FRAC = 0.005  # min blob (frac) for red box / landing pad

# Approx front-cam intrinsics until a real cv2 calibration exists (C270 ~60deg).
FRONT_CAM_HFOV_DEG = 60.0

# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------
DEFAULT_LOG_DIR = "logs"
