# AeroNusa — KRTI 2026 VTOL Autonomous Drone

Control stack for **Tim KROENG** (Universitas Syiah Kuala), KRTI 2026 — VTOL
division. The mission is semi-autonomous medical-payload delivery: **manual
takeoff**, then autonomous **gate navigation → payload drop → line-following →
precision landing**.

Computer vision and mission logic run on a companion computer (Jetson Nano);
flight control runs on a Pixhawk (ArduPilot). One Python process, no ROS.

> **Status: foundation / scaffold (v0.1).** The control core, vehicle
> interface, logging, and the mission framework exist and run against the
> simulator. Sensors (cameras, lidar) and the competition mission phases are
> not implemented yet — see [Roadmap](#roadmap).

For the *why* behind every technology choice and version pin, read
[`CLAUDE.md`](CLAUDE.md) (the hard rules) and
[`docs/aeronusa-pre-build-research.md`](docs/aeronusa-pre-build-research.md) (full reasoning
+ setup). Hardware is described in [`hardware/specs.md`](hardware/specs.md).

---

## Architecture

A single-process control loop running at **≥ 10 Hz**:

```
read sensors → compute error → PID → velocity setpoint → pymavlink (GUIDED)
```

ArduCopter in GUIDED mode expects a *steady stream* of velocity setpoints. If
the stream stops, it brakes/holds per its failsafe params — so the loop must
never stall.

**Sensor → control-axis split** (a relay, not redundancy):

| Sensor | Job | Corrects |
|---|---|---|
| Front cam (Logitech C270) | Detect & align to the gate opening, approach | heading / lateral on approach |
| RPLIDAR A2 (left+right sectors) | Lateral centering inside Double/Triple corridors | body-y (equalize wall distances) |
| Bottom cam (IMX219, CSI) | ArUco (WP1/WP4), red box (drop), dashed line, landing pad | position per phase |
| TF-Mini | Altitude hold (~1 m) | body-z |
| Payload servo (MG90S) | Drop the first-aid kit | `MAV_CMD_DO_SET_SERVO` |

Debugging replaces rosbag/RViz: every flight writes a CSV
([`FlightLogger`](aeronusa/util/flight_logger.py)); a separate offline plotter
([`tools/plot_debug.py`](tools/plot_debug.py)) visualizes it.

---

## Repository layout

```
drone/
├── main.py                       # entry point: parse args, connect, run a mission
├── aeronusa/                     # the package
│   ├── settings.py               # ★ ALL tunables: PID gains, rates, ports, limits
│   ├── control/
│   │   ├── pid.py                # single-axis PID (clamp + anti-windup)
│   │   └── vehicle.py            # pymavlink GUIDED wrapper (the only MAVLink code)
│   ├── sensors/
│   │   └── camera.py             # hardware capture: USB + CSI/GStreamer (I/O only)
│   ├── vision/                   # interpret frames -> offsets/poses (Blok 1, classical HSV)
│   │   ├── color.py              # HSV threshold + contour utils (calibratable)
│   │   ├── geometry.py           # centering_error, solvePnP square pose, intrinsics
│   │   ├── gate.py               # gate detect + offset + distance + type classify
│   │   ├── line.py               # path-line offset + heading angle
│   │   ├── target.py             # red-box drop + landing-pad (solid color) blobs
│   │   └── aruco.py              # ArUco markers (old API; WP1/WP4, drop, landing)
│   ├── mission/
│   │   ├── base.py               # Mission contract + registry
│   │   ├── altitude_hold.py      # smoke-test mission (the "hello world")
│   │   └── align_marker.py       # bottom-cam ArUco centering (reusable core)
│   └── util/
│       ├── rate.py               # fixed-rate loop helper (rospy.Rate, no ROS)
│       ├── flight_logger.py      # per-iteration CSV logger (rosbag replacement)
│       └── applog.py             # human-readable console logging
├── tools/plot_debug.py           # offline log plotter (dev laptop only)
├── requirements.txt              # dev laptop deps (sim + CV)
├── requirements-jetson.txt       # Jetson Nano deps (pinned to JetPack 4.6.6)
├── docs/                         # setup notes, proposal
└── hardware/                     # CAD (.f3z) + specs
```

**Design intent (so this stays maintainable as legacy):**
- `vehicle.py` is the *only* place that touches raw MAVLink. Everything else
  calls its high-level methods.
- `settings.py` is the *only* place with tunable numbers. No magic numbers in
  modules.
- Each mission phase is a small `Mission` subclass following the same pattern
  as `altitude_hold.py`.
- The same code runs sim and hardware; only `--mode` (the connection) changes.

---

## Setup

### Dev laptop (development + simulation)

**Use Python 3.10** for the venv. The pinned `opencv-contrib-python==4.6.0.66`
only ships wheels up to Python 3.10, and that pin is required so the ArUco API
matches the Jetson's 4.1.1 (old `Dictionary_get` + `detectMarkers`). Newer
Python (3.11+) cannot install it. **Do not bump OpenCV past 4.6.**

```bash
# Windows (PowerShell) - py launcher picks 3.10 explicitly:
py -3.10 -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt

# Linux/macOS:
python3.10 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# ArduCopter SITL (separate terminal; needs the ArduPilot dev env).
# On Windows the easiest SITL is Mission Planner's Simulation tab.
sim_vehicle.py -v ArduCopter --console --map
```

Quick sanity check after install (no hardware needed):

```bash
python tools/aruco_test.py --make 7 marker7.png   # generate a printable marker
python tools/aruco_test.py --image marker7.png    # detect it
python tools/aruco_test.py --cam 0                # live webcam detection
```

### Jetson Nano (companion, on the drone)

Follow [`docs/aeronusa-pre-build-research.md`](docs/aeronusa-pre-build-research.md) §6
(env 2). Key points: flash JetPack 4.6.6, `disable nvgetty` to free the UART,
add swap, build OpenCV from source with CUDA, then:

```bash
pip3 install -r requirements-jetson.txt
```

---

## Running

```bash
# Against the simulator (default mode is 'test'):
python3 main.py --mode test --mission altitude_hold

# On the real drone (Pixhawk must be GUIDED-capable, GPS/EKF ready):
python3 main.py --mode flight --debug_path logs/flight1.csv

# Override the connection string if your SITL forwards elsewhere:
python3 main.py --mode test --connect udp:127.0.0.1:14550

# Vision missions (hybrid test: SITL vehicle + laptop webcam).
# Set BOTTOM_CAM_CSI=False in settings.py first to use the webcam.
python3 main.py --mode test --mission align_marker     # center over ArUco marker
python3 main.py --mode test --mission gate_approach     # front cam: approach + pass gate
python3 main.py --mode test --mission payload_drop      # center on red box + servo drop
python3 main.py --mode test --mission precision_land    # center on pad + descend + LAND
python3 main.py --mode test --mission line_follow       # follow black dashed line (bottom cam)
python3 main.py --mode flight --mission corridor_center # lidar corridor centering (needs RPLIDAR)

# Full chained runs (one takeoff -> all phases -> land):
python3 main.py --mode test --mission mission_regional  # Misi 2-3 autonomous part
python3 main.py --mode test --mission mission_final     # Misi 2-5 full run

# Plot the newest flight log (dev laptop):
python3 tools/plot_debug.py
```

| Flag | Default | Meaning |
|---|---|---|
| `--mode` | `test` | `test` = SITL, `flight` = real Pixhawk (sets the connection) |
| `--mission` | `altitude_hold` | which mission to run (registered name) |
| `--connect` | — | override the connection string |
| `--debug_path` | `logs/<mission>_<ts>.csv` | flight CSV log path |
| `--verbose` | off | debug-level console logging |

**Ctrl+C is a safe stop:** it sets a stop flag; the running mission notices,
exits its loop, and commands `LAND` rather than dropping out of GUIDED with no
setpoints.

> ⚠️ Hardware safety: always test in SITL first, fly with props off for the
> first bring-up, and keep a hand on the RC for manual override. `--mode flight`
> arms motors and takes off.

---

## Tuning & extending

- **Tune** by editing [`aeronusa/settings.py`](aeronusa/settings.py) (PID gains,
  loop rate, altitude, velocity limits, servo PWMs). Fly, then
  `python3 tools/plot_debug.py` to see the response.
- **Add a mission phase:** copy [`altitude_hold.py`](aeronusa/mission/altitude_hold.py),
  give it a new `@register("name")`, implement `columns()` and `run()`, and it
  becomes selectable via `--mission name`.
- **Add a sensor:** put the driver under a new `aeronusa/sensors/` module,
  return errors to a mission; keep MAVLink in `vehicle.py` and numbers in
  `settings.py`.

---

## Testing

The logic that does NOT need a drone or camera (PID, loop timing, CSV logging,
all vision detectors via synthetic OpenCV images, lidar corridor math, mission
registry, and the sequencer via fakes) is covered by a pytest suite:

```bash
python -m pytest tests -q        # 35 tests, no hardware needed
```

Run it before every commit. Hardware/SITL behavior (the actual flight loops)
still needs the hybrid SITL + webcam testing described above.

---

## Hard rules (do not violate — see [`CLAUDE.md`](CLAUDE.md))

1. **ArduPilot, not PX4.** PX4 ≥ v1.14 breaks this Pixhawk clone.
2. **GUIDED + pymavlink**, streaming `SET_POSITION_TARGET_LOCAL_NED` velocity
   at ≥ 10 Hz. **Never** DroneKit or the MAVSDK offboard plugin.
3. **No ROS.** Read the RPLIDAR directly (pyrplidar); plain-Python centering.
4. **OpenCV old ArUco API only** (`Dictionary_get` + `detectMarkers`).
5. **CSI cam via GStreamer** (`nvarguscamerasrc`, ≤720p/≤21fps, no `maxperf=1`);
   USB cam via `cv2.VideoCapture(0)`.
6. **Companion code targets Python 3.6** (no walrus, no dataclasses, etc.).

---

## Roadmap

- [x] Project scaffold, config, PID, vehicle interface, logging, plotter
- [x] `altitude_hold` smoke-test mission (SITL-verified loop)
- [x] `sensors/` package: camera abstraction (USB + CSI/GStreamer) + ArUco detector (synthetic-tested)
- [x] `align_marker` mission: bottom-cam ArUco centering (sign/clamp logic unit-tested; hybrid SITL+webcam testable)
- [x] `vision/` Blok 1 (classical HSV): gate (offset+distance+type), line (offset+angle), target/pad blobs; synthetic-tested + `tools/color_calibrate.py`
- [x] Mission phases: `gate_approach` (front cam), `payload_drop` (red box + servo), `precision_land` (pad + descend) — logic tested, share the centering core
- [x] `line_follow` (Misi 4): black dashed line -> lateral + yaw + forward; stops on end-marker / line-lost (synthetic-tested)
- [x] RPLIDAR A2 corridor centering (`sensors/lidar.py`, pure math unit-tested) + TF-Mini via `vehicle.get_rangefinder()` (used by precision landing)
- [x] Mission sequencer (`mission/sequence.py`): `mission_regional` (Misi 2-3 auto) + `mission_final` (Misi 2-5) chain phases on ONE takeoff; named stages per `docs/mission.md` (orchestration unit-tested)
- [x] Lateral/forward/yaw control wired to the PID axes — lateral: align/drop/land; forward: `gate_approach`; yaw: `line_follow`
- [x] Unit test suite in `tests/` (pytest, 38 tests): PID, Rate, logger, vision detectors, lidar math, mission registry/`ensure_airborne`, sequencer + per-stage overrides
- [x] Per-stage parameter sets via `SettingsOverlay` (Double vs Triple corridor timing: `CORRIDOR_SECONDS` 3.0 / 6.0)
- [x] Hardware bring-up + pre-flight + log-review checklist ([`docs/CHECKLIST_SEBELUM_LOMBA.md`](docs/CHECKLIST_SEBELUM_LOMBA.md))
- [ ] Blok 2 (YOLO) gate-type classifier — only if geometric `classify_type` proves unreliable in the field

---

## License

Internal — Tim KROENG / Universitas Syiah Kuala, KRTI 2026. Add an explicit
license before any public release. Note the reference repo
(`sieuwe1/Autonomous-Ai-drone-scripts`) has no clear license — study it as a
pattern; do not copy code wholesale.
