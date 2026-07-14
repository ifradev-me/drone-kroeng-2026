# Bring-up & Pre-flight Checklist — AeroNusa (KRTI 2026 VTOL)

Field-usable checklist tied to the code. Settings keys refer to
[`aeronusa/settings.py`](../aeronusa/settings.py); tools are under [`tools/`](../tools/).
Work top to bottom; don't skip the bench sign-check (§3) — a flipped axis flies
the drone into a wall.

Sources: [`CLAUDE.md`](../CLAUDE.md) (hard rules + board gotchas),
[`docs/mission.md`](mission.md) §6 (mandatory safety), [`hardware/specs.md`](../hardware/specs.md).

---

## 1. One-time hardware bring-up (per build / after a re-flash)

### Pixhawk 2.4.8 (clone — see CLAUDE.md gotchas)
- [ ] Firmware = **ArduPilot/ArduCopter**, variant **Pixhawk1** (NOT PX4).
- [ ] Board reads as **FMUv2/FMUv3**, clean flash.
- [ ] Pre-arm clean: if baro substituted set `BARO_OPTIONS`; check IMU substitution.
- [ ] Power module (PM06D) voltage scaling calibrated — clone PMs misread by ±30%.
- [ ] Compass = external u-blox M8N (board has no internal mag); calibrate.
- [ ] GPS/EKF reaches "ready to arm" (needed for GUIDED).

### Jetson Nano (companion)
- [ ] JetPack 4.6.6 / Ubuntu 18.04 / Python 3.6 / OpenCV 4.1.1 (built w/ CUDA).
- [ ] `nvgetty` disabled (`sudo systemctl disable nvgetty` + reboot) — frees UART.
- [ ] `pip3 install -r requirements-jetson.txt` done.
- [ ] **Active cooling (fan + heatsink) ON** — mission-critical in Aceh heat.

### Links & wiring
- [ ] Jetson ↔ Pixhawk on **TELEM2 (UART)**. `SERIAL2_PROTOCOL=2` (MAVLink2).
- [ ] **`SERIAL2_BAUD` matches `FLIGHT_BAUD` (921600)** in settings — or change one to match.
- [ ] Heartbeat received: `python3 main.py --mode flight --mission altitude_hold` connects (Ctrl+C before arming if just checking link).
- [ ] TF-Mini rangefinder configured on the FC (`RNGFND1_*`); confirm a `RANGEFINDER`
      MAVLink message arrives (used by `vehicle.get_rangefinder()` for landing).
- [ ] RPLIDAR A2 enumerates at `LIDAR_PORT` (`/dev/ttyUSB0`), baud `115200`.
- [ ] Cameras: front C270 at `FRONT_CAM_SOURCE`; bottom IMX219 CSI (`BOTTOM_CAM_CSI=True`)
      streams via GStreamer (NOT `VideoCapture(0)`), ≤720p/≤21fps, **no `maxperf=1`**.
- [ ] Payload servo on `DROP_SERVO_CHANNEL` (9); set that FC output to a servo
      function; verify `DROP_SERVO_CLOSED_PWM`/`OPEN_PWM` actually hold/release.

### Mandatory safety (mission.md §6 — enforced)
- [ ] **Emergency Stop** button, visible.
- [ ] **Emergency Landing System**: auto vertical land on lost-link > 15 s.
      - FC parameters: `FS_GCS_ENABLE=2` and `FS_GCS_TIMEOUT=15`
      - Companion watchdog is active in code as a backstop.
- [ ] **Navigation lights** red + green.
- [ ] Collision-avoidance sensor present (the RPLIDAR can serve this).
- [ ] TOW < 25 kg; stable with ≥100 g payload.

---

## 2. Per-session config & calibration (every venue / lighting change)

- [ ] **Re-calibrate HSV** for the day's light: `python3 tools/color_calibrate.py --cam N`
      → update `HSV_ORANGE`, `HSV_RED`, `HSV_BLUE`, `HSV_BLACK` in settings.
- [ ] **ArUco dict** `ARUCO_DICT` matches the rulebook markers. NOTE: each waypoint
      has a big (500 mm) + small (100 mm) marker — confirm both detect at the
      altitudes you fly (big from far, small when close).
- [ ] Camera indices correct (`FRONT_CAM_SOURCE`, `BOTTOM_CAM_SOURCE`).
- [ ] Lidar sector angles `LIDAR_LEFT_DEG` / `LIDAR_RIGHT_DEG` match the mount.
- [ ] For real semi-auto flight set **`ALIGN_DO_TAKEOFF = False`** (pilot takes off
      MANUALLY at the Start Zone and hands to GUIDED at WP1 — Misi 1 is manual).
- [ ] `LANDING_PAD_COLOR` set to the actual pad color (red/blue).

---

## 3. Bench sign-check (props OFF, before ever flying)

Hold the drone, run each phase, and confirm the commanded velocity is toward the
target. If it's backwards, flip the matching flag and re-check:

| Phase / mission | Watch | Flip if wrong |
|---|---|---|
| `align_marker`, `payload_drop`, `precision_land` | marker right → move right; marker forward → move fwd | `ALIGN_INVERT_LATERAL`, `ALIGN_INVERT_FORWARD` |
| `gate_approach` | gate right → strafe right; gate low → descend | `GATE_INVERT_LATERAL`, `GATE_INVERT_VERTICAL` |
| `line_follow` | line right → move right; line leans right → yaw right | `LINE_INVERT_LATERAL`, `LINE_INVERT_YAW` |
| `corridor_center` | closer to left wall → move right | `CORRIDOR_INVERT_LATERAL` |

- [ ] All four axes verified on the bench.

---

## 4. Pre-flight (every flight)

- [ ] Laptop: `python -m pytest tests -q` is green.
- [ ] SITL dry-run of the mission you're about to fly (`--mode test`).
- [ ] Battery charged; voltage sane on the GCS (remember ±30% PM error).
- [ ] Cooling fan running; `tegrastats` nominal (GR3D not throttling).
- [ ] Payload latched (`DROP_SERVO_CLOSED_PWM`); kit ≥100 g loaded.
- [ ] Props on, secure; area clear; RC ready for manual override.
- [ ] Pick the mission: a single phase (`--mission gate_approach`) for testing, or
      `mission_regional` / `mission_final` for a full chained run.
- [ ] Logs go to `logs/<mission>_<ts>.csv` (or set `--debug_path`).

## 5. In-flight

- [ ] Hand on the RC — be ready to take manual control / hit E-stop.
- [ ] Watch the console log for stage transitions and "FAILED" stages.
- [ ] Ctrl+C is a safe stop (sets the stop flag → mission lands).
- [ ] **Note:** Any mission phase failure/timeout will now trigger an auto-LAND, regardless of who commanded the takeoff.

---

## 6. Post-flight log review (the rosbag replacement)

Every flight writes a CSV. Review it before changing gains:

```bash
python3 tools/plot_debug.py            # newest log in logs/
python3 tools/plot_debug.py logs/<file>.csv
```

What to look for:
- **`error` / `ex` / `ey` → 0** and stays there: good centering. Oscillation = too
  much `kp` (or add `kd`); slow/biased = too little `kp` (or add a little `ki`).
- **`*_cmd` hitting the clamp** (`MAX_VELOCITY_MS` / `MAX_CLIMB_MS` / `MAX_YAW_RATE`)
  constantly = saturated; reduce gain or raise the limit deliberately.
- **`settled`** climbing then resetting repeatedly = jitter at the tolerance edge;
  loosen `ALIGN_TOLERANCE` or steady the platform.
- **`found = 0` bursts** = detector dropouts → re-calibrate HSV / lighting / ROI.
- **`dist_m` / `left_m` / `right_m`** sane and continuous through the corridor.
- **`alt` vs `vz_cmd`** on `precision_land`: descends only while centered.

Keep every CSV (one per flight) — record once, analyze many times without re-flying.

---

## 7. Known gaps to confirm (don't assume)

- Waypoint numbering is disputed in the rulebook — see [`docs/mission.md`](mission.md) §7.
  The code uses NAMED stages, so a numbering fix won't break logic.
- Per-stage params: Double vs Triple corridor timing is set (`CORRIDOR_SECONDS`
  3.0 / 6.0); other gate params are still shared — tune per venue.
- Sign-flip flags and HSV ranges are starting points — §2/§3 every session.
