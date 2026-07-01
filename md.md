This confirms pymavlink still supports 3.6 today (Python 3.6 classifier present), and it's a pure-C-extension package that ships prebuilt wheels — but note the wheel downloaded here is `cp310`, meaning on the Jetson (`cp36`), pip would need to either find a `cp36` wheel or build from source (it ships a C extension `mavnative`, requiring a C compiler on target, or falls back to pure Python parsing — pymavlink generally works pure-Python too). This is a real but moderate risk: unpinned means a future pymavlink release could drop 3.6 support (as numpy already has, hence the explicit `numpy==1.19.4` pin) with no warning, and there's no equivalent explicit pin/comment for pymavlink like there is for numpy. Worth flagging as a settings-discipline/dependency-pinning gap, not a currently-broken bug.

Now I have sufficient findings across all categories. Let me compile the final report.

## Summary of Review

I read `CLAUDE.md`, `docs/mission.md`, `hardware/specs.md`, `README.md`, `docs/bringup-checklist.md`, `docs/aeronusa-temuan-setup.md`, then the entire `aeronusa/` package (control, mission, sensors, vision, util), `main.py`, all of `tests/`, `tools/plot_debug.py`, both requirements files, and ran the full pytest suite (38/38 pass).

---

## CRITICAL

**1. `aeronusa/mission/altitude_hold.py:54-56`** — When telemetry hasn't arrived yet (`alt is None`), the loop does `continue` **without calling `vehicle.send_velocity_body()`**:
```python
alt = vehicle.get_relative_altitude()
if alt is None:
    continue  # no telemetry yet; keep the loop alive
```
This skips the setpoint send entirely. Every other mission (`align_marker`, `gate_approach`, `payload_drop`, `precision_land`, `line_follow`, `corridor_center`) correctly sends a zero/hold velocity on a bad read; `altitude_hold` — the project's own reference "hello world" template that new missions are told to copy — does not. If `GLOBAL_POSITION_INT` ever glitches or the EKF hiccups mid-hold, this stalls the ≥10 Hz stream and ArduCopter brakes per GUIDED failsafe (not catastrophic by itself, but it's the one template mission that violates the project's own rule 4(b), and it's the pattern developers will copy for new "hello world"-style missions). **Fix:** `vehicle.send_velocity_body(0.0, 0.0, 0.0)` before `continue`, matching every other mission.

**2. `aeronusa/sensors/lidar.py:92-104` (`RPLidar.get_scan`), consumed by `aeronusa/mission/corridor_center.py:61`** — `get_scan()` blocks on an **unbounded** iteration over a `pyrplidar` generator until it sees a `start_flag`, with no timeout and no cap on iterations:
```python
def get_scan(self):
    scan = []
    for meas in self._iter:
        scan.append((meas.angle, meas.distance))
        if getattr(meas, "start_flag", False) and len(scan) &gt; 1:
            break
    return scan
```
This is called once per `corridor_center` loop iteration, *before* `vehicle.send_velocity_body()` is reached. A full RPLIDAR A2 revolution can take on the order of 100-200 ms depending on scan mode/motor RPM, and if a `start_flag` is ever missed (documented in the code's own comment as version-dependent glue: "attribute names can vary by version"), or the device stalls/USB hiccups, this call can block indefinitely — starving the ≥10 Hz GUIDED setpoint stream in exactly the corridor phase (Double gate, only 1000 mm long) where the drone is closest to walls. This is the single highest-risk blocking call in the codebase because it sits directly in the send path with zero timeout, unlike the camera reads (which are guarded by `ok` checks and OpenCV's own typically-fast non-blocking-ish failure behavior). **Fix:** enforce a max iteration count or wall-clock timeout inside `get_scan()`; on timeout, return the partial/empty scan (or `None`) so the caller's existing "not found -&gt; hold + go straight" path still executes and a setpoint is still sent every tick. Also consider running lidar acquisition in a background thread that the control loop polls non-blockingly (like `Vehicle.pump()` does for MAVLink).

**3. No Emergency Landing System / lost-link handling implemented in companion code.** `docs/mission.md` §6 requires "auto vertical landing if lost contact &gt; 15 s"; `docs/bringup-checklist.md` lists it only as a hardware/FC-param checkbox. Grep across `aeronusa/` shows no code that tracks heartbeat recency, detects a stale MAVLink link, or reacts to it — `Vehicle` has no `last_heartbeat`/timeout concept at all (`aeronusa/control/vehicle.py` — only blocking `recv_match(timeout=...)` calls inside `set_mode`/`arm`/`disarm`, none of which run continuously during a mission). This means ELS is **entirely delegated to ArduPilot's own `FS_*` parameters**, unconfigured and unverified anywhere in this repo. If those FC-side failsafe params are ever mis-set (a real risk given "Pixhawk clone, substituted baro/IMU" caveats already noted for this board), there is no companion-side backstop. **Fix:** at minimum, document + verify the exact ArduPilot `FS_*`/`GCS_*` parameter set that satisfies the &gt;15 s rule as part of `docs/bringup-checklist.md` (with actual parameter names and values, not just a checkbox), and/or add a companion-side watchdog that detects heartbeat staleness and independently forces `LAND`.

**4. `aeronusa/mission/base.py:107-114` (`Mission.run`)** — When `settings.ALIGN_DO_TAKEOFF = False` (the documented real-flight semi-auto config — bringup-checklist.md line 59-60: pilot takes off manually, hands off at WP1), `owns_flight` is `False`, so:
```python
if owns_flight and not self.LANDS_WHEN_DONE:
    vehicle.land()
```
never fires. Any standalone non-terminal mission run this way (`gate_approach`, `payload_drop`, `align_marker`, `line_follow`, `corridor_center` — exactly the missions used for single-phase retries per `docs/mission.md` §8: "just run the single phase mission you need to resume from") that times out, fails to find its target, or otherwise returns from `execute()` without having reached `LANDS_WHEN_DONE`, leaves the vehicle in GUIDED with **no further setpoints and no LAND commanded**. The only backstop is ArduCopter's own GUIDED no-setpoint brake/hold — which holds position but does not land, and the human operator is the only remaining safety layer. This is plausibly intentional (a phase failure during a manual-assisted retry should let the pilot regain RC control, not auto-land mid-corridor into a wall), but it is **not documented as a deliberate decision** anywhere, and it directly contradicts the general framing in README.md ("Ctrl+C...commands LAND rather than dropping out of GUIDED with no setpoints") which could be misread as covering *all* stop paths, not just Ctrl+C. **Fix:** explicitly document this behavior (timeout/failure in real semi-auto mode = hold in place, pilot must take over) in the bringup checklist under "in-flight," and confirm this is truly the desired behavior with the team before flying — it's a genuine judgment call, not obviously a bug, but it's an undocumented critical-path decision.

---

## HIGH

**5. `aeronusa/mission/corridor_center.py:66-74`** — When `corridor_error()` returns `found=False` (both walls not seen, e.g. lidar sensor degraded, dust/glare, or genuinely no walls in view), the mission commands blind forward flight at `CORRIDOR_FORWARD_MS` with zero lateral correction:
```python
if not found:
    vehicle.send_velocity_body(forward, 0.0, 0.0)
```
This is correctly documented as intentional ("no two walls in view: keep going straight"), and is defensible for the Single Gate case (no walls by design). But inside `corridor_center` — which per the mission architecture is *only* invoked for Double/Triple gates that DO have walls — a `found=False` during the actual tunnel traverse (e.g., a lidar glitch, not "no walls") is indistinguishable in code from "no walls expected," and the drone continues flying forward blind into a 1000-1700mm-wide corridor with no lateral awareness. Given the Double corridor is only 1 m long, a lidar dropout at the wrong instant plus a bad approach centering (camera's job, which itself is only synthetic-tested — see finding 10) compounds risk. **Fix:** distinguish "walls legitimately absent" (expected only pre-entry) from "walls expected but not found" (mid-corridor); consider holding/slowing rather than same-speed blind advance if `found` flips to False after having previously been True in the same run.

**6. `aeronusa/settings.py:146` — `ARUCO_MARKER_LENGTH_M = 0.10`** is defined with a comment "for pose, if used" but is **never referenced anywhere** in `aeronusa/vision/aruco.py` or any mission — `ArucoDetector.detect()`/`.find()` only return pixel corners/center, never solve pose via `solvePnP`. Meanwhile `docs/mission.md` explicitly requires handling **two marker sizes per waypoint** (500 mm big + 100 mm small — "`vision/aruco.py` must handle both sizes"). The current code has no size-aware pose logic at all, and the single scalar setting can't represent two sizes even if pose were added later. This is a roadmap gap masquerading as a settings entry — flag clearly to the team that ArUco is pixel-only right now, not distance/pose-aware, and the dual-marker-size requirement is unimplemented.

**7. `requirements-jetson.txt:10`** — `pymavlink` is **unpinned** (unlike `numpy==1.19.4`, which is explicitly pinned with a Python-3.6 rationale comment). An unpinned `pip3 install` on a freshly-flashed Jetson could pull whatever the latest pymavlink is at that time; it happens to still declare Python 3.6 support today, but there is no guarantee of that at some future re-flash/rebuild, and there's no comment recording why it's safe to leave unpinned (contrast with the explicit reasoning given for the numpy and OpenCV pins). **Fix:** pin `pymavlink` to a known-3.6-compatible version with a comment, mirroring the numpy/opencv pin style, so a future `pip install` doesn't silently break on the Jetson right before a competition.

**8. Frame/unit consistency is internally fine but rests on unverified assumptions.** `send_velocity_body` uses `MAV_FRAME_BODY_OFFSET_NED` consistently across every mission caller (`aeronusa/mission/*.py`); no caller ever uses `send_velocity_ned` (defined in `vehicle.py:167` but dead code — not a bug, just unused). Units are consistent (meters throughout, matching MAVLink; `GATE_OPENING_M=1.5` matches the 1500mm rulebook spec correctly converted). However, the sign conventions (`ALIGN_INVERT_LATERAL`, `GATE_INVERT_VERTICAL`, `CORRIDOR_INVERT_LATERAL`, etc.) are all **defaulted to `False`** in `settings.py` and explicitly flagged in `docs/bringup-checklist.md` §3 as "verify on the bench" — meaning the actual physical sign correctness of every axis is **unverified and untested by anything in this repo** (synthetic tests only check that the PID math and sign-flip logic is *internally self-consistent*, e.g. `test_velocity_from_error_signs` — they cannot check whether "marker right → +vy" is physically true on the real airframe/camera mount). This is appropriately called out in the checklist already; flagging here so it's explicit in this audit too.

**9. Over-trusted synthetic tests — every "vision" and "gate-type" claim in the roadmap rests entirely on synthetic OpenCV canvases**, not real footage:
   - `tests/test_vision.py` draws solid-fill rectangles of exact BGR `(17,146,233)` orange, exact red `(0,0,255)`, exact black `(0,0,0)` on a flat green background with zero noise, zero lighting variation, zero motion blur, zero perspective distortion, zero partial occlusion. `test_gate_centered_distance_and_type` and `test_gate_type_counts` "prove" gate detection and geometric type classification (`single`/`double`/`triple`) only against these idealized rectangles — this says nothing about whether the real orange Benner material, outdoor Aceh lighting, motion blur from a moving quadcopter, or partially-visible gate poles will produce clean 4-corner contours.
   - `tests/test_lidar.py` uses hand-built synthetic scans with clean, noise-free, perfectly-symmetric wall returns — proves the `corridor_error`/`sector_distance` **math** is correct, says nothing about real RPLIDAR A2 return quality against plywood walls, specular reflections, or the mounting-angle assumption (`LIDAR_LEFT_DEG=270`, `LIDAR_RIGHT_DEG=90` are explicitly marked "verify mounting!" in settings.py).
   - `tests/test_sequence.py` uses a fully fake `_FakeVehicle`/`_FakeLogger` — proves the sequencer's control flow (ordering, landing-once, overlay application) is correct, says nothing about real GUIDED mode behavior, real arming delays, or real pymavlink message timing.
   - README.md's roadmap marks all of these `[x]` done. Every one of them should be read as "logic self-consistent under synthetic input, not yet validated against real hardware/footage" — the README's own Testing section actually says this correctly ("Hardware/SITL behavior... still needs the hybrid SITL + webcam testing"), but the roadmap checkmarks could be misread by a team member as "field-ready."

**10. `aeronusa/mission/gate_approach.py` and the whole gate pipeline's geometric type classifier (`classify_type` in `aeronusa/vision/gate.py:73-79`)** counts contours to guess single/double/triple. This is validated only against two synthetic rectangles side-by-side (`test_gate_type_counts`). In the field, partial gate visibility, shadows fragmenting a single gate's orange region into multiple contours, or two real gates merging into one blob at a distance, would all silently misclassify — with no fallback/consistency check across frames. The code's own docstring correctly flags this ("VALIDATE in the field; if unreliable, switch to YOLO") — worth re-emphasizing given Misi 2/3 (60 of 100 points) depend on correct gate handling.

---

## MEDIUM

**11. Hardcoded numbers outside `settings.py`:** Scan across `aeronusa/` found no significant tunable constants (gains, thresholds, PWMs) hardcoded outside `settings.py` — this discipline is well-maintained. Minor: `aeronusa/sensors/lidar.py:27` `min_dist_m=0.05` (self-return/noise rejection threshold) is a function default parameter, not sourced from `settings.py`; `aeronusa/mission/corridor_center.py:33-34` does pass it through from `RPLidar(...)`'s constructor defaults but never exposes it as a settings key, so tuning it requires editing `lidar.py` directly, breaking the "settings.py is the only place with tunables" convention. Same for `HSVColor.mask()`'s `blur=5, open_ksize=3, close_ksize=5` morphology kernel sizes in `aeronusa/vision/color.py:30` — these directly affect real-world detection robustness (blur/morphology kernel size vs. camera resolution/noise) but are code constants, not settings.

**12. `aeronusa/control/vehicle.py:167` `send_velocity_ned`** is dead code (never called by any mission). Not dangerous, but worth removing or wiring up intentionally so it doesn't get accidentally used later with an untested frame mismatch against the rest of the body-frame-only codebase.

**13. `docs/mission.md` and `README.md` both note real rulebook ambiguities (waypoint numbering, Misi 2 scoring math, field size) that are correctly *not* hardcoded into the state machine (named stages used instead, per `mission.md` §7-8) — this is good practice, not a finding, but worth confirming the team has since gotten organizer clarification before Regional.

---

## Cannot verify without real SITL / footage / hardware

- **Whether any velocity-setpoint sign is physically correct.** All `*_INVERT_*` flags default `False`; the bench sign-check in `docs/bringup-checklist.md` §3 is the only real check, and it hasn't been run (no hardware/SITL flight was performed in this review, per the task's permitted-actions constraint).
- **Whether the HSV thresholds (`HSV_ORANGE`, `HSV_RED`, `HSV_BLUE`, `HSV_BLACK` in `aeronusa/settings.py`) match the real orange Benner, red crate, or black dashed line under actual field lighting.** All vision tests use exact, synthetic, noise-free fills of the same nominal color — this cannot validate real-world HSV robustness, outdoor glare, or Aceh-specific lighting conditions.
- **Whether RPLIDAR A2 sector centering (`LIDAR_LEFT_DEG=270`, `LIDAR_RIGHT_DEG=90`) actually corresponds to the true left/right walls given the real sensor mounting orientation on the airframe.** Only synthetic scans were tested; the mounting-angle assumption is explicitly unverified in the code's own comments.
- **Whether `get_scan()`'s blocking behavior (finding #2) actually causes a real-world control-loop stall long enough to matter**, i.e., real RPLIDAR A2 revolution timing/jitter under the pyrplidar driver on the actual Jetson UART/USB bus — this requires real hardware to measure.
- **Whether ArduCopter's FC-side `FS_*` failsafe parameters are actually configured to satisfy the rulebook's &gt;15 s lost-contact auto-land requirement.** Nothing in this repo configures or tests those FC parameters; they live entirely outside the codebase.
- **Whether the geometric gate-type classifier (`classify_type`) is reliable against real gate photos/video**, including partial occlusion, multiple real gates in frame, and shadows — only tested against two flat synthetic rectangles.
- **Whether `solvePnP`-based gate distance estimation (`aeronusa/vision/geometry.py:solve_square_pose`) gives usable real-world distances**, given the camera intrinsics are an admitted placeholder (`camera_matrix_from_fov`, not a real `cv2.calibrateCamera` result) — this affects the `GATE_PASS_DISTANCE_M` commit decision in `gate_approach.py`.
- **Whether the Jetson's actual thermal/CPU load (OpenCV HSV pipeline + ArUco + GStreamer CSI decode + pymavlink polling, all in one process) can sustain the required ≥10 Hz loop rate in practice** — this is a real-time performance question that synthetic/unit tests cannot answer; only real hardware profiling (`tegrastats` under load) can.
- **Whether an unpinned `pymavlink` install on a freshly-imaged Jetson would actually succeed and behave identically to the dev-laptop version** (finding #7) — this requires an actual Jetson provisioning run to confirm.

A clean result in this review does **not** mean the code is flight-ready. Every finding above should be closed out or explicitly accepted with sign-off before this stack flies near people, and the real-hardware/SITL items in this last section must be exercised — synthetic tests passing is not evidence of real-world correctness.

**Key files referenced** (all absolute):
- `d:\coding\projectku\drone\CLAUDE.md`, `d:\coding\projectku\drone\docs\mission.md`, `d:\coding\projectku\drone\hardware\specs.md`, `d:\coding\projectku\drone\README.md`, `d:\coding\projectku\drone\docs\bringup-checklist.md`
- `d:\coding\projectku\drone\aeronusa\mission\altitude_hold.py`
- `d:\coding\projectku\drone\aeronusa\mission\base.py`
- `d:\coding\projectku\drone\aeronusa\mission\corridor_center.py`
- `d:\coding\projectku\drone\aeronusa\sensors\lidar.py`
- `d:\coding\projectku\drone\aeronusa\control\vehicle.py`
- `d:\coding\projectku\drone\aeronusa\settings.py`
- `d:\coding\projectku\drone\aeronusa\vision\aruco.py`
- `d:\coding\projectku\drone\aeronusa\vision\gate.py`
- `d:\coding\projectku\drone\aeronusa\vision\color.py`
- `d:\coding\projectku\drone\requirements-jetson.txt`
- `d:\coding\projectku\drone\tests\test_vision.py`, `d:\coding\projectku\drone\tests\test_lidar.py`, `d:\coding\projectku\drone\tests\test_sequence.py`
