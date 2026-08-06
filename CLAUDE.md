# CLAUDE.md — AeroNusa (KRTI 2026 VTOL Autonomous Drone)

Autonomous quadcopter for the KRTI 2026 VTOL division: semi-autonomous medical-payload delivery — manual takeoff, then autonomous gate navigation, payload drop, line-following, and precision landing. Computer vision runs on a companion computer; flight control runs on a Pixhawk.

## Stack (fixed — do not propose alternatives without asking)

- **Flight controller:** Pixhawk 6C running **ArduPilot / ArduCopter** (firmware target "CubeBlack" or "Pixhawk6C")
- **Companion computer:** NVIDIA Jetson Nano — **JetPack 4.6.6, Ubuntu 18.04, Python 3.6, CUDA 10.2**
- **FC ↔ companion comms:** **pymavlink** over UART/USB
- **Language/runtime:** Python, single process, **no ROS**
- **Sensors:** front cam (Logitech C270, USB) · bottom cam (IMX219-160, CSI) · RPLIDAR A2 (360°) · TF-Mini (altitude)

## Critical rules (YOU MUST follow — these override your defaults)

1. **Firmware is ArduPilot, NOT PX4.** PX4 is broken on this board (validated only up to v1.13.4; v1.14+ drops the MPU6000 driver → boot hang on this clone). Never suggest PX4, `px4_sitl`, or QGroundControl as the primary GCS.
2. **Control via pymavlink in GUIDED mode.** Set mode GUIDED, then stream `SET_POSITION_TARGET_LOCAL_NED` velocity setpoints continuously at **≥10 Hz** (ArduCopter in GUIDED expects a steady stream; if it stops, the copter holds/brakes per failsafe params).
   - **Never use DroneKit** — unmaintained/dead.
   - **Never use the MAVSDK Offboard plugin** — it is PX4-only and not the ArduPilot path.
3. **No ROS.** Read RPLIDAR A2 with **pyrplidar** (or the Slamtec SDK) directly; do gate-centering logic in plain Python. Do not introduce `roscore`, `rospy`, MAVROS, costmaps, or any nav stack. (Task is corridor-centering, not SLAM.)
4. **OpenCV ArUco — OLD API only.** Jetson ships OpenCV 4.1.1. Use `cv2.aruco.Dictionary_get(...)` + `cv2.aruco.detectMarkers(...)`. **Never use the 4.7+ `cv2.aruco.ArucoDetector` class.** On the dev laptop, pin `opencv-contrib-python==4.6.0.66` so code matches the Jetson.
5. **CSI camera (IMX219) — GStreamer only.** Read it via an `nvarguscamerasrc` pipeline ending in `appsink drop=true max-buffers=1`, with capped resolution/fps (**≤720p, ≤21 fps**). **Never** `cv2.VideoCapture(0)` for the CSI cam. **Never** set `maxperf=1` (it overheats the SoC). The USB cam (C270) uses `cv2.VideoCapture(0)`.
6. **Companion code targets Python 3.6 / Ubuntu 18.04.** Do not use 3.7+/3.8+-only features in code that runs on the Jetson (no walrus `:=`; verify any stdlib feature exists in 3.6).
7. **Same code runs sim and hardware** via a `--mode` flag (`test` = ArduCopter SITL, `flight` = real drone). Keep the control loop backend-agnostic.

## Architecture at a glance

Single-process control loop, **≥10 Hz**:
`read sensors → compute error → PID → velocity setpoint → pymavlink (GUIDED)`

Sensor → control responsibility:
- **Front cam (C270):** detect & align to the gate opening (Single/Double/Triple), handle approach.
- **RPLIDAR A2 (left + right sectors of the scan):** lateral centering inside Double/Triple corridors (walls present).
- **Bottom cam (IMX219):** ArUco markers (WP1/WP4), Red Box (drop target), dashed line (line-follow), Landing Pad.
- **TF-Mini:** altitude hold (~1 m).
- **Payload drop (servo MG90S):** `MAV_CMD_DO_SET_SERVO`.

Gate facts that drive logic: interior opening **1500×1500 mm**; corridor walls **Single=0 / Double=1000 / Triple=2000 mm**. Single gate has no walls → camera handles it, not lidar. Double corridor is only 1000 mm long → the drone must already be centered when entering (camera's job); lidar just holds center through the short tunnel. Camera and lidar are a relay, not redundant controllers.

Debug = **log-to-file + offline plotter** (this replaces rosbag/RViz): each flight writes PID + sensor data to a file; a separate plotter script visualizes it.

## Commands

```bash
# Simulation (dev laptop)
sim_vehicle.py -v ArduCopter --console --map     # start ArduCopter SITL
python3 main.py --mode=test                       # run mission against SITL

# Hardware (on the Jetson; ArduCopter armed and GUIDED-capable)
python3 main.py --mode=flight --debug_path=logs/flightN

# Plot a debug log
python3 plot_debug.py                             # set target log file in-script
```
(Adapt entry-point filenames to the actual code as it grows — structure above is the intended convention; the repo starts fresh.)

## Conventions

- Plain Python, single process. One PID controller per corrected axis.
- Velocity setpoints in the correct frame (body/NED). Never block or stall the setpoint loop.
- Develop & test CV on the laptop first (matched OpenCV version) before deploying to the Jetson — iteration on the Nano is slow.
- Mind the Jetson's 4 GB RAM: prefer classical CV (color/contour/pose) over heavy models. Use TensorRT only if a neural net is unavoidable.

## Hardware gotchas (this specific board)

- Pixhawk 6C is genuine Holybro (STM32H743, FMUv6C): 2MB flash, triple IMU, dual baro, onboard mag (IST8310). No clone-specific workarounds needed.
- External M8N compass is still preferred (less FC-body interference) — ArduCopter will auto-select via compass priority.
- Jetson UART: `nvgetty` must be disabled (`sudo systemctl disable nvgetty`) to free the port for MAVLink.

## Reference repo

`github.com/sieuwe1/Autonomous-Ai-drone-scripts` — same stack (ArduCopter + Jetson Nano + GUIDED + plain Python, no ROS, real-flight tested).
- **Take:** loop structure, PID controllers, the GUIDED/pymavlink pattern, file-logging + plotter debug, the SITL `test` mode.
- **Do NOT copy the lidar code** — it uses a single-point **TF Luna** (forward distance to a person). We use a **360° RPLIDAR** for corridor centering — different sensor, different task. Write that part fresh.
- **Check its license before reusing any code** (no explicit LICENSE file present; study it as a pattern).

## More detail
Physical hardware reference: hardware/specs.md.
Full reasoning, version constraints, camera thermal notes, and setup commands: see `docs/aeronusa-pre-build-research.md`.