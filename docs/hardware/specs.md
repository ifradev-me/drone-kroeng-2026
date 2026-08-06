# Hardware Specs — AeroNusa (KRTI 2026 VTOL)

Physical reference for the drone. Source: team KROENG KRTI 2026 proposal. **The Fusion 360 archive (`hardware/*.f3z`) is the source of truth for exact geometry** — numbers here are for quick context; verify dimensions in CAD.

> Values the proposal does **not** state are marked **TBD** — see the "To confirm" section. Several TBDs (AUW, battery, motor KV, prop) are required before control tuning.

## Airframe

- **Type:** Quadcopter (X), VTOL = vertical take-off & landing (not a hybrid/fixed-wing)
- **Role:** Semi-autonomous — manual takeoff, then autonomous gate nav → payload drop → line-follow → precision landing

## Dimensions (from CAD drawings, verify in `.f3z`)

- Prop-tip span (width): **≈ 600 mm**
- Overall bounding footprint: **≈ 432 × 599 mm**
- Arm (hub → motor center): **250 mm**
- Height: **TBD** (shown in CAD Fig. 11 but not legibly stated — read from `.f3z`)

## Mass

- Actual all-up weight (AUW): **TBD** — needed for PID/thrust tuning and flight-time estimate
- Regulation cap: total incl. payload **≤ 25 kg**

## Components

| Subsystem | Part | Key specs / notes |
|---|---|---|
| Flight controller | **Pixhawk 6C** | Genuine Holybro, FMUv6C (STM32H743, 2MB flash, onboard IMU ×3 + baro ×2 + mag). Runs ArduPilot/ArduCopter |
| Companion computer | **NVIDIA Jetson Nano** | JetPack 4.6.6 / Ubuntu 18.04 / Python 3.6 / CUDA 10.2; 4 GB RAM |
| Motors | **T-Motor MN3508** ×4 | **KV: TBD** (MN3508 ships in several KV — affects prop match & thrust) |
| ESC | **Hobbywing Pro 50A** ×4 | ⚠️ CAD wiring labels it "Sky Walker" — verify actual ESC model |
| Propellers | Non-metal (regulation) | **Size/pitch: TBD** |
| Payload servo | **MG90S** | Drives the payload-release latch |
| Battery | **LiPo 6200 mAh** | **Cell count (S): TBD** — needed for voltage/thrust/flight-time |
| Power module | **Holybro PM06D** | Battery → Pixhawk + ESC power & sensing |
| DC-DC converter | **XL4015 step-down** | Powers the Jetson from the main pack |
| GPS / compass | **u-blox M8N** | Onboard magnetometer. Pixhawk 6C also has internal mag (IST8310) — both active, external preferred |
| Altitude rangefinder | **TF-Mini LiDAR** | 0.1–12 m, up to 100 Hz, downward; wired to **Pixhawk via TELEM3 (SERIAL4 UART)** |
| 360° LiDAR | **RPLIDAR A2** | ~18 m range, 0.33° angular res; wired to **Jetson** (USB) |
| Front camera | **Logitech C270** | USB UVC; gate detection |
| Bottom camera | **IMX219-160** | CSI, 160° FOV; ArUco / red box / line / landing pad |
| RC receiver | **FrSky S6R** | 2.4 GHz, 6CH, ACCST |
| RC transmitter | **TBD** (model) | — |
| Telemetry radio | **TBD** (model) | "FPV/telemetry radio" in proposal; likely SiK-class — confirm |

## Wiring / connection map

**On Pixhawk 6C (direct):** GPS M8N → GPS1 port · TF-Mini → **TELEM3 / SERIAL4 (UART 115200 baud)** · FrSky S6R → RC IN · telemetry radio → TELEM1
**On Jetson (companion):** RPLIDAR A2 (USB) · Logitech C270 (USB) · IMX219 (CSI)
**Jetson ↔ Pixhawk:** MAVLink over **UART (TELEM2)** via pymavlink — Jetson sends GUIDED velocity setpoints

**Power chain:** LiPo 6200 mAh → PM06D → Pixhawk 6C + ESCs; XL4015 step-down → Jetson

## Sensor mounting & orientation

- **Downward (bottom):** IMX219-160 camera (ArUco/box/line/pad), TF-Mini (altitude), payload compartment + release
- **Forward (front):** Logitech C270 (gate detection & approach)
- Payload compartment placed near the **center of gravity** for balance

## Payload system

- **Payload:** First Aid Bag Kit (OneMed) — carried in a bottom compartment sized to the kit
- **Release:** plate held by an MG90S servo + safety latch; triggered via `MAV_CMD_DO_SET_SERVO`
- Mechanism mounted below the body center, near CG

## Physical regulation constraints

- AUW incl. payload ≤ 25 kg · propellers must be **non-metal** · must carry the First Aid Bag Kit · Emergency Stop + Emergency Landing required · GCS link on permitted frequencies only

## To confirm (blocking for control/perf work)

1. **AUW** — required for PID gains and thrust headroom
2. **Battery cell count (S)** and capacity-derived flight time
3. **Motor KV** (MN3508 variant) → prop matching
4. **Propeller size/pitch**
5. **ESC model** — proposal text vs CAD label disagree
6. **Drone height** — read from `.f3z`
7. **Telemetry & TX models**