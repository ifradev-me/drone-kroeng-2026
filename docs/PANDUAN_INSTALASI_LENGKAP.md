# 🚁 Panduan Lengkap Instalasi & Setup — AeroNusa KRTI 2026

> Disarikan dari [proposal.pdf](file:///d:/coding/projectku/drone/docs/proposal.pdf), [README.md](file:///d:/coding/projectku/drone/README.md), [aeronusa-pre-build-research.md](file:///d:/coding/projectku/drone/docs/aeronusa-pre-build-research.md), [CHECKLIST_SEBELUM_LOMBA.md](file:///d:/coding/projectku/drone/docs/CHECKLIST_SEBELUM_LOMBA.md), dan [specs.md](file:///d:/coding/projectku/drone/hardware/specs.md).

---

## 🧩 Gambaran Besar Sistem

Drone ini punya **3 "komputer" yang saling terhubung**:

```mermaid
graph LR
    A["🎮 Laptop (GCS)<br/>Dev + Simulasi + Monitor"] -->|Telemetry Radio| B["✈️ Pixhawk 6C<br/>Flight Controller"]
    C["🧠 Jetson Nano<br/>Companion Computer"] -->|UART MAVLink| B
    D["📡 RC Transmitter"] -->|2.4GHz| E["FrSky S6R<br/>RC Receiver"] --> B
```

| Komputer | Peran | Lokasi |
|---|---|---|
| **Laptop** | Develop kode, jalankan simulasi (SITL), monitor via Mission Planner | Di meja / GCS |
| **Pixhawk 6C** | Kontrol terbang (motor, stabilisasi, GPS, altitude) | Di drone |
| **Jetson Nano** | Computer vision, AI, kirim perintah navigasi ke Pixhawk | Di drone |

---

## 📦 Daftar Seluruh Hardware

Dari proposal PDF dan [specs.md](file:///d:/coding/projectku/drone/hardware/specs.md):

| Komponen | Part | Dipasang di | Terhubung ke |
|---|---|---|---|
| Flight Controller | **Pixhawk 6C** (Holybro) | Drone (tengah) | Semua sensor FC + Jetson |
| Companion Computer | **NVIDIA Jetson Nano** | Drone | RPLIDAR, kamera, Pixhawk |
| Motor | **T-Motor MN3508** ×4 | Drone (ujung arm) | ESC |
| ESC | **Hobbywing Pro 50A** ×4 | Drone | Motor + Pixhawk |
| Propeller | Non-metal | Motor | — |
| GPS + Compass | **u-blox M8N** | Drone (tiang GPS) | Pixhawk |
| Altitude sensor | **TF-Mini LiDAR** | Drone (bawah) | Pixhawk |
| 360° LiDAR | **RPLIDAR A2** | Drone | Jetson (USB) |
| Kamera depan | **Logitech C270** (USB) | Drone (depan) | Jetson (USB) |
| Kamera bawah | **IMX219-160** (CSI) | Drone (bawah) | Jetson (CSI port) |
| Servo payload | **MG90S** | Drone (bawah) | Pixhawk |
| Baterai | **LiPo 6200 mAh** | Drone | Power Module |
| Power Module | **Holybro PM06D** | Drone | Pixhawk + ESC |
| DC-DC Converter | **XL4015** step-down | Drone | Jetson (5V dari baterai) |
| RC Receiver | **FrSky S6R** 2.4G 6CH | Drone | Pixhawk |
| RC Transmitter | TBD | Pilot | — |
| Telemetry Radio | SiK/3DR class | Drone + Laptop | Pixhawk ↔ Laptop |

---

## 🔌 Peta Wiring (Siapa Nyambung ke Siapa)

```mermaid
graph TB
    subgraph "Di Pixhawk (langsung)"
        GPS["GPS M8N"]
        TFMini["TF-Mini LiDAR"]
        RCRx["FrSky S6R"]
        Telem["Telemetry Radio"]
        Servo["Servo MG90S"]
        ESC["ESC ×4 → Motor ×4"]
    end

    subgraph "Di Jetson Nano"
        RPLIDAR["RPLIDAR A2 (USB)"]
        FrontCam["Logitech C270 (USB)"]
        BotCam["IMX219 (CSI)"]
    end

    subgraph "Power"
        Batt["LiPo 6200mAh"]
        PM["PM06D"]
        DCDC["XL4015"]
    end

    Batt --> PM --> Pixhawk
    PM --> ESC
    Batt --> DCDC --> Jetson

    GPS --> Pixhawk
    TFMini --> Pixhawk
    RCRx --> Pixhawk
    Telem --> Pixhawk
    Servo --> Pixhawk

    RPLIDAR --> Jetson
    FrontCam --> Jetson
    BotCam --> Jetson

    Jetson -->|"UART (TELEM2)<br/>MAVLink 921600 baud"| Pixhawk
```

---

## 🛠️ LANGKAH INSTALASI — Tahap per Tahap

### ═══════════════════════════════════════
### TAHAP 1: Setup Laptop (Dev + Simulasi)
### ═══════════════════════════════════════

**Tujuan:** Bisa develop kode dan jalankan simulasi tanpa drone fisik.

#### 1.1 Install Python 3.10

> [!IMPORTANT]
> Harus **Python 3.10** — bukan 3.11, bukan 3.12, bukan 3.13. OpenCV 4.6.0.66 cuma support sampai 3.10.

- Download: https://www.python.org/downloads/release/python-3100/
- Install, centang "Add to PATH"

#### 1.2 Clone / Siapkan Project

```powershell
# Kalau belum ada repo:
cd D:\coding\projectku
git clone <URL-REPO> drone

# Kalau sudah ada (kamu sudah punya):
cd D:\coding\projectku\drone
```

#### 1.3 Buat Virtual Environment + Install Dependencies

```powershell
# Buat venv pakai Python 3.10
py -3.10 -m venv .venv

# Aktifkan venv
.venv\Scripts\activate

# Install semua library
pip install -r requirements.txt
```

Ini akan menginstall:
- `pymavlink` — komunikasi MAVLink ke Pixhawk
- `pyserial` — serial transport
- `numpy` — math/array
- `opencv-contrib-python==4.6.0.66` — computer vision (ArUco, HSV, dll)
- `matplotlib` — plot log terbang
- `pytest` — testing

#### 1.4 Install Mission Planner (Windows)

1. Download dari https://ardupilot.org/planner/docs/mission-planner-installation.html
2. Install seperti biasa
3. Mission Planner berfungsi sebagai:
   - **Simulator (SITL)** — tab Simulation → ArduCopter → Start
   - **Ground Control Station** — monitor drone, kalibrasi, upload parameter
   - **Firmware flasher** — flash ArduPilot ke Pixhawk

#### 1.5 Test Simulasi

```powershell
# Aktifkan venv dulu
.venv\Scripts\activate

# Jalankan test suite (tidak butuh drone/kamera)
python -m pytest tests -q

# Buka Mission Planner → tab Simulation → ArduCopter → Start
# Tunggu "ArduPilot Ready" + "EKF3 IMU0 is using GPS"

# Lalu di terminal:
python main.py --mode test --mission altitude_hold --connect udp:127.0.0.1:14550
```

✅ Kalau drone di simulasi terbang naik dan hover → laptop setup **selesai**.

---

### ═══════════════════════════════════════
### TAHAP 2: Setup Pixhawk 6C
### ═══════════════════════════════════════

**Tujuan:** Flight controller siap menerima perintah dari Jetson dan pilot.

#### 2.1 Flash Firmware ArduPilot

> [!CAUTION]
> **HARUS ArduPilot (ArduCopter), BUKAN PX4!** PX4 versi 1.14+ rusak di board ini karena drop driver MPU6000.

1. Buka **Mission Planner**
2. Sambungkan Pixhawk via USB
3. Pergi ke **Setup → Install Firmware**
4. Pilih **ArduCopter** (ikon quadcopter)
5. Pilih variant **Pixhawk1**
6. Flash, tunggu selesai

#### 2.2 Kalibrasi

Di Mission Planner, lakukan semua kalibrasi:

1. **Accelerometer** — ikuti instruksi putar-putar drone
2. **Compass** — putar drone di 3 sumbu (compass-nya dari GPS M8N)
3. **RC Calibration** — gerak-gerakkan semua stick RC ke ujung
4. **ESC Calibration** — ikuti prosedur Mission Planner

#### 2.3 Set Parameter Penting

```
SERIAL2_PROTOCOL = 2          # MAVLink2 di TELEM2 (untuk Jetson)
SERIAL2_BAUD = 921600         # Baud rate, harus sama dengan settings.py

FS_GCS_ENABLE = 2             # Failsafe: auto-LAND jika hilang kontak
FS_GCS_TIMEOUT = 15           # Timeout 15 detik

RC1_TRIM = 1500               # Trim RC di tengah
RC2_TRIM = 1500
```

#### 2.4 Sambungkan Sensor ke Pixhawk

| Sensor | Port di Pixhawk | Catatan |
|---|---|---|
| GPS M8N | GPS port | Include compass, kalibrasi wajib |
| TF-Mini LiDAR | Serial port (RNGFND1) | Set `RNGFND1_*` params |
| FrSky S6R | RC IN | Bind dulu dengan TX |
| Telemetry Radio | TELEM1 | Untuk koneksi ke Mission Planner |
| Servo MG90S | AUX OUT (channel 9) | Set servo function di MP |
| ESC ×4 | MAIN OUT 1-4 | Ikuti urutan motor ArduCopter |

#### 2.5 Cek Pre-arm

> [!WARNING]
> Board clone sering substitusi barometer (MS5607 vs MS5611) dan IMU. Kalau ada error pre-arm:
> - Set `BARO_OPTIONS` sesuai barometer yang terpasang
> - Cek IMU di log messages

Pastikan di Mission Planner muncul:
- ✅ GPS Fix 3D
- ✅ EKF OK (tidak ada "EKF variance")
- ✅ "Ready to arm"

---

### ═══════════════════════════════════════
### TAHAP 3: Setup Jetson Nano
### ═══════════════════════════════════════

**Tujuan:** Companion computer siap jalankan computer vision dan kirim perintah ke Pixhawk.

#### 3.1 Flash JetPack 4.6.6

> [!IMPORTANT]
> Jetson Nano sudah End-of-Life. Terkunci di **JetPack 4.6.6 / Ubuntu 18.04 / Python 3.6**.

1. Download SD Card Image dari NVIDIA:
   - JetPack 4.6.6 (R32.7.6)
2. Flash ke SD card pakai **Etcher** / **Rufus**
3. Boot Jetson Nano, ikuti setup wizard (username, password, timezone)

#### 3.2 Bebaskan UART untuk MAVLink

```bash
# UART default dipakai serial console, harus dimatikan
sudo systemctl disable nvgetty
sudo systemctl stop nvgetty
sudo reboot
```

> [!WARNING]
> **Tanpa langkah ini, Jetson tidak bisa berkomunikasi dengan Pixhawk via UART!**

#### 3.3 Tambah Swap (sebelum build OpenCV)

```bash
# RAM cuma 4GB, perlu swap untuk build OpenCV
sudo fallocate -l 4G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile

# Buat permanen (agar tetap ada setelah reboot)
echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
```

#### 3.4 Install Library Python

```bash
pip3 install -r requirements-jetson.txt
```

Ini menginstall:
- `pymavlink==2.4.41` — komunikasi MAVLink
- `pyserial` — UART + RPLIDAR USB
- `numpy==1.19.4` — versi terakhir yang support Python 3.6
- `pyrplidar` — driver RPLIDAR A2 (tanpa ROS!)

#### 3.5 Build OpenCV dari Source (dengan CUDA)

> [!IMPORTANT]
> **JANGAN `pip install opencv`** di Jetson! Harus build dari source supaya dapat CUDA acceleration.

```bash
# Pakai script yang sudah jadi (misalnya mdegans/nano_build_opencv)
# Target: OpenCV 4.5 atau 4.6 + contrib + CUDA
# Build memakan waktu 2-4 JAM — makanya swap sudah harus aktif

# Atau build manual:
# git clone opencv + opencv_contrib
# cmake dengan flag CUDA + contrib
# make -j4
```

Kenapa harus build sendiri:
- Supaya ArUco API-nya (lama: `Dictionary_get` + `detectMarkers`) **match** dengan versi laptop
- Supaya dapat akselerasi GPU CUDA untuk inference

#### 3.6 Test Kamera

```python
# Kamera USB (Logitech C270) — sederhana:
import cv2
cap = cv2.VideoCapture(0)

# Kamera CSI (IMX219) — WAJIB lewat GStreamer:
def gstreamer_pipeline(w=1280, h=720, fps=21):
    return (f"nvarguscamerasrc ! video/x-raw(memory:NVMM), width={w}, height={h}, "
            f"framerate={fps}/1 ! nvvidconv ! video/x-raw, format=BGRx ! "
            f"videoconvert ! video/x-raw, format=BGR ! appsink drop=true max-buffers=1")

cap = cv2.VideoCapture(gstreamer_pipeline(), cv2.CAP_GSTREAMER)
```

> [!CAUTION]
> **JANGAN** pakai `maxperf=1` di GStreamer — bikin Jetson overheat!
> Cap resolusi ke **720p @ 15-21fps** maksimal.

#### 3.7 Cooling WAJIB!

🔥 **Fan + heatsink WAJIB dipasang dan SELALU MENYALA:**
- Tanpa cooling, GPU throttle dari ~998MHz ke ~312MHz (−64% performa)
- Iklim Indonesia panas → drone kena matahari → throttle parah → misi gagal

Monitor suhu:
```bash
tegrastats    # Lihat GR3D (GPU), EMC (memory), temp
```

---

### ═══════════════════════════════════════
### TAHAP 4: Sambungkan Jetson ↔ Pixhawk
### ═══════════════════════════════════════

#### 4.1 Wiring

- Sambungkan **Jetson Nano UART** ke **Pixhawk TELEM2**
- Pin wiring:
  - Jetson TX → Pixhawk RX
  - Jetson RX → Pixhawk TX
  - GND → GND

#### 4.2 Pastikan Baud Rate Match

Di [settings.py](file:///d:/coding/projectku/drone/aeronusa/settings.py):
```python
FLIGHT_BAUD = 921600    # harus sama dengan SERIAL2_BAUD di Pixhawk
```

#### 4.3 Test Koneksi

```bash
# Di Jetson, SSH atau langsung:
source .venv/bin/activate   # atau langsung tanpa venv kalau system-wide

python3 main.py --mode flight --mission altitude_hold
# Ctrl+C sebelum arming kalau cuma test koneksi
```

✅ Kalau dapat heartbeat dan connect → link **berhasil**.

---

### ═══════════════════════════════════════
### TAHAP 5: Sambungkan Semua Sensor ke Jetson
### ═══════════════════════════════════════

| Sensor | Port di Jetson | Setting di settings.py | Test |
|---|---|---|---|
| RPLIDAR A2 | USB → `/dev/ttyUSB0` | `LIDAR_PORT` | Putar motor, cek scan |
| Logitech C270 | USB | `FRONT_CAM_SOURCE` (biasanya 0 atau 1) | `cv2.VideoCapture(N)` |
| IMX219 | CSI ribbon cable | `BOTTOM_CAM_CSI = True` | GStreamer pipeline |

---

### ═══════════════════════════════════════
### TAHAP 6: Kalibrasi Warna (setiap sesi/lokasi)
### ═══════════════════════════════════════

```powershell
# Di laptop atau Jetson:
python tools/color_calibrate.py
```

Ini membuka GUI untuk kalibrasi HSV range dari:
- 🟧 **Orange** — gate frame, waypoint base
- 🔴 **Red** — Red Box (drop target), landing pad
- 🔵 **Blue** — landing pad alternatif
- ⬛ **Black** — garis line-follow

Hasil disimpan ke [settings.py](file:///d:/coding/projectku/drone/aeronusa/settings.py).

> [!TIP]
> **Kalibrasi ulang setiap ganti lokasi / pencahayaan!** Warna HSV sangat sensitif terhadap cahaya.

---

## 📋 Urutan Kerja yang Benar

```mermaid
graph TD
    A["1️⃣ Laptop<br/>Setup venv + SITL<br/>Develop semua logika misi"] --> B["2️⃣ Pixhawk<br/>Flash ArduPilot<br/>Kalibrasi sensor"]
    A --> C["3️⃣ Jetson Nano<br/>Flash JetPack<br/>Build OpenCV<br/>Install library"]
    B --> D["4️⃣ Wiring<br/>Jetson ↔ Pixhawk (UART)<br/>Test koneksi"]
    C --> D
    D --> E["5️⃣ Integrasi per-misi<br/>Test dengan prop OFF dulu!<br/>Cek arah gerakan (bench sign-check)"]
    E --> F["6️⃣ Test terbang<br/>Cooling ON + monitor suhu<br/>Log setiap terbang"]
```

> [!IMPORTANT]
> **Kerjakan laptop sim DULU.** Semua logika misi harus jalan di simulasi sebelum nyentuh drone fisik. Ini menghemat crash dan baterai.

---

## ⚠️ Hal-hal yang JANGAN Dilakukan (Gotchas)

| ❌ JANGAN | ✅ HARUS |
|---|---|
| Install PX4 di Pixhawk | Pakai **ArduPilot** (ArduCopter) |
| Pakai DroneKit | Pakai **pymavlink** langsung |
| Pakai MAVSDK | MAVSDK itu untuk PX4, bukan ArduPilot |
| Pakai ROS | Plain Python, tanpa ROS |
| `pip install opencv` di Jetson | **Build dari source** dengan CUDA |
| Bump OpenCV > 4.6 di laptop | Pin ke **4.6.0.66** (API ArUco berubah di 4.7+) |
| `maxperf=1` di GStreamer | Cap **720p @ 15-21fps** |
| Terbang tanpa fan/heatsink | **SELALU** nyalakan cooling |
| Test di drone tanpa sim dulu | **SELALU** test SITL dulu |
| Terbang pertama kali dengan prop | **Prop OFF** untuk bench test pertama |

---

## 🏁 Checklist "Siap Terbang"

```
[ ] Laptop: venv aktif, pytest green, SITL jalan
[ ] Pixhawk: ArduPilot flashed, GPS fix, EKF OK, parameter set
[ ] Jetson: JetPack 4.6.6, nvgetty off, OpenCV built, library installed
[ ] Jetson ↔ Pixhawk: UART connected, heartbeat OK, baud match
[ ] Kamera: front (C270) + bottom (IMX219) terdeteksi
[ ] RPLIDAR: terdeteksi di /dev/ttyUSB0
[ ] Cooling: fan + heatsink ON
[ ] Warna: HSV dikalibrasi untuk lokasi ini
[ ] Servo: payload hold/release verified
[ ] RC: bound, trimmed, override switch ready
[ ] Safety: Emergency Stop, ELS configured (FS_GCS_ENABLE=2)
[ ] Baterai: charged, voltage terbaca di MP (ingat ±30% error PM clone)
```

---

## 📁 Struktur File Project — Apa di Mana

```
drone/
├── main.py                  ← ENTRY POINT: jalankan ini
├── aeronusa/
│   ├── settings.py          ← SEMUA angka tuning ada di sini
│   ├── control/
│   │   ├── pid.py           ← PID controller
│   │   └── vehicle.py       ← satu-satunya file yang ngomong MAVLink
│   ├── sensors/
│   │   └── camera.py        ← baca kamera (USB + CSI)
│   ├── vision/              ← "mata" drone
│   │   ├── aruco.py         ← deteksi ArUco marker
│   │   ├── gate.py          ← deteksi gate
│   │   ├── line.py          ← deteksi garis
│   │   ├── target.py        ← deteksi Red Box + Landing Pad
│   │   ├── color.py         ← HSV threshold
│   │   └── geometry.py      ← hitung error posisi
│   ├── mission/             ← logika setiap misi
│   │   ├── altitude_hold.py ← misi test (hello world)
│   │   ├── align_marker.py  ← centering ArUco
│   │   ├── gate_approach.py ← approach gate
│   │   ├── payload_drop.py  ← drop payload
│   │   ├── line_follow.py   ← ikut garis
│   │   └── precision_land.py← landing presisi
│   └── util/                ← helper
├── tools/
│   ├── color_calibrate.py   ← kalibrasi warna HSV
│   └── plot_debug.py        ← plot log terbang
├── requirements.txt         ← untuk laptop
├── requirements-jetson.txt  ← untuk Jetson Nano
├── docs/                    ← dokumentasi
└── hardware/                ← CAD + specs
```

---

## ❓ FAQ

**Q: Harus install apa duluan?**
A: Laptop → Pixhawk → Jetson → Wiring → Test tanpa prop → Test terbang.

**Q: Kenapa tidak pakai ROS?**
A: Jetson Nano terkunci di Ubuntu 18.04 (ROS Melodic = Python 2.7, sudah mati). Drone ini cuma perlu corridor centering, bukan SLAM. Plain Python lebih ringan dan cukup.

**Q: Kenapa tidak pakai PX4?**
A: PX4 v1.14+ drop support untuk IMU MPU6000 yang ada di Pixhawk 2.4.8 clone ini. Board-nya langsung hang. ArduPilot masih support.

**Q: OpenCV kenapa harus 4.6?**
A: ArUco API berubah total di OpenCV 4.7+. Jetson pakai 4.1.1 (API lama). Laptop harus pin ke 4.6 supaya kode-nya sama.

**Q: Berapa lama build OpenCV di Jetson?**
A: 2-4 jam. Pastikan swap 4GB sudah aktif sebelum build.
