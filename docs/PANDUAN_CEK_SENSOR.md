# 🔍 Panduan Cek Sensor & Koneksi Laptop ↔ Pixhawk — AeroNusa

**Tim KROENG · KRTI 2026 VTOL**  
Referensi: hardware/specs.md · aeronusa/settings.py · aeronusa/sensors/

---

## Overview Sensor

| # | Sensor | Terhubung ke | Port | Tugas |
|---|--------|-------------|------|-------|
| 1 | **Logitech C270** (front cam) | Jetson Nano | USB | Gate detection & approach |
| 2 | **IMX219-160** (bottom cam) | Jetson Nano | CSI | ArUco / Red Box / Line / Landing Pad |
| 3 | **TF-Mini LiDAR** (rangefinder) | Pixhawk 2.4.8 | SERIAL4/5 | Altitude hold ~1 m |
| 4 | **RPLIDAR A2** (360°) | Jetson Nano | USB (/dev/ttyUSB0) | Corridor centering |

---

## 📡 Koneksi Laptop ↔ Pixhawk (Dulu Dulu!)

Sebelum cek sensor apapun, pastiin koneksi ke Pixhawk bisa berjalan.

### Cara Koneksi via USB (paling mudah untuk cek)

1. **Sambungkan USB** dari Pixhawk ke laptop (kabel micro-USB ke USB port laptop)
2. **Buka Mission Planner** (Windows) — download di https://firmware.ardupilot.org/Tools/MissionPlanner/
3. Di pojok kanan atas Mission Planner:
   - Pilih **COM port** yang muncul (biasanya COM3, COM4, dst)
   - Set baud rate: **115200**
   - Klik tombol **CONNECT**
4. Tunggu — Mission Planner akan download parameter dari Pixhawk (~10-20 detik)

### Cara Koneksi via MAVProxy (CLI, dari laptop)

```bash
# Install MAVProxy (dari terminal/PowerShell)
pip install MAVProxy

# Connect via USB (ganti COM3 sesuai device manager)
mavproxy.py --master=COM3 --baudrate=115200 --aircraft=AeroNusa

# Atau kalau pakai telemetry radio (SiK)
mavproxy.py --master=COM5 --baudrate=57600
```

### Cara Koneksi via pymavlink (Python, untuk development)

```python
# Di laptop untuk cek/debug (bukan di Jetson)
from pymavlink import mavutil

# Ganti 'COM3' sesuai device manager Windows
conn = mavutil.mavlink_connection('COM3', baud=115200)
conn.wait_heartbeat()
print("Heartbeat dari system %u component %u" % (
    conn.target_system, conn.target_component))
```

> [!IMPORTANT]
> Cek Device Manager Windows (Win+X → Device Manager → Ports) untuk tau nomor COMx yang benar saat Pixhawk disambung via USB.

### Parameter Pixhawk 6C yang WAJIB di-set (Mission Planner → Full Parameter List)

| Parameter | Nilai | Keterangan |
|-----------|-------|-----------|
| `SERIAL2_PROTOCOL` | `2` | MAVLink 2 di TELEM2 (untuk Jetson) |
| `SERIAL2_BAUD` | `921` | = 921600 bps (match `FLIGHT_BAUD` di settings.py) |
| `SERIAL4_PROTOCOL` | `9` | RangeFinder di TELEM3 (SERIAL4 port) |
| `SERIAL4_BAUD` | `115` | = 115200 bps (default TF-Mini UART) |
| `RNGFND1_TYPE` | `20` | TF-Mini Benewake Serial (UART) |
| `RNGFND1_MIN_CM` | `10` | Minimum range 10 cm |
| `RNGFND1_MAX_CM` | `800` | Maximum 8 meter |
| `RNGFND1_ORIENT` | `25` | Downward facing |
| `RNGFND1_GNDCLEAR` | `10` | Jarak ke tanah saat landing (cm) |
| `EK3_SRC1_POSZ` | `2` | Gunakan rangefinder untuk altitude source |
| `SR2_EXT_STAT` | `4` | Stream GPS_RAW_INT, SYS_STATUS, battery ke TELEM2 (Jetson) |
| `SR2_EXTRA1` | `4` | Stream ATTITUDE, AHRS2 ke TELEM2 |
| `SR2_EXTRA2` | `4` | Stream VFR_HUD ke TELEM2 |
| `SR2_EXTRA3` | `4` | Stream **RANGEFINDER, DISTANCE_SENSOR**, EKF_STATUS ke TELEM2 ← **wajib TF-Mini** |
| `SR2_POSITION` | `4` | Stream GLOBAL_POSITION_INT, LOCAL_POSITION_NED ke TELEM2 |
| `SR2_RAW_SENS` | `2` | Stream RAW_IMU, SCALED_PRESSURE ke TELEM2 |

---

## 1️⃣ Kamera Depan — Logitech C270 (USB)

### Yang perlu di-cek

- Kamera terdeteksi sebagai USB device
- Frame bisa dibaca (tidak freeze/hitam)
- Resolusi dan FPS sesuai
- Gambar tidak terlalu gelap atau overexposed

### Script test (jalankan di laptop atau Jetson)

```python
# tools/test_front_cam.py
import cv2

cam_index = 0  # ganti jika ada beberapa USB cam; coba 0, 1, 2...

cap = cv2.VideoCapture(cam_index)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

if not cap.isOpened():
    print("ERROR: Kamera C270 tidak terdeteksi di index", cam_index)
    exit(1)

print(f"C270 terbuka: {cap.get(cv2.CAP_PROP_FRAME_WIDTH):.0f}x"
      f"{cap.get(cv2.CAP_PROP_FRAME_HEIGHT):.0f} @ "
      f"{cap.get(cv2.CAP_PROP_FPS):.0f}fps")

while True:
    ok, frame = cap.read()
    if not ok:
        print("Frame read gagal!")
        break
    cv2.putText(frame, "FRONT CAM C270 - OK", (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
    cv2.imshow("Front Camera Test", frame)
    if cv2.waitKey(1) == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
```

```bash
python test_front_cam.py
# Tekan Q untuk keluar
```

### Setting & Kalibrasi C270

| Item | Status | Cara |
|------|--------|------|
| Device index | Perlu cek | Coba index 0, 1, 2 kalau tidak muncul |
| Resolusi | 1280×720 | Di-set di settings.py `FRONT_CAM_SOURCE` |
| White balance | Auto OK | Tidak perlu diubah |
| **Kalibrasi intrinsik** | **Opsional tapi direkomendasikan** | `cv2.calibrateCamera()` dengan chessboard |
| HFOV | 60° (approx) | `FRONT_CAM_HFOV_DEG = 60.0` di settings.py |

> [!TIP]
> Untuk gate detection dengan solvePnP (estimasi jarak ke gate), kalibrasi intrinsik (matrix K + distortion) akan buat hasilnya jauh lebih akurat. Tapi bisa pakai approx HFOV dulu untuk tahap awal.

**Cara kalibrasi intrinsik C270 (opsional, nanti):**
```bash
# Cetak chessboard 9x6 di kertas, ukur kotak (mis. 25mm)
# Ambil 20+ foto dari berbagai sudut
python tools/calibrate_camera.py  # (script perlu dibuat)
# Output: camera_matrix.npy + dist_coeffs.npy
```

---

## 2️⃣ Kamera Bawah — IMX219-160 (CSI)

### Yang perlu di-cek

- **HANYA bisa dicek di Jetson** (GStreamer nvarguscamerasrc tidak ada di laptop)
- nvgetty sudah dinonaktifkan
- Pipeline GStreamer berhasil dibuka
- Frame tidak freeze, tidak blur

### Script test (jalankan di Jetson)

```python
# tools/test_bottom_cam.py  (JETSON ONLY)
import cv2

def gstreamer_pipeline(w=1280, h=720, fps=21, flip=0):
    return (
        f"nvarguscamerasrc ! "
        f"video/x-raw(memory:NVMM), width={w}, height={h}, framerate={fps}/1 ! "
        f"nvvidconv flip-method={flip} ! "
        f"video/x-raw, format=BGRx ! "
        f"videoconvert ! video/x-raw, format=BGR ! "
        f"appsink drop=true max-buffers=1"
    )

cap = cv2.VideoCapture(gstreamer_pipeline(), cv2.CAP_GSTREAMER)

if not cap.isOpened():
    print("ERROR: IMX219 CSI tidak bisa dibuka!")
    print("Cek: nvgetty sudah disabled? Kabel CSI terpasang?")
    exit(1)

print("IMX219 CSI OK - pipeline terbuka")

while True:
    ok, frame = cap.read()
    if not ok:
        print("Frame gagal!")
        break
    cv2.putText(frame, "BOTTOM CAM IMX219 - OK", (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
    cv2.imshow("Bottom Camera Test", frame)
    if cv2.waitKey(1) == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
```

### Troubleshoot IMX219

```bash
# Cek nvgetty sudah disabled:
sudo systemctl status nvgetty
# Kalau masih active → disable dulu:
sudo systemctl disable nvgetty && sudo systemctl stop nvgetty && sudo reboot

# Cek argus daemon berjalan:
sudo systemctl status nvargus-daemon

# Tes pipeline langsung via gst-launch:
gst-launch-1.0 nvarguscamerasrc ! nvvidconv ! videoconvert ! autovideosink
```

### Setting & Kalibrasi IMX219

| Item | Setting | Lokasi |
|------|---------|--------|
| Resolusi | 1280×720 | `CSI_WIDTH`, `CSI_HEIGHT` di settings.py |
| FPS | 21 fps max | `CSI_FPS = 21` (JANGAN dinaikkan) |
| Flip method | 0 | `CSI_FLIP_METHOD` — ubah kalau gambar terbalik |
| **HSV range** | **Perlu kalibrasi** | `HSV_ORANGE`, `HSV_RED`, `HSV_BLACK` di settings.py |

> [!IMPORTANT]
> **HSV color range WAJIB dikalibrasi** di kondisi lapangan nyata (cahaya, warna rumput, dll).  
> Jalankan `tools/color_calibrate.py` sebelum terbang untuk tune HSV threshold.

**Cara tune HSV (pakai trackbar):**
```bash
# Di Jetson, setelah kamera nyala:
python tools/color_calibrate.py  # trackbar H/S/V min-max
# Arahkan ke target (garis oranye / box merah / garis hitam)
# Catat nilai H,S,V yang berhasil → update settings.py
```

---

## 3️⃣ TF-Mini LiDAR Bawah (Rangefinder / Altitude)

### Yang perlu di-cek

- TF-Mini terbaca di Mission Planner (HUD menunjukkan sonar altitude)
- Nilai altitude masuk akal (~jarak ke tanah)
- Parameter Pixhawk sudah di-set dengan benar

### Cara cek di Mission Planner

1. Connect Pixhawk ke laptop via USB
2. Buka **Mission Planner → Flight Data**
3. Di HUD (kepala buatan bola biru): cek **"Sonar"** atau nilai `RANGEFINDER`
4. Angkat/turunkan drone → nilai harus berubah sesuai

### Cara cek via MAVProxy

```bash
mavproxy.py --master=COM3 --baudrate=115200

# Di MAVProxy prompt:
status RANGEFINDER_DISTANCE
# atau:
graph RANGEFINDER_DISTANCE
```

### Cara cek via pymavlink (Python)

```python
# tools/test_rangefinder.py
from pymavlink import mavutil
import time

conn = mavutil.mavlink_connection('COM3', baud=115200)
conn.wait_heartbeat()
print("Connected! Menunggu data rangefinder...")

while True:
    msg = conn.recv_match(type='RANGEFINDER', blocking=True, timeout=2.0)
    if msg is None:
        print("Timeout - tidak ada data RANGEFINDER")
        continue
    print(f"Jarak: {msg.distance:.2f} m  |  Voltage: {msg.voltage:.2f} V")
    time.sleep(0.1)
```

### Parameter Pixhawk TF-Mini (set via Mission Planner Full Param List)

```
RNGFND1_TYPE   = 20      # TF-Mini UART (Benewake Serial)
RNGFND1_MIN_CM = 10      # 10 cm minimum
RNGFND1_MAX_CM = 800     # 800 cm = 8 m maximum
RNGFND1_ORIENT = 25      # 25 = downward
RNGFND1_GNDCLEAR = 10   # tinggi sensor dari tanah saat di-ground (cm)
SERIAL4_PROTOCOL = 9     # Rangefinder protocol di TELEM3 (SERIAL4 port)
SERIAL4_BAUD   = 115     # 115200 bps
```

> [!NOTE]
> TF-Mini terhubung via **UART (serial)** ke port **TELEM3 (SERIAL4)** pada Pixhawk 6C.  
> Gunakan `RNGFND1_TYPE = 20` dan `SERIAL4_PROTOCOL = 9`.

### Kalibrasi TF-Mini

TF-Mini tidak perlu kalibrasi software — akurasi sudah dari pabrik (±5cm).  
Yang perlu dikonfirmasi:
1. Mounting: sensor **benar-benar menghadap ke bawah** (vertikal)
2. `RNGFND1_GNDCLEAR` = jarak dari sensor ke tanah saat landing gear menyentuh tanah

---

## 4️⃣ RPLIDAR A2 (360° LiDAR)

### Yang perlu di-cek

- Device `/dev/ttyUSB0` muncul di Jetson (atau port lain)
- Motor berputar saat diinisialisasi
- Scan data keluar (list titik dengan angle + distance)
- Sektor kiri & kanan memberikan nilai masuk akal

### Script test (jalankan di Jetson)

```python
# tools/test_rplidar.py
import time
from pyrplidar import PyRPlidar

PORT = "/dev/ttyUSB0"  # ganti jika berbeda

lidar = PyRPlidar()
lidar.connect(port=PORT, baudrate=115200, timeout=3)

print("Info RPLIDAR:")
info = lidar.get_info()
print(f"  Model: {info}")
health = lidar.get_health()
print(f"  Health: {health}")

lidar.set_motor_pwm(500)
time.sleep(2)  # tunggu motor spin-up

print("\nMembaca 3 scan...")
scan_gen = lidar.start_scan_express(4)()

for scan_count in range(3):
    scan = []
    for meas in scan_gen:
        scan.append((meas.angle, meas.distance))
        if getattr(meas, 'start_flag', False) and len(scan) > 1:
            break

    # Filter valid readings
    valid = [(a, d) for a, d in scan if d > 0]
    print(f"\nScan #{scan_count+1}: {len(valid)} titik valid dari {len(scan)} total")

    # Cek sektor kiri (~270°) dan kanan (~90°)
    left_pts  = [(a,d) for a,d in valid if 250 <= a <= 290]
    right_pts = [(a,d) for a,d in valid if 70  <= a <= 110]

    if left_pts:
        avg_left = sum(d for _,d in left_pts) / len(left_pts) / 1000.0
        print(f"  Kiri  (270° ±20°): {avg_left:.2f} m  ({len(left_pts)} pts)")
    else:
        print("  Kiri  (270° ±20°): tidak ada return")

    if right_pts:
        avg_right = sum(d for _,d in right_pts) / len(right_pts) / 1000.0
        print(f"  Kanan (90°  ±20°): {avg_right:.2f} m  ({len(right_pts)} pts)")
    else:
        print("  Kanan (90°  ±20°): tidak ada return")

lidar.stop()
lidar.set_motor_pwm(0)
lidar.disconnect()
print("\nRPLIDAR test selesai.")
```

```bash
# Di Jetson:
pip3 install pyrplidar  # kalau belum
python3 test_rplidar.py
```

### Troubleshoot RPLIDAR

```bash
# Cek device terdeteksi:
ls /dev/ttyUSB*
# Kalau tidak muncul → cek kabel USB, coba cabut-pasang

# Cek permission:
sudo chmod 666 /dev/ttyUSB0
# Atau tambah user ke grup dialout (permanen):
sudo usermod -a -G dialout $USER
# Relogin setelah itu

# Kalau ada dua USB device (lidar + GPS receiver etc):
ls -la /dev/ttyUSB*  # lihat mana yang mana
# Atau cek by-id:
ls /dev/serial/by-id/
```

### Verifikasi Orientasi Sudut RPLIDAR

> [!IMPORTANT]
> Ini langkah **kritis** — sebelum terbang, konfirmasi bahwa sudut LEFT/RIGHT di settings.py sesuai mounting fisik.

```python
# Visualisasi sederhana arah scan:
# Taruh objek (tembok/benda) di sebelah KIRI drone
# Jalankan script test, cek apakah return terbanyak ada di sekitar 270°
# Kalau tidak → update LIDAR_LEFT_DEG di settings.py

# Di settings.py:
LIDAR_LEFT_DEG  = 270.0   # sudut kiri (verify mounting!)
LIDAR_RIGHT_DEG = 90.0    # sudut kanan
LIDAR_SECTOR_HALF_DEG = 20.0  # lebar sektor ±20°
```

### Setting RPLIDAR di settings.py

```python
LIDAR_PORT         = "/dev/ttyUSB0"   # USB port di Jetson
LIDAR_BAUD         = 115200           # A2 default
LIDAR_MOTOR_PWM    = 500              # kecepatan motor
LIDAR_MIN_DIST_M   = 0.05             # filter noise < 5cm
LIDAR_LEFT_DEG     = 270.0            # VERIFIKASI di lapangan!
LIDAR_RIGHT_DEG    = 90.0             # VERIFIKASI di lapangan!
LIDAR_SECTOR_HALF_DEG = 20.0
LIDAR_MAX_WALL_M   = 2.0              # abaikan return > 2 m (bukan dinding)
```

---

## 🔗 Urutan Cek yang Disarankan

```
[ ] 1. Laptop ↔ Pixhawk via USB + Mission Planner
        → pastikan connect, lihat parameter, cek pre-arm errors
[ ] 2. Set parameter Pixhawk (SERIAL2, SERIAL4, RNGFND1_*) via Mission Planner
[ ] 3. Cek TF-Mini (rangefinder)
        → di Mission Planner Flight Data: lihat nilai sonar/rangefinder berubah
[ ] 4. Kamera depan C270 (di laptop dulu)
        → jalankan test_front_cam.py, cek gambar
[ ] 5. RPLIDAR A2 (di Jetson)
        → jalankan test_rplidar.py, lihat data sektor kiri-kanan
[ ] 6. Kamera bawah IMX219 (di Jetson, setelah nvgetty disabled)
        → jalankan test_bottom_cam.py
[ ] 7. Kalibrasi HSV warna (lapangan)
        → tools/color_calibrate.py sesuai kondisi cahaya
[ ] 8. Verifikasi sudut RPLIDAR (taruh tembok di kiri, cek angle return)
```

---

## 🛑 Pre-Arm Checklist Pixhawk (Mission Planner)

Kalau ada pesan "Pre-arm: XXX" di Mission Planner, ini yang biasanya perlu difix:

| Error | Solusi |
|-------|--------|
| `Compass not calibrated` | Calibrate → Mandatory Hardware → Compass |
| `Accel not calibrated` | Calibrate → Mandatory Hardware → Accel Calibration |
| `Baro not healthy` | Set `BARO_OPTIONS = 1` |
| `RC not calibrated` | Calibrate → Mandatory Hardware → Radio Calibration |
| `Rangefinder not healthy` | Cek SERIAL4 param, cek kabel TF-Mini |
| `EKF variance` | Tunggu GPS lock, atau reset EKF |
| `GPS: Bad Hdop` | Pindah ke luar, tunggu satelit ≥8 |

---

## 📝 Checklist Kalibrasi Wajib (Mission Planner)

Kalau ini belum pernah dilakukan di drone ini:

1. **Accelerometer** → Initial Setup → Mandatory Hardware → Accel Calibration  
   *(ikuti instruksi: taruh drone di 6 posisi)*

2. **Compass / Magnetometer** → Mandatory Hardware → Compass  
   *(Live Calibration: putar drone ke semua arah)*

3. **Radio/RC** → Mandatory Hardware → Radio Calibration  
   *(gerakkan semua stick sampai bar maks-min)*

4. **ESC Calibration** → Advanced → ESC Calibration  
   *(hanya perlu jika throttle tidak sync)*

5. **Rangefinder** → tidak ada wizard khusus; verifikasi via Flight Data HUD
