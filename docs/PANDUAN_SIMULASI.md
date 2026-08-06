# Panduan Simulasi Lengkap — AeroNusa KRTI 2026

> Dokumen ini menjelaskan cara menjalankan **semua misi secara simulasi** tanpa drone fisik,
> menggunakan dua opsi: **Mission Planner SITL** (Windows/Linux) dan **Gazebo** (Linux).
> Dibaca sekali sebelum sesi test. Bahasa Indonesia.
>
> Sumber: `docs/mission.md`, `docs/CHECKLIST_SEBELUM_LOMBA.md`, `docs/aeronusa-pre-build-research.md`.

---

## Daftar Isi

1. [Prasyarat](#1-prasyarat)
2. [Dua Opsi Simulasi](#2-dua-opsi-simulasi)
3. [Spesifikasi Item Visual Lapangan Asli](#3-spesifikasi-item-visual-lapangan-asli)
4. [Persiapan Item untuk Simulasi Laptop](#4-persiapan-item-untuk-simulasi-laptop)
5. [Konfigurasi settings.py](#5-konfigurasi-settingspy)
6. [OPSI A — Mission Planner SITL](#6-opsi-a--mission-planner-sitl)
7. [OPSI B — Gazebo + ArduCopter SITL (Linux)](#7-opsi-b--gazebo--arducopter-sitl-linux)
8. [Bench Sign-Check (WAJIB sebelum terbang fisik)](#8-bench-sign-check-wajib-sebelum-terbang-fisik)
9. [Menjalankan Setiap Misi](#9-menjalankan-setiap-misi)
10. [Urutan Testing yang Disarankan](#10-urutan-testing-yang-disarankan)
11. [Menjalankan Full Sequence](#11-menjalankan-full-sequence)
12. [Analisis Hasil Log](#12-analisis-hasil-log)
13. [Troubleshooting Umum](#13-troubleshooting-umum)

---

## 1. Prasyarat

### Software (minimal)
- **Mission Planner** dengan fitur Simulation, ATAU Linux + ArduPilot SITL + Gazebo
- **Python 3.10** + virtual environment sudah siap
- **Webcam** minimal 1 (idealnya 2: front cam dan bottom cam terpisah)

### Cek Instalasi

```powershell
# Aktifkan venv
.venv\Scripts\activate           # Windows
source .venv/bin/activate        # Linux/macOS

# Pastikan semua dependensi ada dan test suite lulus
python -m pytest tests -q
# Harapan: 38 tests lulus, no hardware needed
```

---

## 2. Dua Opsi Simulasi

| | **Opsi A: Mission Planner SITL** | **Opsi B: Gazebo + SITL** |
|---|---|---|
| OS | Windows (atau Linux) | **Linux only** (atau WSL2) |
| Fisika | Tidak ada — FC saja | Physic engine penuh (Gazebo) |
| Sensor sim | FC virtual saja | IMU, GPS, kamera virtual di Gazebo |
| Webcam fisik | **Diperlukan** untuk vision mission | Opsional — kamera bisa dari Gazebo |
| Kompleksitas setup | Rendah | Tinggi |
| Cocok untuk | Dev cepat, test logika Python | Test end-to-end dengan lingkungan 3D |

**Rekomendasi:** mulai dengan **Opsi A** (Mission Planner SITL + webcam fisik). Lanjut ke **Opsi B** hanya jika perlu simulasi sensor kamera tanpa webcam fisik.

---

## 3. Spesifikasi Item Visual Lapangan Asli

> Data dari `docs/mission.md` § Field Objects — wajib diketahui untuk buat mock-up simulasi
> yang representatif.

| Objek | Ukuran | Warna | Catatan |
|---|---|---|---|
| **Gate (bukaan interior)** | 1500 × 1500 mm | **Orange RGB(233,146,17)** Benner | Bukan orange sembarang — ini warna benner spesifik |
| **Waypoint (WP1–WP4)** | 2000 × 2000 mm base | Orange Benner | Dua marker ArUco: **500×500 mm** (jauh) + **100×100 mm** (dekat) |
| **Red Box / Drop Target** | **620 × 415 × 145 mm** | Merah — Yanaplast crate | Kotak plastik nyata, bukan kertas |
| **Final Landing Pad** | **5000 × 5000 mm** | **Merah (255,0,0) atau Biru (0,0,255)** | Sangat besar — mudah terdeteksi |
| **Garis Line-Follow** | Segmen **~450 × 2000 mm** tiap potongan | Hitam **(0,0,0)** Benner | Benner hitam, putus-putus, bukan lakban |
| **Koridor Double** | 1000 mm panjang, dinding 1700 mm tinggi | — | Drone masuk hanya sepersekian detik |
| **Koridor Triple** | 2000 mm panjang (3 gate, 1m antar gate) | — | Koridor terpanjang dan tersempit |

> **Implikasi warna orange:** RGB(233,146,17) = HSV sekitar **H=38, S=230, V=233**.
> Range HSV default `HSV_ORANGE = ((10,90,80),(25,255,255))` perlu diverifikasi dan dikalibrasi
> ulang menggunakan `tools/color_calibrate.py` dengan sample benner asli di lapangan.

---

## 4. Persiapan Item untuk Simulasi Laptop

Untuk **Opsi A** (webcam fisik), siapkan pengganti item lapangan:

### Item 1 — ArUco Marker id=0 (untuk `align_marker`)

```powershell
python tools\aruco_test.py --make 0 marker0.png
```

Print atau tampilkan `marker0.png` di layar kedua → arahkan webcam dari atas.

> Di lapangan: WP punya marker **besar (500mm)** dan **kecil (100mm)** — code harus
> handle keduanya. Saat simulasi cukup print ukuran sedang.

### Item 2 — Mock Gate Orange (untuk `gate_approach`)

Buat bingkai dari **kertas/karton orange cerah** (coba cocokkan ke orange benner).

> Warna target: RGB(233,146,17) → di toko: kertas manila/HVS orange, bukan orange gelap.
> Jika tidak pas, kalibrasi `HSV_ORANGE` dengan `color_calibrate.py`.

Letakkan tegak di depan webcam (front cam, posisi horizontal).

### Item 3 — Mock Garis Hitam (untuk `line_follow`)

**Lakban hitam / electrical tape** di atas **kertas putih** besar.
Pola putus-putus: potongan ~10 cm, jarak antar potongan ~3 cm.

> Di lapangan: benner hitam 450×2000 mm per segmen.
> **WAJIB alas putih** — jangan di meja gelap, rumput, atau alas berwarna.

> **Peringatan lapangan:** di luar ruangan, bayangan pohon/gedung bisa false-positive
> karena juga punya HSV Value rendah. Kalibrasi `HSV_BLACK` V_max lebih ketat di lapangan.

### Item 4 — Mock Red Box (untuk `payload_drop`)

Kertas atau karton **MERAH solid** minimal A4. Warna murni merah (bukan orange, bukan pink).

> Di lapangan: Yanaplast crate 620×415×145 mm — lebih tinggi dari lantai,
> kontras lebih jelas dari atas.

### Item 5 — Mock Landing Pad (untuk `precision_land`)

Kertas **MERAH (255,0,0) atau BIRU (0,0,255) solid** sesuai nilai `LANDING_PAD_COLOR`.

> Di lapangan padnya 5×5 meter — sangat mudah terdeteksi. Di simulasi A4 sudah cukup.

---

## 5. Konfigurasi `settings.py`

Pastikan nilai-nilai ini sesuai sebelum simulasi:

```python
# --- Kamera laptop (WAJIB untuk simulasi tanpa Gazebo) ---
BOTTOM_CAM_CSI      = False   # WAJIB False di laptop (True hanya di Jetson)
BOTTOM_CAM_SOURCE   = 0       # index webcam bawah (ganti ke 1 jika ada 2 webcam)
FRONT_CAM_SOURCE    = 0       # index webcam depan
ALIGN_DEBUG_PREVIEW = True    # tampilkan jendela CV2 live saat test

# --- Altitude simulasi ---
TARGET_ALTITUDE_M   = 1.2     # ketinggian terbang (meter), sesuaikan aturan KRTI

# --- Takeoff otomatis (untuk SITL) ---
ALIGN_DO_TAKEOFF    = True    # True untuk SITL; False untuk flight fisik (pilot takeoff)

# --- Landing pad ---
LANDING_PAD_COLOR   = "red"   # "red" atau "blue" sesuai yang disiapkan

# --- Kalibrasi warna HSV (tune sesuai kondisi cahaya dan bahan) ---
HSV_ORANGE = [((10, 90, 80), (25, 255, 255))]   # target: benner orange RGB(233,146,17)
HSV_BLACK  = [((0, 0, 0), (179, 255, 60))]       # garis hitam putus-putus
HSV_RED    = [((0, 120, 80), (10, 255, 255)),
              ((170, 120, 80), (179, 255, 255))] # red box + landing pad merah
HSV_BLUE   = [((100, 120, 60), (130, 255, 255))] # landing pad biru
```

> **Kalibrasi warna:** jalankan `python tools\color_calibrate.py` dengan sample warna
> yang akan digunakan (atau benner asli saat di lapangan).

---

## 6. OPSI A — Mission Planner SITL

### 6.1 Menyalakan SITL

1. Buka **Mission Planner**
2. Tab **Simulation** → pilih **ArduCopter** → klik **Start**
3. Tunggu di panel **Messages**:
   ```
   ArduPilot Ready
   EKF3 IMU0 is using GPS
   EKF3 IMU0 origin set
   EKF3 IMU0 is using GPS   ← pastikan ada "is using GPS"
   ```
4. HUD menampilkan GPS Fix (bukan "No GPS")

> **JANGAN** lakukan Radio Calibration saat SITL aktif.
> Ini merusak `RC1_TRIM` → arm gagal dengan pesan "RC1 is not neutral".

### 6.2 Cek Parameter (sekali saja, setelah fresh SITL)

**Config → Full Parameter List**, verifikasi:

| Parameter | Nilai benar | Keterangan |
|---|---|---|
| `RC1_TRIM` | **1500** | Trim Roll netral |
| `RC2_TRIM` | **1500** | Trim Pitch netral |
| `ARMING_CHECK` | **1** | Jangan di-set 0 |
| `SIM_GPS_DISABLE` | **0** | GPS harus aktif |
| `FS_GCS_ENABLE` | **2** | ELS: LAND jika GCS lost |
| `FS_GCS_TIMEOUT` | **15** | ELS timeout = 15 detik (cocok dengan `ELS_WATCHDOG_TIMEOUT_S`) |

Jika `RC1_TRIM` atau `RC2_TRIM` bukan 1500 → **set ke 1500 dan klik Write Params**.

### 6.3 Connection String

```powershell
# Mission Planner SITL default (forward via UDP):
--connect udp:127.0.0.1:14550

# Atau sim_vehicle.py di Linux (TCP default):
--connect tcp:127.0.0.1:5760
```

---

## 7. OPSI B — Gazebo + ArduCopter SITL (Linux)

> Gazebo memberikan simulasi fisika penuh: gravitasi, angin, collision detection.
> Kamera virtual di Gazebo bisa digunakan sebagai pengganti webcam fisik.
> **Hanya bisa di Linux** (native atau WSL2 dengan GPU pass-through).

### 7.1 Setup Gazebo + ArduPilot Plugin

```bash
# 1. Install Gazebo Harmonic (Ubuntu 22.04+)
sudo apt-get install gz-harmonic

# 2. Install ArduPilot Gazebo plugin
sudo apt-get install libgz-sim8-dev rapidjson-dev
git clone https://github.com/ArduPilot/ardupilot_gazebo.git
cd ardupilot_gazebo
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
make -j4
echo 'export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH' >> ~/.bashrc
echo 'export GZ_SIM_RESOURCE_PATH=$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:$GZ_SIM_RESOURCE_PATH' >> ~/.bashrc
source ~/.bashrc

# 3. Install ArduPilot SITL (jika belum)
git clone https://github.com/ArduPilot/ardupilot.git
cd ardupilot && git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
source ~/.profile
```

### 7.2 Menjalankan Simulasi Gazebo

Buka **3 terminal terpisah**:

**Terminal 1 — Gazebo world:**
```bash
gz sim -v4 -r iris_runway.sdf
# Atau world custom:
gz sim -v4 -r ~/ardupilot_gazebo/worlds/iris_arducopter_runway.sdf
```

**Terminal 2 — ArduCopter SITL terhubung ke Gazebo:**
```bash
cd ~/ardupilot
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON \
  --console --map \
  --out=udp:127.0.0.1:14550   # forward ke Python
```

**Terminal 3 — Python mission:**
```bash
cd ~/path/to/drone
source .venv/bin/activate
python main.py --mode test --mission altitude_hold --connect udp:127.0.0.1:14550
```

### 7.3 Kamera Virtual di Gazebo (pengganti webcam fisik)

Gazebo bisa menyediakan feed kamera virtual melalui topic. Untuk menggunakannya
di misi vision, perlu bridge dari Gazebo camera topic ke `cv2.VideoCapture`.

**Cara paling mudah — GStreamer bridge:**
```bash
# Di Gazebo, tambahkan sensor kamera ke model iris_arducopter.sdf
# Lalu stream via UDP ke Python dengan GStreamer:
gz topic -e -t /world/default/model/iris/link/base_link/sensor/camera/image \
  | ffmpeg -i pipe:0 -f v4l2 /dev/video10
# Kemudian di settings.py: BOTTOM_CAM_SOURCE = 10
```

> **Atau tetap gunakan webcam fisik** dengan Gazebo — koneksi FC via UDP sama saja,
> hanya fisika drone yang disimulasikan Gazebo. Webcam fisik tetap bisa dipakai untuk
> vision mission seperti Opsi A.

### 7.4 World Custom dengan Objek KRTI

Untuk simulasi yang lebih realistis, buat world Gazebo dengan:
- Model gate orange (frame aluminum 1500×1500mm)
- Model red box (Yanaplast crate 620×415×145mm)
- Texture garis hitam di lantai
- Landing pad merah/biru 5×5 meter

> Pembuatan world custom Gazebo di luar scope dokumen ini.
> Untuk saat ini, gunakan world bawaan (`iris_runway.sdf`) untuk test logika flight
> dan sambungkan webcam fisik untuk test vision.

---

## 8. Bench Sign-Check (WAJIB sebelum terbang fisik)

> Dari `docs/CHECKLIST_SEBELUM_LOMBA.md` §3. Lakukan dengan **propeller OFF**.
> Pegang drone, jalankan misi, konfirmasi arah gerak sudah benar.
> Jika terbalik → flip flag yang sesuai di `settings.py`.

| Misi | Yang diamati | Flag jika terbalik |
|---|---|---|
| `align_marker`, `payload_drop`, `precision_land` | marker kanan → drone gerak kanan; marker depan → drone maju | `ALIGN_INVERT_LATERAL`, `ALIGN_INVERT_FORWARD` |
| `gate_approach` | gate kanan di frame → strafe kanan; gate rendah → turun | `GATE_INVERT_LATERAL`, `GATE_INVERT_VERTICAL` |
| `line_follow` | garis kanan → gerak kanan; garis miring kanan → yaw kanan | `LINE_INVERT_LATERAL`, `LINE_INVERT_YAW` |
| `corridor_center` | dekat dinding kiri → gerak kanan | `CORRIDOR_INVERT_LATERAL` |

Semua flag ada di `aeronusa/settings.py`.

---

## 9. Menjalankan Setiap Misi

Aktifkan venv dulu, lalu jalankan dari folder `drone/`:

```powershell
.venv\Scripts\activate    # Windows
```

---

### 9.1 `altitude_hold` — Smoke test (tidak butuh kamera)

```powershell
python main.py --mode test --mission altitude_hold --connect udp:127.0.0.1:14550
```

**Yang terjadi:**
connect → arm → takeoff ke `TARGET_ALTITUDE_M` → hold altitude dengan PID `HOLD_SECONDS` detik → land

**Output sukses:**
```
heartbeat ok (sys=1 comp=0)
GUIDED + arm + takeoff to 1.20 m
holding altitude for 15 s
hold complete; landing
mission finished
```

---

### 9.2 `align_marker` — Centering ke ArUco marker

**Butuh:** webcam bottom + Marker id=0 (Item 1)

```powershell
python main.py --mode test --mission align_marker --connect udp:127.0.0.1:14550
```

**Yang terjadi:**
buka kamera (background thread, tunggu "camera ready") → arm → takeoff →
deteksi marker ArUco id=0 → koreksi lateral+forward → centered `ALIGN_SETTLE_FRAMES` frame berturut → selesai

**Tips setup:**
- Webcam di atas meja menghadap ke bawah
- Marker di bawah webcam (kontras tinggi, pencahayaan merata)
- Jendela CV2 terbuka — cek ada overlay hijau di marker

> **Di lapangan:** WP punya marker **besar (500mm)** untuk deteksi dari jauh
> dan **kecil (100mm)** untuk presisi saat dekat. Kode di `vision/aruco.py`
> harus handle keduanya.

---

### 9.3 `gate_approach` — Dekati dan lewati gate

**Butuh:** webcam front + mock bingkai orange (Item 2)

```powershell
python main.py --mode test --mission gate_approach --connect udp:127.0.0.1:14550
```

**Yang terjadi:**
buka kamera front → arm → takeoff →
deteksi blob orange (mulut gate) →
strafe lateral + koreksi vertikal ke center →
saat gate mengisi ≥35% frame atau jarak ≤1.5m (solvePnP) → "pass through" maju lurus `GATE_PASS_SECONDS` detik

**Tips setup:**
- Webcam horizontal menghadap depan
- Bingkai orange ~50–100 cm dari webcam
- Jika tidak terdeteksi: kalibrasi `HSV_ORANGE` dengan `color_calibrate.py`

> **Di lapangan:** drone perlu approach dari jauh, align ke mulut 1500×1500mm,
> lalu masuk koridor. Single Gate (tidak ada dinding) ditangani kamera saja.
> Double dan Triple Gate dilanjutkan oleh RPLIDAR untuk centering di dalam koridor.

---

### 9.4 `corridor_center` — Centering di dalam koridor (RPLIDAR)

**SKIP di simulasi laptop** — butuh hardware RPLIDAR A2 fisik pada port `/dev/ttyUSB0`.

> Di Gazebo bisa disimulasikan dengan sensor lidar virtual, tapi perlu konfigurasi
> world dan plugin tambahan (di luar scope saat ini).

---

### 9.5 `payload_drop` — Drop muatan ke Red Box

**Butuh:** webcam bottom + mock red box merah (Item 4)

```powershell
python main.py --mode test --mission payload_drop --connect udp:127.0.0.1:14550
```

**Yang terjadi:**
buka kamera bottom → arm → takeoff →
servo latch ditutup dulu →
deteksi blob merah → koreksi lateral+forward → centered `ALIGN_SETTLE_FRAMES` frame →
servo terbuka (drop) → hold `DROP_SETTLE_HOLD_S` detik → selesai

> Di simulasi, servo command (`MAV_CMD_DO_SET_SERVO`) tetap dikirim ke SITL.
> Cek log CSV: kolom `phase = "drop"` harus muncul untuk konfirmasi.

> **Di lapangan:** Red Box nyata adalah Yanaplast crate 620×415×145 mm.
> Payload (first-aid kit ≥100g) harus jatuh di dalam box untuk dapat poin penuh (25 pts).
> Misi 2 total 40 pts — misi dengan nilai tertinggi!

---

### 9.6 `line_follow` — Ikut garis hitam putus-putus

**Butuh:** webcam bottom + mock garis hitam di kertas putih (Item 3)

```powershell
python main.py --mode test --mission line_follow --connect udp:127.0.0.1:14550
```

**Yang terjadi:**
buka kamera bottom → arm → takeoff →
deteksi garis hitam → strafe lateral (center ke garis), yaw (align arah garis), maju pelan →
berhenti jika: garis hilang `LINE_LOST_FRAMES` frame berturut / marker akhir terdeteksi / timeout

**Tips setup:**
- Garis orientasi vertikal di frame (menjauh dari kamera)
- **WAJIB alas putih** — lakban hitam di kertas putih A3+

> **Di lapangan:** garis benner hitam segmen ~450×2000mm.
> Di lapangan rumput, bayangan bisa false-positive → kalibrasi `HSV_BLACK` lebih ketat.

---

### 9.7 `precision_land` — Landing presisi ke pad

**Butuh:** webcam bottom + mock landing pad merah/biru (Item 5)

```powershell
python main.py --mode test --mission precision_land --connect udp:127.0.0.1:14550
```

**Yang terjadi:**
buka kamera bottom → arm → takeoff →
deteksi pad warna solid → koreksi lateral+forward →
turun `LAND_DESCENT_MS` **hanya saat centered** →
altitude ≤ `LAND_FINAL_ALT_M` (0.4m) → serahkan ke FC LAND mode → touchdown + disarm

> Jika TF-Mini rangefinder terhubung, altitude lebih akurat (`vehicle.get_rangefinder()`).
> Di SITL tanpa TF-Mini, fallback ke `GLOBAL_POSITION_INT.relative_alt`.

> **Di lapangan:** Landing Pad 5000×5000 mm — sangat besar dan mudah terdeteksi.
> Kalibrasi warna merah/biru sesuai kondisi cahaya hari itu.

---

## 10. Urutan Testing yang Disarankan

Ikuti urutan ini setiap sesi — dari sederhana ke kompleks:

```
[ ] 1. altitude_hold      → koneksi + arm + PID altitude OK?
[ ] 2. align_marker       → bottom cam + ArUco detection OK?
[ ] 3. payload_drop       → deteksi merah + servo command OK?
[ ] 4. precision_land     → descend on pad + altitude OK?
[ ] 5. gate_approach      → front cam + deteksi orange + pass-through OK?
[ ] 6. line_follow        → line detection + yaw correction OK?
[ ] 7. mission_regional   → Misi 2-3 chained (tanpa corridor jika tidak ada LIDAR)
[ ] 8. mission_final      → Full Misi 2-5 chained
```

---

## 11. Menjalankan Full Sequence

### Misi 2–3 (Regional — deadline Aug 2026)

```powershell
python main.py --mode test --mission mission_regional --connect udp:127.0.0.1:14550
```

Stage otomatis berurutan:
1. `gate_approach` — Double gate
2. `corridor_center` — 3.0 detik (timeout jika tidak ada LIDAR, lanjut ke stage berikut)
3. `payload_drop`
4. `gate_approach` — Triple gate
5. `corridor_center` — 6.0 detik

> **Fokus regional:** Misi 1–3 = 70 poin dari 100. Investasikan waktu di sini dulu.
> Line-follow (Misi 4) dan precision landing (Misi 5) hanya di Final (Oktober 2026).

### Misi 2–5 (Final — Full Run)

```powershell
python main.py --mode test --mission mission_final --connect udp:127.0.0.1:14550
```

Stage otomatis berurutan:
1. `gate_approach` — Double gate
2. `corridor_center` — 3.0 detik
3. `payload_drop`
4. `gate_approach` — Triple gate
5. `corridor_center` — 6.0 detik
6. `line_follow`
7. `gate_approach` — Single gate (tanpa koridor, kamera saja)
8. `precision_land` ← terminal, lands itself

### Resume dari stage tertentu (retry)

Setiap stage bisa dijalankan mandiri — penting karena di kompetisi retry dimulai dari WP tertentu:

```powershell
# Retry dari Misi 2 (WP1):
python main.py --mode test --mission gate_approach --connect udp:127.0.0.1:14550

# Retry dari Misi 3 (WP2) — setelah drop:
python main.py --mode test --mission gate_approach --connect udp:127.0.0.1:14550

# Retry Misi 4 — restart dari WP2 (bukan WP3, per aturan!):
python main.py --mode test --mission line_follow --connect udp:127.0.0.1:14550

# Retry Misi 5:
python main.py --mode test --mission precision_land --connect udp:127.0.0.1:14550
```

> **Catatan retry dari rulebook:** gagal di Misi 4 (line-follow) → restart di **WP2**,
> bukan WP3. Lihat `docs/mission.md` §3 untuk retry points lengkap.

---

## 12. Analisis Hasil Log

Setiap misi menyimpan log CSV otomatis di `logs/`:

```powershell
python tools\plot_debug.py           # plot log terbaru
python tools\plot_debug.py logs\<file>.csv  # log spesifik
```

### Yang perlu dilihat per misi:

| Misi | Kolom kunci | Tanda bagus |
|---|---|---|
| `altitude_hold` | `error`, `vz_cmd` | `error` mendekati 0 dan stabil |
| `align_marker` | `ex`, `ey`, `settled` | `settled` naik terus, `ex/ey` → 0 |
| `gate_approach` | `area_frac`, `dist_m`, `phase` | `phase` berubah `approach → pass` |
| `line_follow` | `found`, `offset_x`, `angle` | `found=1` konsisten, `offset_x` → 0 |
| `payload_drop` | `settled`, `phase` | `phase = "drop"` muncul |
| `precision_land` | `alt`, `vz_cmd`, `phase` | `vz_cmd > 0` hanya saat `phase = "descend"` |
| `mission_final` | `stage` + semua kolom | Stage berpindah urut |

### Diagnosis PID dari log:

- **`error` / `ex` / `ey` osilasi** = `kp` terlalu besar → turunkan, atau tambah `kd`
- **`*_cmd` terus mentok di batas** (`MAX_VELOCITY_MS`) = gain terlalu besar atau limit terlalu ketat
- **`settled` naik-reset berulang** = jitter di pinggir toleransi → longgarkan `ALIGN_TOLERANCE`
- **`found = 0` sering** = deteksi dropout → kalibrasi ulang HSV / periksa pencahayaan

---

## 13. Troubleshooting Umum

| Error / Gejala | Penyebab | Solusi |
|---|---|---|
| `arming timed out` | Pre-arm check gagal | Cek RC1_TRIM = 1500, RC2_TRIM = 1500 di Mission Planner |
| `Arm: RC1 is not neutral` | RC1_TRIM bukan 1500 (akibat Radio Calibration salah) | Set RC1_TRIM = 1500 → Write Params |
| `ELS TRIGGERED: heartbeat lost` | SITL mati atau UDP putus saat arm polling | Pastikan SITL masih running; reconnect |
| "camera ready" tidak muncul | Webcam tidak terdeteksi | Ganti `BOTTOM_CAM_SOURCE = 1`, cek Device Manager |
| Gate tidak terdeteksi | Warna tidak match HSV orange | Jalankan `python tools\color_calibrate.py` |
| Garis hitam tidak terdeteksi | Kontras rendah | Gunakan kertas putih sebagai alas, pastikan cahaya cukup |
| Garis hitam false positive | Alas gelap / bayangan / rumput | Alas putih wajib; kalibrasi `HSV_BLACK` V_max lebih rendah |
| `port must be 0-65535` | Salah format connection string | Gunakan `udp:127.0.0.1:14550` bukan `tcp:...115200` |
| `unknown mission 'line-follow'` | Pakai strip (-) bukan underscore | Gunakan: `line_follow` |
| `No module named 'pymavlink'` | venv belum aktif | Jalankan `.venv\Scripts\activate` dulu |
| Gazebo: `SDF file not found` | Path world salah | Cek `GZ_SIM_RESOURCE_PATH` dan nama file `.sdf` |
| Gazebo: SITL tidak terhubung ke Gazebo | Plugin belum di-build atau path salah | Cek `GZ_SIM_SYSTEM_PLUGIN_PATH`, rebuild plugin |
