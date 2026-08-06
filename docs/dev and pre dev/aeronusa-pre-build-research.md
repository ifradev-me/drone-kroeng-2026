# AeroNusa (KRTI VTOL) — Temuan, Setup Tools & Catatan Penting

**Tim KROENG · Universitas Syiah Kuala · KRTI 2026 Divisi VTOL**
Dokumen pegangan: hasil audit ulang stack terhadap dokumentasi & forum terkini (Juni 2026). Menggantikan draft sebelumnya.

**Stack:** Quadcopter (VTOL = vertical take-off & landing) · Flight controller **Pixhawk 2.4.8** · Companion **Jetson Nano** · CV autonomy (ArUco, gate, line-follow, precision landing) · dikembangkan **sim + hardware**.

---

## 1. Ringkasan keputusan (quick reference)

| Keputusan | Pilihan | Kenapa (singkat) |
|---|---|---|
| Firmware FC | **ArduPilot (ArduCopter)** — bukan PX4 | PX4 di board ini mentok v1.13.4 (v1.14+ rusakin IMU MPU6000); ArduPilot masih dirawat + punya Custom Build Server buat muat fitur di flash 1MB |
| Library companion | **pymavlink** (GUIDED mode) | DroneKit sudah mati; MAVSDK Offboard khusus PX4. Velocity control ke ArduPilot lewat `SET_POSITION_TARGET_LOCAL_NED` |
| ROS | **Tidak dipakai** — plain Python | Kode lidar lama hilang (fresh start); task = corridor-centering, bukan SLAM; repo referensi buktikan no-ROS jalan di hardware identik; debug pakai log-ke-file + plotter |
| Simulasi | **ArduCopter SITL** | Develop seluruh logika misi sebelum terbang; repo referensi pakai pola sim `test` mode yang sama |
| Lidar driver | **pyrplidar / Slamtec SDK** | Baca RPLIDAR A2 langsung di Python tanpa ROS |
| OS Jetson | **JetPack 4.6.6** (terkunci) | Versi terakhir Nano; Ubuntu 18.04 / OpenCV 4.1.1 |
| Cooling Jetson | **Fan + heatsink WAJIB** | Throttle parah di ambient panas (iklim Aceh) — mission-critical |

---

## 2. Status hardware — baca dulu

**Jetson Nano** sudah End-of-Life (JetPack 4 EOL November 2024). Terkunci di **JetPack 4.6.6 / Ubuntu 18.04 / OpenCV 4.1.1**, RAM 4GB jadi ceiling, throttle thermal di ambient panas. Sudah commit lewat proposal → rencananya: cooling aktif + software seramping mungkin (ini salah satu alasan kuat buang ROS).

**Pixhawk 2.4.8** = clone Pixhawk 1 (STM32F427), umumnya **1MB flash (FMUv2)**, **tanpa magnetometer onboard** (M8N kalian bawa compass — aman). Hati-hati: power module clone sering salah scaling → baca baterai meleset ±30%; sebagian board substitusi barometer (MS5607 vs MS5611) → set `BARO_OPTIONS`, dan IMU kadang disubstitusi → cek pre-arm.

---

## 3. Spek rintangan (gate) & implikasi sensor

Dari rulebook:
- **Bukaan interior gate: 1500 × 1500 mm** (lubang yang dilewati drone)
- Frame eksterior 2000(t) × 1900(l); kaki gate 500; wall gate 1700
- **Wall koridor: Single = 0 · Double = 1000 mm · Triple = 2000 mm**

**Kenapa angka koridor menentukan pembagian sensor:**
- **Single gate (koridor 0)** = cuma frame tipis, tanpa dinding → lidar 360° kesulitan (return sparse). → **Kamera depan** yang nangani. ✓
- **Double (1000) & Triple (2000)** = ada **dinding koridor solid** kiri-kanan → lidar lihat dua dinding paralel = return padat, reliable. Ini sweet-spot corridor-centering lidar. → **RPLIDAR A2** yang nangani. ✓

Pembagian sensor di proposal **sudah benar** dan nyambung ke fisik rintangan — bukan asal nempel.

**Feasibility (cek angka):** bukaan 1500mm vs footprint drone ~700–900mm → margin ~300–400mm/sisi. Akurasi RPLIDAR A2 (level cm) kelewat cukup buat ngukur jarak dinding ~750mm. Catatan: koridor Double cuma **1000mm panjang** → drone di dalamnya cuma sepersekian detik, jadi **harus sudah center pas MASUK** (tugas kamera: approach + align), lidar tinggal jaga jangan drift. Kamera & lidar = **estafet**, bukan tabrakan.

---

## 4. Arsitektur software (tervalidasi)

**Kontrol:** ArduCopter mode **GUIDED** ← pymavlink kirim `SET_POSITION_TARGET_LOCAL_NED` (velocity setpoint) **≥10Hz** dari hasil CV/lidar. Drop First Aid Kit (servo MG90S) = `MAV_CMD_DO_SET_SERVO`.

**Pembagian sensor → sumbu kontrol:**
| Sensor | Tugas | Output |
|---|---|---|
| Kamera depan (C270) | Deteksi & align ke mulut gate (Single/Double/Triple), approach | koreksi heading/lateral saat approach |
| RPLIDAR A2 (sektor kiri & kanan) | Lateral centering di dalam koridor Double/Triple | koreksi roll/y (samakan jarak dinding kiri=kanan) |
| Kamera bawah (IMX219) | ArUco (WP1/WP4), Box Merah (drop), garis (line-follow), Landing Pad | koreksi posisi per tahap |
| TF-Mini | Altitude hold (~1m) | koreksi z |

**Loop:** baca sensor → hitung error → PID → velocity setpoint → pymavlink. Plain Python, satu proses, tanpa ROS.

**Debug (pengganti rosbag/RViz):** log data PID & sensor ke file tiap terbang, lalu plot offline (pola dari repo referensi). Ini yang ngirit crash pas tuning — rekam sekali, analisa berkali-kali tanpa terbang ulang.

---

## 5. Repo referensi — `sieuwe1/Autonomous-Ai-drone-scripts`

**Mengkonfirmasi stack kita:** ArduCopter + Jetson Nano + Pixhawk + Python + GUIDED + SITL-first, **tanpa ROS**, dan person-following-nya sudah teruji real flight. Bukti kerja di hardware identik.

**Yang DIAMBIL:** struktur main loop · koneksi GUIDED + pymavlink · PID controller · **logging-ke-file + plotter** (= pengganti rosbag) · mode `test` buat SITL · pola konversi model ke TensorRT (kalau pakai AI).

**Yang JANGAN dicopy mentah — beda sensor:**
- Repo pakai **TF Luna** = lidar **titik tunggal** (1 jarak ke depan, buat jaga jarak ke orang).
- Kalian pakai **RPLIDAR A2** = **360° scan** (buat ambil sektor kiri+kanan → centering koridor).
- → Kode baca lidar repo **tidak transfer**. Bagian baca RPLIDAR + ekstrak jarak dinding kiri-kanan **ditulis fresh** (pyrplidar/Slamtec).
- → Mapping sumbu beda: repo = yaw(kamera) + roll(jarak ke orang) buat *ngintilin* target. Kalian = kamera approach/align ke gate + lidar lateral-centering di koridor. Pola PID+GUIDED sama, assignment sensor→sumbu beda.

**Flag IP/lisensi:** bagian End-2-End AI pilot sekarang milik MRR Drones (tooling rahasia, cuma model dirilis). Yang jadi template = **scaffold person-following (kamera+lidar+PID+GUIDED)**, bukan AI nav-nya. **Cek lisensi repo dulu** sebelum nyalin code — tidak terlihat file LICENSE eksplisit, hanya disclaimer. Aman dipelajari sebagai pola; untuk dipakai langsung, pastikan lisensinya.

---

## 6. Setup tools per environment

### Environment 1 — Laptop: Dev + Simulasi (Ubuntu 22.04/20.04)

```bash
# ArduPilot SITL
git clone https://github.com/ArduPilot/ardupilot.git
cd ardupilot && git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
sim_vehicle.py -v ArduCopter --console --map        # quad SITL

# GCS: Mission Planner (Windows) / QGroundControl AppImage (Linux)

# Python: dev CV + comms (library sama dengan Jetson)
python3 -m venv ~/aeronusa-cv && source ~/aeronusa-cv/bin/activate
pip install pymavlink "opencv-contrib-python==4.6.0.66" numpy
```
> Pin OpenCV `4.6.0.66` biar API ArUco match Jetson (lihat catatan #2).

### Environment 2 — Jetson Nano (companion, di drone)

```bash
# Flash JetPack 4.6.6 (R32.7.6) via SD image

# 1. Bebaskan UART buat MAVLink
sudo systemctl disable nvgetty && sudo systemctl stop nvgetty && sudo reboot

# 2. Swap sebelum build OpenCV
sudo fallocate -l 4G /swapfile && sudo chmod 600 /swapfile
sudo mkswap /swapfile && sudo swapon /swapfile

# 3. Comms + lidar (TANPA ROS)
pip3 install pymavlink pyserial numpy pyrplidar

# 4. OpenCV: rebuild 4.5/4.6 + CUDA + contrib (pin versi biar API ArUco match)
#    pakai script jadi (mis. mdegans/nano_build_opencv). Build 2-4 jam — makanya swap dulu.
```

**Kamera IMX219 (CSI) — pipeline dengan mitigasi (lihat catatan #4):**
```python
def gstreamer_pipeline(w=1280, h=720, fps=21):
    return (f"nvarguscamerasrc ! video/x-raw(memory:NVMM), width={w}, height={h}, "
            f"framerate={fps}/1 ! nvvidconv ! video/x-raw, format=BGRx ! "
            f"videoconvert ! video/x-raw, format=BGR ! appsink drop=true max-buffers=1")
cap = cv2.VideoCapture(gstreamer_pipeline(), cv2.CAP_GSTREAMER)
```
Kamera C270 (USB): `cv2.VideoCapture(0)`, adem.

### Environment 3 — Ground Control Station (laptop saat terbang)

- **Mission Planner** (ArduPilot) — kalibrasi, param, upload mission, monitor, flash firmware.
- **MAVProxy** (opsional) — CLI, enak buat SITL & debug MAVLink mentah.
- **Telemetry radio** (SiK/3DR) plug-and-play.

---

## 7. Catatan penting / gotchas (lengkap)

1. **Jetson Nano EOL** — terkunci JetPack 4.6.6 / Ubuntu 18.04 / OpenCV 4.1.1 / RAM 4GB. Semua versi software ngikut ini.
2. **ArUco API beda versi** — mulai OpenCV 4.7 modul aruco pindah ke `objdetect`, API lama (`Dictionary_get`+`detectMarkers`) deprecated → class `ArucoDetector`. Jetson (4.1.1) = API lama. **Pin versi laptop ke 4.6.0.66** biar code-nya sama.
3. **nvgetty** — pin UART Nano default dipakai serial console; harus `disable` + reboot biar bisa MAVLink ke Pixhawk.
4. **Kamera CSI** — wajib lewat GStreamer `nvarguscamerasrc`, BUKAN `VideoCapture(0)`. Plus thermal/memory (lihat §8).
5. **Firmware ceiling** — PX4 mentok v1.13.4 di Pixhawk 2.4.8 (v1.14+ buang driver MPU6000 → board hang). **Pakai ArduPilot**, variant firmware "Pixhawk1".
6. **Board clone** — substitusi baro/IMU (`BARO_OPTIONS`, cek pre-arm), power module salah scaling (±30% baca baterai).
7. **DroneKit mati** → pymavlink. **MAVSDK Offboard PX4-only** → buat ArduPilot pakai GUIDED via pymavlink.
8. **ROS Melodic** = Python 2.7 + EOL → tidak dipakai. (Kalau wajib ROS: ROS 2 Foxy via Docker, bukan Melodic.)
9. **Repo referensi** — beda sensor (TF Luna vs RPLIDAR A2); jangan copy bagian lidar mentah; cek lisensi.

---

## 8. Kamera: thermal & memory (isu mission-critical)

Bukan masalah kameranya, tapi jalur CSI/ISP-nya:
- **Memory leak `nvargus-daemon`** — bug yang diakui NVIDIA (event overflow ~64k frame, leak kernel kmalloc-256). Streaming CSI terus-menerus = buffer NVMM numpuk.
- **CPU/load tinggi** — CSI bikin system load average naik (overhead ISP/VIC), walau CPU per-core kelihatan rendah.
- **Sensor 8MP** — ISP proses full readout walau di-downscale.

**Mitigasi (semua dipakai):**
1. **Cap resolusi + fps rendah** — 720p @ 15–21fps cukup buat ArUco/line. Jangan full 8MP/30fps.
2. **`appsink drop=true max-buffers=1`** + queue `leaky` → proses frame terakhir, buang sisanya. Jangan numpuk buffer.
3. **Watchdog** — restart pipeline periodik / saat memori naik (sebelum overflow ~64k frame).
4. **JANGAN `maxperf=1`** — naikin clock = makin panas (NVIDIA nyaranin buat performa, tapi tradeoff salah buat drone).

**🔥 Cooling aktif (fan + heatsink) WAJIB.** Di ambient >28°C, GPU Nano bisa throttle dari ~998MHz ke ~312MHz (−64% inference). Banda Aceh panas + drone kena matahari = risiko gagal misi nyata, bukan teori. Pantau `tegrastats` (GR3D=GPU, EMC=memory) tiap test.

---

## 9. Urutan kerja

1. **Laptop (sim):** ArduCopter SITL + Mission Planner + pymavlink + OpenCV → develop seluruh logika misi (ArUco, gate centering, line-follow, drop, precision landing) tanpa risiko crash.
2. **Paralel:** flash JetPack 4.6.6 → nvgetty off → swap → build OpenCV → lidar Python driver → kamera (low-res + cooling).
3. **Pindah kode** pymavlink dari SITL → Jetson (minim perubahan kalau versi OpenCV konsisten).
4. **Integrasi hardware** per-misi. Tiap test: cooling nyala + pantau suhu & memori. Log-ke-file tiap terbang buat debug offline.

Prioritas risiko buat tim pertama kali: **thermal** (cooling + resolusi kamera ditahan rendah) dan **centering presisi** (margin gate cuma ~350mm/sisi).

---

## 10. Yang masih perlu dikonfirmasi / dicek sendiri

- **Rubrik KRTI:** apakah penilaian ngasih poin khusus pemakaian ROS? Kalau iya, itu satu-satunya hal yang bisa balikin keputusan ROS. (Cuma tim yang tau.)
- **Kualitas return RPLIDAR ke dinding gate asli** — pas latihan, verifikasi scan dinding koridor stabil (struktur dinding wall 1700 harusnya oke, tapi konfirmasi di lapangan).
- **Lisensi repo referensi** — cek sebelum nyalin code apapun.
- **Revisi flash Pixhawk** — verifikasi board kebaca FMUv2/FMUv3 & flash bersih sebelum andalin fitur tertentu.