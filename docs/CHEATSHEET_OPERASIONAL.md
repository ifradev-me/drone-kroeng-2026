# Let's Fly! — Panduan Start Cepat AeroNusa KRTI 2026

> Halaman ini adalah **cheatsheet operasional**.
> Baca `docs/PANDUAN_SIMULASI.md` untuk penjelasan lengkap setiap misi.

---

## Mode Operasi

| Mode | Digunakan untuk | Connection |
|---|---|---|
| `test` | Simulasi SITL di laptop | `udp:127.0.0.1:14550` |
| `flight` | Drone fisik via Jetson UART | `/dev/ttyTHS1` @ 921600 baud |

---

## Sebelum Apapun

```powershell
# 1. Aktifkan venv
.venv\Scripts\activate

# 2. Pastikan test suite lulus
python -m pytest tests -q
```

---

## SITL — Simulasi

### Langkah Start SITL

1. **Mission Planner** → tab **Simulation** → pilih **ArduCopter** → klik **Start**
2. Tunggu: `ArduPilot Ready` + `EKF3 IMU0 is using GPS` muncul di Messages
3. Cek parameter (sekali saja): `RC1_TRIM = 1500`, `RC2_TRIM = 1500`

---

### Misi Individual (SITL)

```powershell
# Smoke test — tidak butuh kamera
python main.py --mode test --mission altitude_hold --connect udp:127.0.0.1:14550

# Centering ArUco marker (butuh webcam + marker0.png)
python main.py --mode test --mission align_marker --connect udp:127.0.0.1:14550

# Approach gate (butuh webcam + bingkai orange)
python main.py --mode test --mission gate_approach --connect udp:127.0.0.1:14550

# Drop payload (butuh webcam + kertas merah)
python main.py --mode test --mission payload_drop --connect udp:127.0.0.1:14550

# Ikut garis hitam (butuh webcam + garis lakban hitam di kertas putih)
python main.py --mode test --mission line_follow --connect udp:127.0.0.1:14550

# Precision landing (butuh webcam + kertas merah/biru)
python main.py --mode test --mission precision_land --connect udp:127.0.0.1:14550
```

### Full Sequence (SITL)

```powershell
# Misi 2–3 otomatis (Regional)
python main.py --mode test --mission mission_regional --connect udp:127.0.0.1:14550

# Misi 2–5 otomatis (Final — full run)
python main.py --mode test --mission mission_final --connect udp:127.0.0.1:14550
```

---

## Lapangan — Drone Fisik

### Checklist Sebelum Terbang

```
[ ] GPS Fix 3D (RTK ready jika tersedia)
[ ] EKF OK — tidak ada pesan "EKF variance" di Mission Planner
[ ] RC sticks di posisi tengah (netral)
[ ] Kamera terpasang: front (Logitech C270, USB) + bottom (IMX219, CSI)
[ ] RPLIDAR A2 terpasang dan terdeteksi di /dev/ttyUSB0
[ ] Payload (first-aid kit) tersimpan, servo latch tertutup
[ ] settings.py: BOTTOM_CAM_CSI = True, ALIGN_DO_TAKEOFF = False (pilot takeoff manual)
[ ] settings.py: TARGET_ALTITUDE_M sesuai aturan KRTI
[ ] Baterai penuh, propeller terpasang kencang
[ ] Satu orang pegang RC siap override kapan saja
```

### Misi 1 — MANUAL (Pilot RC)

> Kode Python TIDAK dijalankan saat Misi 1.

1. Pilot arm via RC transmitter
2. Takeoff manual
3. Terbang ke WP1 (marker ArUco id=0)
4. Hover stabil di atas WP1
5. Ganti mode ke **GUIDED** (via switch RC atau Mission Planner)
6. Beri sinyal ke operator laptop → jalankan misi otomatis

### Misi 2–5 — OTOMATIS (jalankan setelah pilot handoff di WP1)

```bash
# Di Jetson Nano (SSH atau langsung):
source .venv/bin/activate

# Regional (Misi 2–3):
python main.py --mode flight --mission mission_regional

# Final (Misi 2–5):
python main.py --mode flight --mission mission_final
```

### Retry Stage Tertentu

```bash
# Langsung dari stage yang gagal:
python main.py --mode flight --mission payload_drop
python main.py --mode flight --mission precision_land
python main.py --mode flight --mission line_follow
```

---

## Stop Darurat

| Cara | Efek |
|---|---|
| **Ctrl+C** di terminal | Safe stop: mission selesai loop → LAND otomatis |
| **RC switch ke MANUAL/STABILIZE** | Override langsung ke pilot |
| ELS Watchdog (otomatis) | Jika heartbeat hilang >15 detik → LAND otomatis |

---

## Kalibrasi Warna (lakukan di lokasi sebelum terbang)

```powershell
python tools\color_calibrate.py
# Ikuti instruksi: pilih warna, drag slider HSV, save ke settings.py
```

---

## Plot Log Setelah Terbang

```powershell
python tools\plot_debug.py
# Membuka plot CSV terbaru dari folder logs/
```

---

## Semua Misi yang Tersedia

```powershell
python main.py --help
# Akan menampilkan: altitude_hold, align_marker, gate_approach,
# corridor_center, payload_drop, line_follow, precision_land,
# mission_regional, mission_final
```

---

## Referensi Cepat Settings

| Setting | File | Keterangan |
|---|---|---|
| Altitude terbang | `TARGET_ALTITUDE_M` | Sesuaikan dengan aturan KRTI |
| Toleransi centered | `ALIGN_TOLERANCE` | 0.08 = 8% dari lebar frame |
| Hold setelah drop | `DROP_SETTLE_HOLD_S` | 1.5 detik |
| Kecepatan line follow | `LINE_FOLLOW_SPEED_MS` | 0.3 m/s |
| Kecepatan gate approach | `GATE_APPROACH_SPEED_MS` | 0.4 m/s |
| Watchdog timeout | `ELS_WATCHDOG_TIMEOUT_S` | 15 detik |
| Warna landing pad | `LANDING_PAD_COLOR` | "red" atau "blue" |

Semua setting ada di `aeronusa/settings.py`.
