# 📝 Dev Issue Log — AeroNusa (KRTI 2026 VTOL)

Log ini mencatat seluruh kesalahan, bug, masalah hardware/software, root cause (penyebab), serta solusi (fixes) yang ditemukan selama proses testing sensor dan koneksi Pixhawk ↔ Jetson ↔ Laptop.

---

## 1. Logitech C270 (USB Front Cam)

### 🔴 Bug 1: Crash `Mat::Mat` di Windows (MSMF Backend)
*   **Gejala:** Muncul error `CvCapture_MSMF::initStream Failed to select stream 0` diikuti crash OpenCV:  
    `cv2.error: OpenCV(4.6.0) ... Assertion failed (_step >= minstep) in function cv::Mat::Mat`
*   **Penyebab:** Driver Media Foundation (MSMF) bawaan Windows bermasalah saat OpenCV mencoba mengatur resolusi 720p pada kamera USB Logitech C270.
*   **Solusi (Fix):** Memaksa penggunaan backend **`cv2.CAP_DSHOW` (DirectShow)** ketika dijalankan di sistem operasi Windows.
*   **Implementasi:** 
    ```python
    backend = cv2.CAP_DSHOW if platform.system() == "Windows" else cv2.CAP_ANY
    cap = cv2.VideoCapture(idx, backend)
    ```

### 🔴 Bug 2: Kamera yang Terbuka Salah (Webcam Bawaan Laptop)
*   **Gejala:** Script otomatis membuka index `0`, yang ternyata adalah kamera internal laptop (webcam), bukan Logitech C270.
*   **Penyebab:** Loop deteksi otomatis langsung berhenti saat menemukan kamera aktif pertama (index `0` selalu webcam internal pada sebagian besar laptop).
*   **Solusi (Fix):** Mengubah script agar mendeteksi seluruh kamera aktif, mencetak daftarnya di terminal, dan mendukung input index kustom via argumen command line (CLI).
*   **Penggunaan:** `python tools/test_front_cam.py 1` (untuk membuka indeks 1).

### 🔴 Bug 3: Layar Hijau Polos (Green Screen) di Jetson Nano
*   **Gejala:** Saat ditest di Jetson Nano, feed kamera C270 hanya menampilkan warna hijau polos (solid green).
*   **Penyebab:** Pada resolusi 720p (1280x720), data format bawaan kamera (**YUYV / uncompressed**) melebihi batas bandwidth USB 2.0. Hal ini menyebabkan driver V4L2 gagal menyalurkan frame, sehingga OpenCV hanya menerima buffer kosong (nilai YUV = 0) yang diterjemahkan sebagai warna hijau polos.
*   **Solusi (Fix):** 
    1. Paksa backend menggunakan **`cv2.CAP_V4L2`** di Linux/Jetson.
    2. Paksa format kompresi video ke **`MJPG`** sebelum membaca frame agar muat di bandwidth USB 2.0.
*   **Implementasi:**
    ```python
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    ```

### 🔴 Bug 4: `select() timeout` (Kamera Depan di Jetson Nano)
*   **Gejala:** Error `VIDEOIO(V4L2:/dev/video0): select() timeout.` diikuti crash `-215 Assertion failed`.
*   **Penyebab:** Index 0 di Jetson merujuk ke kamera CSI (IMX219), bukan USB webcam C270. Driver V4L2 hang ketika membuka CSI via standard VideoCapture.
*   **Solusi (Fix):** Di `tools/test_front_cam.py`, ubah urutan kandidat index `[1, 2, 3, 0]` dan paksa backend `CAP_V4L2`.

---

## 2. IMX219-160 (CSI Bottom Cam)

### 🔴 Bug 1: GStreamer Startup Lag (Crash saat Start)
*   **Gejala:** Program crash dengan error `Assertion failed (total() == 0 || data != NULL)` sesaat setelah kamera CSI dibuka.
*   **Penyebab:** GStreamer (`nvarguscamerasrc`) membutuhkan waktu inisialisasi sensor sekitar 0.5 - 1 detik. Selama rentang waktu ini, program sudah masuk loop dan mencoba memproses frame kosong (NULL data), yang memicu error fatal di OpenCV saat melakukan manipulasi gambar.
*   **Solusi (Fix):** Menambahkan *Safety Check* di awal loop pembacaan frame:
    ```python
    ok, frame = cap.read()
    if not ok or frame is None or frame.size == 0:
        continue
    ```

### 🔴 Masalah 2: Warna Kemerahan / Lens Shading (Red Tint / Pinkish Image)
*   **Gejala:** Gambar yang dihasilkan kamera bawah didominasi warna merah/pink tidak alami di tepi frame.
*   **Penyebab:** File override kalibrasi ISP Jetson bawaan dikonfigurasi untuk Raspberry Pi Camera V2 original (FOV ~60°), bukan modul lensa fisheye wide-angle 160° (Waveshare).
*   **Solusi (Fix):** Memasang file override ISP (`camera_overrides.isp`) resmi dari Waveshare ke `/var/nvidia/nvcam/settings/`:
    ```bash
    wget https://www.waveshare.com/w/upload/e/eb/Camera_overrides.tar.gz
    tar -zxf Camera_overrides.tar.gz
    sudo cp camera_overrides.isp /var/nvidia/nvcam/settings/
    sudo chmod 664 /var/nvidia/nvcam/settings/camera_overrides.isp
    sudo chown root:root /var/nvidia/nvcam/settings/camera_overrides.isp
    sudo systemctl restart nvargus-daemon
    ```

### 🔴 Masalah 3: `could not open camera` (GStreamer / Daemon Hang)
*   **Gejala:** `[ERROR] Tidak dapat membuka kamera CSI.`
*   **Penyebab & Solusi:**
    1. `nvargus-daemon` hang karena program sebelumnya force close → `sudo systemctl restart nvargus-daemon`.
    2. OpenCV belum di-build dengan GStreamer → Rebuild OpenCV dari source dengan GStreamer support.
    3. Setting `BOTTOM_CAM_CSI = False` di `settings.py` → Pastikan `True` saat di Jetson.

---

## 3. TF-Mini Plus (LiDAR Rangefinder Bawah)

### 🔴 Masalah 1: Sub-Parameter Rangefinder Hilang di Mission Planner
*   **Gejala:** Parameter seperti `RNGFND1_MIN_CM`, `RNGFND1_MAX_CM`, `RNGFND1_ORIENT`, dan `RNGFND1_GNDCLEAR` tidak ada di daftar parameter.
*   **Penyebab:** Fitur dinamis ArduCopter menyembunyikan seluruh parameter turunan rangefinder selama tipe sensor (`RNGFND1_TYPE`) bernilai `0` (None).
*   **Solusi (Fix):** 
    1. Set `RNGFND1_TYPE` ke tipe sensor (misal `20` untuk Benewake Serial).
    2. Klik **Write Params**.
    3. Lakukan **Disconnect & Connect** kembali (atau Refresh Params).

### 🔴 Masalah 2: Penggunaan Protokol UART / Serial (TELEM3 / SERIAL4)
*   **Status Terakhir:** TF-Mini terhubung via **UART/Serial ke TELEM3 (SERIAL4)** pada Pixhawk 6C.
*   **Konfigurasi Parameter:**
    - `RNGFND1_TYPE = 20` (Benewake Serial / TF-Mini UART)
    - `SERIAL4_PROTOCOL = 9` (Rangefinder)
    - `SERIAL4_BAUD = 115` (115200 bps)
    - `RNGFND1_MIN_CM = 10`, `RNGFND1_MAX_CM = 600`, `RNGFND1_ORIENT = 25` (downward)

---

## 4. RPLIDAR A2 (360° LiDAR)

### 🔴 Bug 1: Crash `AttributeError` di Windows
*   **Gejala:** Peringatan `'NoneType' object has no attribute 'write'` diikuti crash `AttributeError: 'NoneType' object has no attribute 'dtr'` pada saat memutar motor.
*   **Penyebab:** Script dijalankan di Windows dengan port default Linux `/dev/ttyUSB0`.
*   **Solusi (Fix):** Jalankan dengan argumen port COM Windows yang sesuai, misal: `python tools/test_rplidar.py COM6`.

### 🔴 Masalah 2: Motor Tidak Berputar & Error `index out of range`
*   **Gejala:** Motor tidak berputar dan data scan kosong (`index out of range`).
*   **Penyebab:** Arus USB 2.0 tidak cukup atau status DTR/RTS tidak terpicu.
*   **Solusi (Fix):** Colokkan ke port USB 3.0 langsung, atau jumper pin **MOTOCTL** pada RPLIDAR ke **5V** / **GND** untuk always-on.

---

## 5. OpenCV & Build Environment (Jetson Nano)

### 🔴 Masalah 1: `cv2.aruco` Tidak Ditemukan (`AttributeError`)
*   **Gejala:** `AttributeError: module 'cv2' has no attribute 'aruco'`
*   **Penyebab:** OpenCV bawaan apt Ubuntu (`python3-opencv` 3.2.0) adalah versi core tanpa contrib.
*   **Solusi:**
    - Laptop: `pip install opencv-contrib-python==4.6.0.66`
    - Jetson: Build OpenCV dari source dengan modul contrib.

### 🔴 Masalah 2: OpenCV Apt 3.2.0 Menimpa OpenCV JetPack
*   **Gejala:** `cv2.getBuildInformation()` menunjukkan `GStreamer: NO` dan `CUDA: NO`.
*   **Solusi:** 
    ```bash
    sudo apt-get purge python3-opencv -y && sudo apt-get autoremove -y
    sudo apt-get install --reinstall nvidia-opencv -y
    ```

### 🔴 Masalah 3: Build OpenCV dari Source (GStreamer + CUDA + Contrib)
*   **Langkah Build:**
    1. Aktifkan swap 4GB (WAJIB agar RAM 4GB tidak habis):
       ```bash
       sudo fallocate -l 4G /swapfile && sudo chmod 600 /swapfile
       sudo mkswap /swapfile && sudo swapon /swapfile
       ```
    2. Install GStreamer dev packages (`libgstreamer1.0-dev`, `libgstreamer-plugins-base1.0-dev`, dll).
    3. Build dengan script `nano_build_opencv` (gunakan `tmux` agar tidak putus jika SSH terputus).
    4. Setelah build, hapus opencv pip dari system & user site-packages (`pip uninstall opencv-python opencv-contrib-python`).

### 🔴 Masalah 4: OpenCV Pip di `~/.local` Menimpa Hasil Build
*   **Gejala:** `import cv2` mengambil file dari `/home/vtol/.local/...` bukan `/usr/local/lib/...`.
*   **Solusi:** `pip3 uninstall opencv-contrib-python opencv-python -y`.

### 🔴 Masalah 5: `cv2.imshow` Crash via SSH
*   **Solusi:** Gunakan SSH dengan X11 forwarding (`ssh -X vtol@<IP>`), atau jalankan di monitor fisik Jetson (`DISPLAY=:0.0`), atau set `ALIGN_DEBUG_PREVIEW = False` di `settings.py`.

---

## 6. Jetson Python Environment (Virtual Environment Isolation)

### 🔴 Masalah 1: Kehilangan GStreamer & CUDA dalam `.venv`
*   **Penyebab:** Running `pip install opencv-python` inside `.venv` overwrites system OpenCV bindings.
*   **Solusi (Fix):**
    ```bash
    /usr/bin/python3.6 -m venv --system-site-packages .venv
    source .venv/bin/activate
    ```

### 🔴 Bug 2: `TypeError: VideoCapture() takes at most 1 argument (2 given)`
*   **Penyebab:** Binding OpenCV 4.1.1 bawaan Jetson tidak mendukung `VideoCapture(index, backend)` 2-argumen.
*   **Solusi (Fix):** Gunakan `cap = cv2.VideoCapture(target_idx + backend)`.

---

## 7. MAVLink & Networking

### 🔴 Masalah 1: Tidak Ada Heartbeat dari Pixhawk via UART
*   **Wiring TELEM2 Pixhawk 6C → Jetson Nano GPIO J41:**
    - TELEM2 TX → Jetson Pin 10 (RXD)
    - TELEM2 RX → Jetson Pin 8 (TXD)
    - TELEM2 GND → Jetson Pin 6 / 14 (GND)
*   **Solusi:** Disable `nvgetty` (`sudo systemctl disable nvgetty && sudo reboot`), pastikan `SERIAL2_BAUD = 921` (921600), dan beri ijin port `sudo chmod 666 /dev/ttyTHS1`.

### 🔴 Masalah 2: Koneksi MAVLink Jetson → SITL Laptop via UDP
*   **Di Mission Planner Laptop:** `Ctrl+F` → MAVLink Mirroring → UDP → IP Jetson : Port 14550.
*   **Di Jetson:** `python3 main.py --mode=test --connect=udpin:0.0.0.0:14550 --mission=align_marker`.

---

## 8. Typo Code Common Issues

### 🔴 Bug 1: `os.path.exist` Typo
*   **Gejala:** `AttributeError: module 'posixpath' has no attribute 'exist'`
*   **Solusi:** Gunakan `os.path.exists` (dengan 's' di akhir).

---

## Quick Reference — Perintah Paling Sering Dipakai

```bash
# Restart camera daemon
sudo systemctl restart nvargus-daemon

# Cek versi & fitur OpenCV
python3 -c "import cv2; print(cv2.__version__); print(cv2.getBuildInformation())" | grep -E "GStreamer|CUDA|contrib"

# Cek lokasi module cv2
python3 -c "import cv2; print(cv2.__file__)"

# Cek device kamera & USB
ls /dev/video* && v4l2-ctl --list-devices && lsusb

# Monitor suhu & RAM Jetson
watch -n 3 tegrastats

# Disable nvgetty (wajib MAVLink UART)
sudo systemctl disable nvgetty && sudo systemctl stop nvgetty && sudo reboot
```
