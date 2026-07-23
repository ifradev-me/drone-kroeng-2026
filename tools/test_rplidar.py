"""
Test RPLIDAR A2 (360° LiDAR) — verifikasi koneksi, motor, dan scan.

HANYA untuk Jetson Nano (hardware). Tidak bisa di laptop tanpa RPLIDAR fisik.

Jalankan di Jetson:
    python3 tools/test_rplidar.py [port]
    python3 tools/test_rplidar.py /dev/ttyUSB0    (default)

Apa yang dicek:
  1. Koneksi USB ke RPLIDAR berhasil
  2. Motor spin-up dan dapat data scan
  3. Sektor kiri (270°) dan kanan (90°) memberikan jarak
  4. Semua titik scan divisualisasikan (opsional jika ada display)
"""

import sys
import time
import math


# ============================================================
# Konfigurasi — sesuaikan jika mounting berbeda
# ============================================================
PORT       = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD       = 115200
MOTOR_PWM  = 500

# Sektor yang dicek (sesuai settings.py LIDAR_LEFT_DEG / LIDAR_RIGHT_DEG)
LEFT_DEG   = 270.0   # sisi kiri drone
RIGHT_DEG  = 90.0    # sisi kanan drone
SECTOR_HALF = 20.0   # ±20° sekitar center

N_SCANS    = 5       # berapa scan yang dibaca


# ============================================================
def angle_in_sector(angle, center, half):
    diff = abs(((angle - center + 180.0) % 360.0) - 180.0)
    return diff <= half


def sector_median(scan, center, half, min_dist_m=0.05):
    vals = [d / 1000.0 for a, d in scan
            if d > 0 and d / 1000.0 >= min_dist_m and angle_in_sector(a, center, half)]
    if not vals:
        return None
    vals.sort()
    n = len(vals)
    mid = n // 2
    return vals[mid] if n % 2 else (vals[mid - 1] + vals[mid]) / 2.0


def visualize_scan_ascii(scan, width=60, height=30):
    """Simple ASCII polar plot — works without a display."""
    grid = [[" "] * width for _ in range(height)]
    cx, cy = width // 2, height // 2
    # drone center
    grid[cy][cx] = "+"

    scale = min(cx, cy) / 1.5  # 1.5 m = edge of display
    for angle, dist_mm in scan:
        if dist_mm <= 0:
            continue
        d = dist_mm / 1000.0
        if d > 1.5:
            continue
        rad = math.radians(angle)
        # RPLIDAR: 0°=forward, CW. Map to screen: forward = up.
        sx = int(cx + d * scale * math.sin(rad))
        sy = int(cy - d * scale * math.cos(rad))
        if 0 <= sx < width and 0 <= sy < height:
            grid[sy][sx] = "."

    print("  " + "-" * width)
    for row in grid:
        print("  |" + "".join(row) + "|")
    print("  " + "-" * width)
    print("  (+ = drone center, . = scan point, scale: edge~1.5m)")


# ============================================================
def main():
    try:
        from pyrplidar import PyRPlidar
    except ImportError:
        print("[ERROR] pyrplidar tidak terinstall!")
        print("        pip3 install pyrplidar")
        sys.exit(1)

    print(f"=== Test RPLIDAR A2 ===")
    print(f"Port: {PORT}  Baud: {BAUD}")

    lidar = PyRPlidar()

    # --- Koneksi ---
    try:
        lidar.connect(port=PORT, baudrate=BAUD, timeout=3)
    except Exception as e:
        print(f"[ERROR] Koneksi gagal: {e}")
        print("  Tips:")
        print("  - Cek: ls /dev/ttyUSB*  (device harus muncul)")
        print("  - Cek permission: sudo chmod 666 /dev/ttyUSB0")
        print("  - Atau: sudo usermod -a -G dialout $USER  (lalu relogin)")
        sys.exit(1)

    print("[+] Koneksi OK")

    # --- Info & Health ---
    try:
        info = lidar.get_info()
        print(f"    Info: {info}")
        health = lidar.get_health()
        print(f"    Health: {health}")
        if hasattr(health, 'status') and health.status != 0:
            print("[WARN] Health status bukan 0 — periksa sensor!")
    except Exception as e:
        print(f"[WARN] Tidak bisa baca info/health: {e}")

    # --- Motor spin-up ---
    print(f"[*] Motor spin-up (PWM={MOTOR_PWM}) — tunggu 2 detik...")
    lidar.set_motor_pwm(MOTOR_PWM)
    time.sleep(2)

    # --- Baca scan ---
    print(f"[*] Mulai scan express mode 4 — membaca {N_SCANS} scan...\n")
    try:
        scan_gen = lidar.start_scan_express(4)()
    except Exception as e:
        print(f"[ERROR] start_scan_express gagal: {e}")
        lidar.stop()
        lidar.set_motor_pwm(0)
        lidar.disconnect()
        sys.exit(1)

    for scan_idx in range(N_SCANS):
        scan = []
        deadline = time.time() + 0.5  # 0.5s timeout per scan
        try:
            for meas in scan_gen:
                if time.time() > deadline:
                    break
                scan.append((meas.angle, meas.distance))
                if getattr(meas, "start_flag", False) and len(scan) > 1:
                    break
        except Exception as e:
            print(f"[WARN] Error saat baca scan: {e}")
            break

        valid = [(a, d) for a, d in scan if d > 0]
        left_m  = sector_median(valid, LEFT_DEG,  SECTOR_HALF)
        right_m = sector_median(valid, RIGHT_DEG, SECTOR_HALF)

        print(f"--- Scan #{scan_idx + 1} ---")
        print(f"  Total titik : {len(scan)} raw  |  {len(valid)} valid")
        print(f"  Sektor KIRI  (~{LEFT_DEG:.0f}° ±{SECTOR_HALF:.0f}°) : "
              f"{f'{left_m:.3f} m' if left_m is not None else 'TIDAK ADA RETURN'}")
        print(f"  Sektor KANAN (~{RIGHT_DEG:.0f}° ±{SECTOR_HALF:.0f}°) : "
              f"{f'{right_m:.3f} m' if right_m is not None else 'TIDAK ADA RETURN'}")

        if left_m is not None and right_m is not None:
            error = (right_m - left_m) / 2.0
            print(f"  Corridor error: {error:+.3f} m  "
                  f"({'ke kiri' if error < 0 else 'ke kanan' if error > 0 else 'tengah'})")
        print()

    # ASCII visualisasi dari scan terakhir
    if scan:
        print("  [Visualisasi ASCII scan terakhir — tampak atas, 0°=maju]")
        visualize_scan_ascii(scan)

    # --- Shutdown ---
    print("[*] Mematikan RPLIDAR...")
    try:
        lidar.stop()
        lidar.set_motor_pwm(0)
        lidar.disconnect()
    except Exception:
        pass

    print("[+] Test RPLIDAR selesai.")


if __name__ == "__main__":
    main()
