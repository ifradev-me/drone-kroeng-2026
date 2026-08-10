"""
Test koneksi Jetson/Laptop ↔ Pixhawk via pymavlink (USB atau serial).

Jalankan:
    python3 tools/test_pixhawk.py                        # auto-scan port
    python3 tools/test_pixhawk.py /dev/ttyTHS1          # UART GPIO Jetson
    python3 tools/test_pixhawk.py /dev/ttyTHS1 921600   # paksa baud rate
    python3 tools/test_pixhawk.py /dev/ttyACM0 115200   # via USB
    python3 tools/test_pixhawk.py COM3 115200            # Windows

Apa yang dicek:
  1. Koneksi MAVLink berhasil (heartbeat)
  2. Baca status: mode, armed, GPS, battery, altitude, rangefinder
  3. Cek apakah ada pre-arm warnings
"""

import sys
import time
import platform

# ============================================================
# Auto-detect port jika tidak disediakan
# ============================================================
def find_pixhawk_port():
    """Coba temukan COM port Pixhawk secara otomatis (Windows)."""
    if platform.system() != "Windows":
        candidates = ["/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB1"]
        for c in candidates:
            import os
            if os.path.exists(c):
                return c
        return None

    try:
        import serial.tools.list_ports
        ports = list(serial.tools.list_ports.comports())
        for p in ports:
            # Pixhawk via STM32 DFU/VCP biasanya muncul di description
            desc = (p.description or "").lower()
            if any(kw in desc for kw in ["pixhawk", "stm32", "mavlink", "cube", "fmu"]):
                print(f"  [auto] Ketemu kandidat: {p.device} — {p.description}")
                return p.device
        # Kalau tidak ada yang match, tampilkan semua dan minta user pilih
        if ports:
            print("  Semua COM port yang terdeteksi:")
            for p in ports:
                print(f"    {p.device}  —  {p.description}")
            return ports[0].device
    except ImportError:
        pass
    return None


# ============================================================
def main():
    from pymavlink import mavutil

    # Tentukan port
    if len(sys.argv) > 1:
        port = sys.argv[1]
    else:
        print("[*] Auto-scan port Pixhawk...")
        port = find_pixhawk_port()
        if port is None:
            print("[ERROR] Port tidak ditemukan.")
            print("  - Windows: cek Device Manager -> Ports (COMx)")
            print("  - Sambungkan Pixhawk via USB dulu")
            print("  - Atau jalankan: python tools/test_pixhawk.py COM3")
            sys.exit(1)

    # Baud rate dari argumen ke-2, atau auto-scan urutan dari yang paling umum
    if len(sys.argv) > 2:
        baud_list = [int(sys.argv[2])]
    else:
        baud_list = [921600, 57600, 115200, 1500000]

    conn = None
    for baud in baud_list:
        print(f"[*] Mencoba connect ke Pixhawk di {port} @ {baud} bps...")
        print("    (Tunggu hingga 8 detik...)")
        try:
            c = mavutil.mavlink_connection(port, baud=baud, timeout=8)
            hb_test = c.wait_heartbeat(timeout=8)
            if hb_test is not None:
                print(f"[+] Heartbeat ditemukan di baud {baud}!")
                conn = c
                # simpan heartbeat pertama untuk dipakai di bawah
                hb = hb_test
                break
            else:
                print(f"    Tidak ada heartbeat di {baud} bps, coba berikutnya...")
                c.close()
        except Exception as e:
            print(f"    Gagal di {baud} bps: {e}")

    if conn is None:
        print("\n[ERROR] Tidak ada heartbeat dari Pixhawk di semua baud rate yang dicoba.")
        print("  Cek:")
        print("  1. Kabel TX-RX sudah di-cross? (TX Pixhawk -> RX Jetson, RX Pixhawk -> TX Jetson)")
        print("  2. nvgetty sudah di-disable? (sudo systemctl disable nvgetty && sudo reboot)")
        print("  3. SERIAL2_BAUD di Pixhawk = 921 (921600)?")
        print("  4. Permission port: sudo chmod 666 /dev/ttyTHS1")
        sys.exit(1)

    print(f"\n[+] HEARTBEAT diterima!")
    print(f"    System ID : {conn.target_system}")
    print(f"    Component : {conn.target_component}")
    print(f"    Autopilot : {hb.autopilot}  (3=ArduPilot)")
    print(f"    Type      : {hb.type}        (2=quadcopter)")
    print()

    # --------------------------------------------------------
    # Request semua data stream + SET_MESSAGE_INTERVAL spesifik
    # --------------------------------------------------------
    print("[*] Mengirim request stream telemetry ke Pixhawk (5 Hz)...")
    for stream_id in [
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,
        mavutil.mavlink.MAV_DATA_STREAM_POSITION,
        mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
        mavutil.mavlink.MAV_DATA_STREAM_EXTRA2,
        mavutil.mavlink.MAV_DATA_STREAM_EXTRA3,
    ]:
        conn.mav.request_data_stream_send(
            conn.target_system, conn.target_component,
            stream_id, 5, 1
        )

    # MAV_CMD_SET_MESSAGE_INTERVAL — explicit per-message request (MAVLink2)
    # RANGEFINDER=173, DISTANCE_SENSOR=132, VFR_HUD=74, GPS_RAW_INT=24
    for msg_id in [24, 33, 65, 74, 132, 147, 173]:
        try:
            conn.mav.command_long_send(
                conn.target_system, conn.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 200000, 0, 0, 0, 0, 0  # 200ms = 5 Hz
            )
        except Exception:
            pass

    # --------------------------------------------------------
    # PUMP: kumpulkan semua pesan selama PUMP_SECS detik
    # Pendekatan ini lebih andal daripada recv_match sequential
    # karena pesan bisa datang dalam urutan berbeda.
    # --------------------------------------------------------
    PUMP_SECS = 5
    print(f"[*] Mengumpulkan telemetry selama {PUMP_SECS} detik...", flush=True)
    cache = {}  # msg_type -> msg object
    deadline = time.time() + PUMP_SECS
    msg_count = 0
    while time.time() < deadline:
        try:
            msg = conn.recv_match(blocking=True, timeout=0.1)
        except Exception:
            continue
        if msg is None:
            continue
        t = msg.get_type()
        if t == 'BAD_DATA':
            continue
        cache[t] = msg
        msg_count += 1

    received_types = sorted(cache.keys())
    print(f"[*] {msg_count} pesan diterima, {len(received_types)} tipe unik: "
          f"{received_types}")
    print()

    # --------------------------------------------------------
    # Analisis isi cache
    # --------------------------------------------------------
    print("--- Status Drone ---")

    # Heartbeat untuk mode & armed status
    hb2 = cache.get('HEARTBEAT')
    if hb2:
        armed = bool(hb2.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        mode_raw = hb2.custom_mode
        print(f"  Armed      : {'YES ⚠️' if armed else 'No (safe)'}")
        print(f"  Mode raw   : {mode_raw}  "
              f"(0=Stabilize, 3=Auto, 4=Guided, 5=Loiter...)")
    else:
        print("  Armed/Mode : (tidak ada HEARTBEAT di cache)")

    # GPS
    gps = cache.get('GPS_RAW_INT')
    if gps:
        fix_map = {0:"No GPS", 1:"No Fix", 2:"2D Fix", 3:"3D Fix",
                   4:"DGPS", 5:"RTK Float", 6:"RTK Fixed"}
        print(f"  GPS Fix    : {fix_map.get(gps.fix_type, gps.fix_type)}")
        print(f"  Satellites : {gps.satellites_visible}")
        if gps.fix_type >= 3:
            print(f"  Lat/Lon    : {gps.lat/1e7:.6f}, {gps.lon/1e7:.6f}")
    else:
        print("  GPS        : tidak ada data  ← SR2_EXT_STAT=0?")

    # Battery
    bat = cache.get('BATTERY_STATUS')
    sys_stat = cache.get('SYS_STATUS')
    if bat:
        volt = bat.voltages[0] / 1000.0 if bat.voltages[0] != 65535 else None
        curr = bat.current_battery / 100.0 if bat.current_battery != -1 else None
        print(f"  Battery    : {f'{volt:.2f} V' if volt else 'N/A'}"
              f"  {f'  {curr:.1f} A' if curr else ''}")
    elif sys_stat:
        print(f"  Battery    : {sys_stat.voltage_battery/1000:.2f} V  "
              f"/ {sys_stat.current_battery/100:.1f} A")
    else:
        print("  Battery    : tidak ada data  ← SR2_EXT_STAT=0?")

    # Altitude (baro)
    vfr = cache.get('VFR_HUD')
    if vfr:
        print(f"  Alt (baro) : {vfr.alt:.2f} m  groundspeed {vfr.groundspeed:.1f} m/s")
    else:
        print("  Alt (baro) : tidak ada data  ← SR2_EXTRA2=0?")

    # Rangefinder (TF-Mini)
    rng   = cache.get('RANGEFINDER')
    dsens = cache.get('DISTANCE_SENSOR')
    if rng:
        print(f"  Rangefinder: {rng.distance:.2f} m  ← TF-Mini OK ✓ (RANGEFINDER)")
    elif dsens:
        print(f"  Rangefinder: {dsens.current_distance/100:.2f} m"
              f"  ← TF-Mini OK ✓ (DISTANCE_SENSOR)")
    else:
        print("  Rangefinder: tidak ada data  ← SR2_EXTRA3=0 atau RNGFND1_TYPE salah")

    # EKF Status
    ekf = cache.get('EKF_STATUS_REPORT')
    if ekf:
        flags = ekf.flags
        ekf_ok = bool(flags & 0x01F)
        print(f"  EKF        : flags=0x{flags:04X}  {'OK' if ekf_ok else 'VARIANCE HIGH'}")
    else:
        print("  EKF        : tidak ada data")

    # --------------------------------------------------------
    # Diagnosa: pisahkan masalah kritis vs minor
    # --------------------------------------------------------
    rng_ok   = bool(cache.get('RANGEFINDER') or cache.get('DISTANCE_SENSOR'))
    gps_ok   = bool(cache.get('GPS_RAW_INT'))
    batt_ok  = bool(cache.get('BATTERY_STATUS') or cache.get('SYS_STATUS'))

    if not rng_ok:
        # Rangefinder tidak ada sama sekali — ini kritis
        print()
        print("⚠️  DIAGNOSA — Rangefinder TIDAK terdeteksi. Kemungkinan:")
        print("   a) SR2_EXTRA3 = 0  → set ke 4 via Mission Planner (Full Param List)")
        print("   b) RNGFND1_TYPE bukan 20  → set RNGFND1_TYPE=20 (TF-Mini UART)")
        print("   c) SERIAL4_PROTOCOL bukan 9  → set ke 9 (Rangefinder)")
        print("   d) Kabel TF-Mini ke TELEM3 (SERIAL4) longgar/salah pin")
        print()
        print("   Full Param List → cari 'SR2' → set semua:")
        print("     SR2_EXT_STAT  = 4   (GPS_RAW_INT, SYS_STATUS, battery)")
        print("     SR2_EXTRA1    = 4   (ATTITUDE, AHRS2)")
        print("     SR2_EXTRA2    = 4   (VFR_HUD)")
        print("     SR2_EXTRA3    = 4   (RANGEFINDER, DISTANCE_SENSOR, EKF) ← kunci TF-Mini")
        print("     SR2_POSITION  = 4   (GLOBAL_POSITION_INT)")
        print("     SR2_RAW_SENS  = 2   (RAW_IMU)")
        print("   → Klik Write Params → Disconnect → ulangi test ini")
    else:
        # Rangefinder OK — cek yang masih kurang
        non_critical = []
        if not gps_ok:
            non_critical.append("GPS_RAW_INT → set SR2_EXT_STAT = 4")
        if not batt_ok:
            non_critical.append("Battery/SYS_STATUS → set SR2_EXT_STAT = 4")
        if not cache.get('GLOBAL_POSITION_INT'):
            non_critical.append("GLOBAL_POSITION_INT → set SR2_POSITION = 4")
        if non_critical:
            print()
            print("ℹ️  Rangefinder OK. Telemetry berikut masih perlu di-enable di Mission Planner:")
            for item in non_critical:
                print(f"   - {item}")
            print("   (Tidak kritis untuk flight, tapi diperlukan untuk full telemetry)")

    # --- Pre-arm warnings ---
    print()
    print("--- Cek Pre-Arm Warnings ---")
    conn.mav.command_long_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS, 0,
        0, 0, 0, 0, 0, 0, 0
    )

    # Baca STATUSTEXT selama 3 detik
    prearm_msgs = []
    deadline = time.time() + 3.0
    while time.time() < deadline:
        msg = conn.recv_match(type='STATUSTEXT', blocking=True, timeout=0.3)
        if msg:
            text = msg.text.strip()
            if text:
                prearm_msgs.append(text)

    if prearm_msgs:
        for w in prearm_msgs:
            sev = "⚠️ " if "PreArm" in w or "error" in w.lower() else "ℹ️ "
            print(f"  {sev} {w}")
    else:
        print("  Tidak ada STATUSTEXT — normal jika SR2_* = 0 (Pixhawk tidak tahu harus kirim ke mana).")
        print("  Set SR2_* params dulu, lalu ulangi test.")

    print()
    print("[+] Test Pixhawk selesai.")
    print()
    print("Langkah selanjutnya:")
    print("  1. Sambungkan Pixhawk ke laptop via USB (bukan Jetson)")
    print("  2. Mission Planner → Connect → Full Param List → set SR2_* (lihat diagnosa di atas)")
    print("  3. Jika SR2_EXTRA3 sudah > 0 tapi rangefinder masih kosong:")
    print("     - Cek kabel TF-Mini ke TELEM3 (SERIAL4)")
    print("     - Cek RNGFND1_TYPE=20, SERIAL4_PROTOCOL=9, SERIAL4_BAUD=115")
    print("  4. Jalankan ulang: python3 tools/test_pixhawk.py /dev/ttyTHS1")


if __name__ == "__main__":
    main()
