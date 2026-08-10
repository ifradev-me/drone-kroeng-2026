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

    # --- Request data stream ---
    conn.mav.request_data_stream_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1  # 4 Hz, start
    )
    # MAV_DATA_STREAM_EXTRA2 mengandung RANGEFINDER dan DISTANCE_SENSOR
    conn.mav.request_data_stream_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_EXTRA2, 4, 1
    )
    # Minta pesan RANGEFINDER (173) dan DISTANCE_SENSOR (132) secara spesifik jika MAVLink2 didukung
    try:
        conn.mav.command_long_send(
            conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            173, 200000, 0, 0, 0, 0, 0  # 200ms = 5 Hz
        )
        conn.mav.command_long_send(
            conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            132, 200000, 0, 0, 0, 0, 0  # 200ms = 5 Hz
        )
    except Exception:
        pass

    time.sleep(1)

    # --------------------------------------------------------
    # Baca beberapa pesan status
    # --------------------------------------------------------
    print("--- Status Drone ---")

    def read_msg(msg_type, timeout=3.0):
        return conn.recv_match(type=msg_type, blocking=True, timeout=timeout)

    # Heartbeat ulang untuk mode & armed status
    hb2 = read_msg('HEARTBEAT')
    if hb2:
        armed = bool(hb2.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        mode_raw = hb2.custom_mode
        print(f"  Armed      : {'YES ⚠️' if armed else 'No (safe)'}")
        print(f"  Mode raw   : {mode_raw}  "
              f"(0=Stabilize, 3=Auto, 4=Guided, 5=Loiter...)")

    # GPS
    gps = read_msg('GPS_RAW_INT')
    if gps:
        fix_map = {0:"No GPS", 1:"No Fix", 2:"2D Fix", 3:"3D Fix",
                   4:"DGPS", 5:"RTK Float", 6:"RTK Fixed"}
        print(f"  GPS Fix    : {fix_map.get(gps.fix_type, gps.fix_type)}")
        print(f"  Satellites : {gps.satellites_visible}")
        if gps.fix_type >= 3:
            print(f"  Lat/Lon    : {gps.lat/1e7:.6f}, {gps.lon/1e7:.6f}")

    # Battery
    bat = read_msg('BATTERY_STATUS')
    if bat:
        volt = bat.voltages[0] / 1000.0 if bat.voltages[0] != 65535 else None
        curr = bat.current_battery / 100.0 if bat.current_battery != -1 else None
        print(f"  Battery    : {f'{volt:.2f} V' if volt else 'N/A'}"
              f"  {f'  {curr:.1f} A' if curr else ''}")
    else:
        # Coba SYS_STATUS sebagai fallback
        sys_stat = read_msg('SYS_STATUS')
        if sys_stat:
            print(f"  Battery    : {sys_stat.voltage_battery/1000:.2f} V  "
                  f"/ {sys_stat.current_battery/100:.1f} A")

    # Altitude (baro)
    vfr = read_msg('VFR_HUD')
    if vfr:
        print(f"  Alt (baro) : {vfr.alt:.2f} m")

    # Rangefinder (TF-Mini / RANGEFINDER / DISTANCE_SENSOR)
    rng = read_msg('RANGEFINDER', timeout=1.5) or conn.messages.get('RANGEFINDER')
    dist_sens = read_msg('DISTANCE_SENSOR', timeout=1.5) or conn.messages.get('DISTANCE_SENSOR')

    if rng:
        print(f"  Rangefinder: {rng.distance:.2f} m  ← TF-Mini OK ✓ (RANGEFINDER msg)")
    elif dist_sens:
        dist_m = dist_sens.current_distance / 100.0
        print(f"  Rangefinder: {dist_m:.2f} m  ← TF-Mini OK ✓ (DISTANCE_SENSOR msg)")
    else:
        print(f"  Rangefinder: TIDAK ADA DATA  (cek RNGFND1_TYPE, SR2_EXTRA2, atau Mission Planner masih connect)")

    # EKF Status
    ekf = read_msg('EKF_STATUS_REPORT', timeout=2.0)
    if ekf:
        flags = ekf.flags
        ekf_ok = bool(flags & 0x01F)  # position, velocity, etc.
        print(f"  EKF        : flags=0x{flags:04X}  {'OK' if ekf_ok else 'VARIANCE HIGH'}")

    # --- Pre-arm warnings ---
    print()
    print("--- Cek Pre-Arm Warnings ---")
    conn.mav.command_long_send(
        conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS, 0,
        0, 0, 0, 0, 0, 0, 0
    )
    time.sleep(0.5)

    # Baca STATUSTEXT untuk warnings
    warnings = []
    deadline = time.time() + 3.0
    while time.time() < deadline:
        msg = conn.recv_match(type='STATUSTEXT', blocking=True, timeout=0.3)
        if msg:
            text = msg.text.strip()
            if text:
                warnings.append(text)

    if warnings:
        for w in warnings:
            sev = "⚠️ " if "PreArm" in w or "error" in w.lower() else "ℹ️ "
            print(f"  {sev} {w}")
    else:
        print("  Tidak ada STATUSTEXT — cek via Mission Planner untuk pre-arm errors")

    print()
    print("[+] Test Pixhawk selesai.")
    print()
    print("Langkah selanjutnya:")
    print("  → Buka Mission Planner, connect, pergi ke INITIAL SETUP → Mandatory Hardware")
    print("  → Lakukan: Accel Calibration, Compass Calibration, Radio Calibration")
    print("  → Set parameter SERIAL2, SERIAL4, RNGFND1_* (lihat panduan sensor)")


if __name__ == "__main__":
    main()
