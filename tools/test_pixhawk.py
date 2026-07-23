"""
Test koneksi Laptop ↔ Pixhawk via pymavlink (USB atau serial).

Jalankan di LAPTOP:
    python tools/test_pixhawk.py           (Windows: auto-scan COM port)
    python tools/test_pixhawk.py COM3      (paksa port)
    python tools/test_pixhawk.py /dev/ttyACM0  (Linux)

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

    baud = 115200
    print(f"[*] Mencoba connect ke Pixhawk di {port} @ {baud} bps...")
    print("    (Tunggu hingga 15 detik...)\n")

    try:
        conn = mavutil.mavlink_connection(port, baud=baud, timeout=15)
    except Exception as e:
        print(f"[ERROR] Tidak bisa buka port: {e}")
        sys.exit(1)

    # --- Tunggu heartbeat ---
    hb = conn.wait_heartbeat(timeout=15)
    if hb is None:
        print("[ERROR] Tidak ada heartbeat dari Pixhawk dalam 15 detik.")
        print("  - Pastikan firmware sudah terflash (ArduCopter)")
        print("  - Pastikan kabel USB bukan kabel charge-only")
        sys.exit(1)

    print(f"[+] HEARTBEAT diterima!")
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

    # Rangefinder (TF-Mini)
    rng = read_msg('RANGEFINDER', timeout=2.0)
    if rng:
        print(f"  Rangefinder: {rng.distance:.2f} m  ← TF-Mini OK ✓")
    else:
        print(f"  Rangefinder: TIDAK ADA DATA  (cek RNGFND1_TYPE, kabel TF-Mini)")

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
