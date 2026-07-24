"""
Test kamera depan — Logitech C270 (USB).

Jalankan di laptop atau Jetson:
    python tools/test_front_cam.py

Tombol:
    Q   - keluar
    S   - simpan screenshot ke logs/
"""

import cv2
import os
import time
import sys

# Coba semua index jika default tidak ketemu
CANDIDATE_INDEXES = [0, 1, 2, 3]
LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), "logs")


def find_camera(target_idx=None):
    import platform
    if platform.system() == "Windows":
        backend = cv2.CAP_DSHOW
    else:
        backend = cv2.CAP_V4L2

    def configure_cap(capture):
        # Logitech C270 requires MJPG format to stream 1280x720 on USB 2.0 without bandwidth failure (green screen)
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    if target_idx is not None:
        cap = cv2.VideoCapture(target_idx + backend)
        configure_cap(cap)
        if cap.isOpened():
            ok, _ = cap.read()
            if ok:
                return cap, target_idx
            cap.release()
        return None, -1

    # Scan and list all active cameras
    active_cameras = []
    for idx in CANDIDATE_INDEXES:
        cap = cv2.VideoCapture(idx + backend)
        if cap.isOpened():
            configure_cap(cap)
            ok, _ = cap.read()
            if ok:
                active_cameras.append(idx)
            cap.release()

    if not active_cameras:
        return None, -1

    print(f"[+] Kamera aktif yang terdeteksi: {active_cameras}")
    # Choose the first one as default if not specified
    default_idx = active_cameras[0]
    # If there are multiple, suggest trying others
    if len(active_cameras) > 1:
        print(f"    ℹ️ Menggunakan default index {default_idx}. Anda bisa memilih index lain dengan cara:")
        for ac in active_cameras:
            print(f"       python tools/test_front_cam.py {ac}")
    
    cap = cv2.VideoCapture(default_idx + backend)
    configure_cap(cap)
    return cap, default_idx


def main():
    os.makedirs(LOG_DIR, exist_ok=True)

    print("=== Test Kamera Depan (Logitech C270) ===")
    
    # Baca input index dari argument CLI jika ada
    target_idx = None
    if len(sys.argv) > 1:
        try:
            target_idx = int(sys.argv[1])
            print(f"[*] Mencoba membuka kamera index: {target_idx}")
        except ValueError:
            print(f"[WARN] Argumen '{sys.argv[1]}' bukan nomor index valid. Mencoba auto-detect...")

    cap, idx = find_camera(target_idx)
    if cap is None:
        print("[ERROR] Kamera tidak ditemukan/gagal dibuka.")
        if target_idx is not None:
            print(f"        Gagal membuka index yang Anda minta ({target_idx}).")
        else:
            print("        Pastikan USB terpasang dan driver terinstall.")
        sys.exit(1)

    # Set resolusi & format
    import platform
    if platform.system() != "Windows":
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps_cap = cap.get(cv2.CAP_PROP_FPS)
    print(f"    Resolusi aktual: {w}x{h}  |  FPS cap: {fps_cap:.0f}")
    print("    Q = keluar | S = simpan screenshot")

    frame_count = 0
    t0 = time.time()
    fps_actual = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            print("[ERROR] Frame read gagal — kemungkinan kamera dicabut.")
            break

        frame_count += 1
        elapsed = time.time() - t0
        fps_actual = frame_count / elapsed if elapsed > 0 else 0.0

        # Overlay info
        cv2.putText(frame, f"FRONT CAM C270  [index {idx}]", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.putText(frame, f"{w}x{h}  FPS: {fps_actual:.1f}", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 0), 1)
        cv2.putText(frame, "Q = keluar   S = screenshot", (10, h - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)

        # Gambar center crosshair (referensi tengah frame)
        cx, cy = w // 2, h // 2
        cv2.line(frame, (cx - 25, cy), (cx + 25, cy), (0, 255, 255), 1)
        cv2.line(frame, (cx, cy - 25), (cx, cy + 25), (0, 255, 255), 1)
        cv2.circle(frame, (cx, cy), 5, (0, 255, 255), 1)

        cv2.imshow("Front Camera Test (C270)", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('s'):
            fname = os.path.join(LOG_DIR, f"front_cam_{int(time.time())}.jpg")
            cv2.imwrite(fname, frame)
            print(f"[S] Screenshot disimpan: {fname}")

    cap.release()
    cv2.destroyAllWindows()
    print(f"[+] Selesai. Total {frame_count} frame @ rata-rata {fps_actual:.1f} FPS")


if __name__ == "__main__":
    main()
