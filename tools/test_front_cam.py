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
# Coba index 1, 2, 3 terlebih dahulu (index 0 adalah CSI cam yang bisa membuat V4L2 hang)
CANDIDATE_INDEXES = [1, 2, 3, 0]
LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), "logs")


def find_camera():
    for idx in CANDIDATE_INDEXES:
        # Gunakan backend CAP_V4L2 secara eksplisit untuk webcam USB
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        if cap.isOpened():
            ok, _ = cap.read()
            if ok:
                print(f"[+] Kamera C270 ditemukan di index {idx}")
                return cap, idx
            cap.release()
    return None, -1


def main():
    os.makedirs(LOG_DIR, exist_ok=True)

    print("=== Test Kamera Depan (Logitech C270) ===")
    cap, idx = find_camera()
    if cap is None:
        print("[ERROR] Kamera tidak ditemukan di index manapun (0-3).")
        print("        Pastikan C270 terpasang dan driver terinstall.")
        sys.exit(1)

    # Set resolusi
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

        # Safety check untuk empty/NULL frames (kasus klasik driver V4L2 Jetson)
        if frame is None or frame.size == 0:
            print("[WARN] Menerima frame kosong, melewati...")
            continue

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
