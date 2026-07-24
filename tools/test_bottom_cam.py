"""
Test kamera bawah — IMX219 (CSI) menggunakan GStreamer.

HANYA untuk Jetson Nano (hardware). GStreamer CSI tidak berjalan di laptop.

Jalankan di Jetson:
    python3 tools/test_bottom_cam.py

Tombol:
    Q   - keluar
    S   - simpan screenshot ke logs/
"""

import cv2
import os
import time
import sys

LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), "logs")


def gstreamer_pipeline(width=1280, height=720, fps=21, flip_method=0):
    """Build the GStreamer pipeline for IMX219 CSI camera.
    Resolution and FPS are capped to prevent Jetson thermal throttling.
    """
    return (
        "nvarguscamerasrc ! "
        "video/x-raw(memory:NVMM), width=%d, height=%d, framerate=%d/1 ! "
        "nvvidconv flip-method=%d ! "
        "video/x-raw, format=BGRx ! "
        "videoconvert ! "
        "video/x-raw, format=BGR ! "
        "appsink drop=true max-buffers=1"
        % (width, height, fps, flip_method)
    )


def main():
    os.makedirs(LOG_DIR, exist_ok=True)

    print("=== Test Kamera Bawah (IMX219 CSI) ===")
    pipeline = gstreamer_pipeline(width=1280, height=720, fps=21, flip_method=0)
    print(f"[*] Menghubungkan ke CSI camera dengan pipeline GStreamer...")

    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)

    if not cap.isOpened():
        print("[ERROR] Tidak dapat membuka kamera CSI.")
        print("        Cek:")
        print("        1. Apakah kabel ribbon terbalik/longgar?")
        print("        2. Apakah nvargus-daemon hang? Jalankan: sudo systemctl restart nvargus-daemon")
        sys.exit(1)

    print("[+] Kamera CSI berhasil dibuka!")
    print("    Q = keluar | S = simpan screenshot")

    frame_count = 0
    t0 = time.time()
    fps_actual = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            print("[ERROR] Frame read gagal.")
            break

        # Safety check untuk empty/NULL frames (GStreamer startup lag)
        if frame is None or frame.size == 0:
            print("[WARN] Menerima frame kosong dari CSI, melewati...")
            continue

        frame_count += 1
        elapsed = time.time() - t0
        fps_actual = frame_count / elapsed if elapsed > 0 else 0.0

        # Overlay info
        cv2.putText(frame, "BOTTOM CAM IMX219 (CSI)", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.putText(frame, f"FPS: {fps_actual:.1f}", (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 1)

        # Draw crosshair
        h, w = frame.shape[:2]
        cx, cy = w // 2, h // 2
        cv2.line(frame, (cx - 25, cy), (cx + 25, cy), (255, 0, 0), 1)
        cv2.line(frame, (cx, cy - 25), (cx, cy + 25), (255, 0, 0), 1)

        cv2.imshow("Bottom Camera Test (CSI)", frame)
        
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('s'):
            fname = os.path.join(LOG_DIR, f"bottom_cam_{int(time.time())}.jpg")
            cv2.imwrite(fname, frame)
            print(f"[S] Screenshot disimpan: {fname}")

    cap.release()
    cv2.destroyAllWindows()
    print(f"[+] Selesai. Rata-rata {fps_actual:.1f} FPS")


if __name__ == "__main__":
    main()
