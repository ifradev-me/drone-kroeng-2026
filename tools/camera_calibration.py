"""
Tool Kalibrasi Kamera Bawah (IMX219 CSI Fisheye).

Cetak pola papan catur OpenCV (misal ukuran grid $10 \times 7$ kotak, yang berarti memiliki $9 \times 6$ titik sudut pertemuan dalam / inner corners). Tempelkan pada bidang datar yang kaku (seperti kardus tebal atau papan).

Gunakan script ini untuk:
1. Mengambil foto papan catur (Chessboard) untuk kalibrasi.
2. Menghitung parameter kalibrasi fisheye (K & D matrices) dan menyimpannya.
3. Menguji visualisasi real-time undistort (menghilangkan efek mata ikan).

Jalankan di Jetson Nano:
    # 1. Ambil foto papan catur (minimal 10-15 foto dari sudut/jarak berbeda)
    python3 tools/camera_calibration.py --mode capture

    # 2. Lakukan kalkulasi kalibrasi
    python3 tools/camera_calibration.py --mode calibrate

    # 3. Uji hasil undistort kamera bawah
    python3 tools/camera_calibration.py --mode test
"""

import cv2
import numpy as np
import os
import argparse
import sys
import glob

# Resolusi running camera (kalibrasi harus pada resolusi yang sama dengan saat terbang)
WIDTH = 1280
HEIGHT = 720
FPS = 21

# Konfigurasi Papan Catur (Chessboard)
# Ukuran papan catur diukur berdasarkan jumlah perempatan dalam (inner corners).
# Jika papan catur Anda memiliki 10x7 kotak, maka inner corners-nya adalah 9x6.
CHESSBOARD_SIZE = (9, 6) 
SQUARE_SIZE_MM = 25.0  # Ukuran satu kotak dalam milimeter (opsional, untuk skala nyata)

CALIB_DIR = os.path.join(os.path.dirname(os.path.dirname(__file__)), "logs", "calib_images")
CALIB_FILE = os.path.join(os.path.dirname(os.path.dirname(__file__)), "logs", "camera_calib.npz")


def gstreamer_pipeline(width=WIDTH, height=HEIGHT, fps=FPS, flip_method=0):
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


def mode_capture():
    os.makedirs(CALIB_DIR, exist_ok=True)
    print("=== Mode: Pengambilan Gambar Kalibrasi ===")
    print("Instruksi:")
    print("1. Hadapkan kamera bawah ke papan catur (chessboard).")
    print("2. Ambil gambar dari berbagai posisi (dekat, jauh, miring kiri/kanan, pojok frame).")
    print("3. Tombol:")
    print("   S - Simpan frame untuk kalibrasi")
    print("   Q - Selesai dan keluar")
    
    pipeline = gstreamer_pipeline()
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    
    if not cap.isOpened():
        print("[ERROR] Gagal membuka kamera CSI. nvargus-daemon mungkin hang.")
        sys.exit(1)
        
    count = 0
    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            continue
            
        display_frame = frame.copy()
        
        # Coba deteksi chessboard secara realtime hanya untuk visual guide
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ret, corners = cv2.findChessboardCorners(gray, CHESSBOARD_SIZE, 
                                                 cv2.CALIB_CB_ADAPTIVE_THRESH + 
                                                 cv2.CALIB_CB_FAST_CHECK + 
                                                 cv2.CALIB_CB_FILTER_QUADS)
        if ret:
            # Gambar visual guide pojok kotak
            cv2.drawChessboardCorners(display_frame, CHESSBOARD_SIZE, corners, ret)
            cv2.putText(display_frame, "Chessboard DETECTED!", (10, 60), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
        cv2.putText(display_frame, f"Saved frames: {count}", (10, 30), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.putText(display_frame, "Press 'S' to Save | 'Q' to Quit", (10, HEIGHT - 20), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        
        cv2.imshow("Capture Kalibrasi (CSI)", display_frame)
        
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            filepath = os.path.join(CALIB_DIR, f"calib_{count:02d}.jpg")
            cv2.imwrite(filepath, frame)
            print(f"[+] Gambar berhasil disimpan: {filepath}")
            count += 1
            
    cap.release()
    cv2.destroyAllWindows()
    print(f"=== Selesai. {count} gambar terkumpul di {CALIB_DIR} ===")


def mode_calibrate():
    print("=== Mode: Menghitung Kalibrasi Fisheye ===")
    images = glob.glob(os.path.join(CALIB_DIR, "*.jpg"))
    if len(images) < 10:
        print(f"[WARNING] Hanya ada {len(images)} gambar. Disarankan minimal 10-15 gambar untuk hasil akurat.")
        if len(images) == 0:
            print("[ERROR] Tidak ada gambar kalibrasi ditemukan. Jalankan '--mode capture' terlebih dahulu.")
            sys.exit(1)

    # Menyiapkan 3D object points
    # Papan catur fisheye OpenCV membutuhkan koordinat 3D [1, N, 3] tipe float64
    objp = np.zeros((1, CHESSBOARD_SIZE[0] * CHESSBOARD_SIZE[1], 3), np.float64)
    objp[0, :, :2] = np.mgrid[0:CHESSBOARD_SIZE[0], 0:CHESSBOARD_SIZE[1]].T.reshape(-1, 2)
    objp = objp * SQUARE_SIZE_MM

    objpoints = [] # 3d point di dunia nyata
    imgpoints = [] # 2d points di bidang gambar

    print("[*] Memproses gambar-gambar...")
    valid_images = 0
    
    for fname in images:
        img = cv2.imread(fname)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        
        # Cari pojok papan catur
        ret, corners = cv2.findChessboardCorners(gray, CHESSBOARD_SIZE, 
                                                 cv2.CALIB_CB_ADAPTIVE_THRESH + 
                                                 cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ret:
            # Subpixel corner refinement
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.1)
            cv2.cornerSubPix(gray, corners, (3, 3), (-1, -1), criteria)
            
            objpoints.append(objp)
            imgpoints.append(corners)
            valid_images += 1
            print(f"  [+] {os.path.basename(fname)}: Terdeteksi.")
        else:
            print(f"  [-] {os.path.basename(fname)}: Gagal mendeteksi papan catur.")

    if valid_images < 5:
        print("[ERROR] Terlalu sedikit gambar yang mendeteksi papan catur secara penuh.")
        sys.exit(1)

    print(f"[*] Menghitung matriks kalibrasi fisheye dari {valid_images} gambar...")
    
    # Inisialisasi matriks
    K = np.zeros((3, 3))
    D = np.zeros((4, 1))
    rvecs = [np.zeros((1, 1, 3), dtype=np.float64) for _ in range(valid_images)]
    tvecs = [np.zeros((1, 1, 3), dtype=np.float64) for _ in range(valid_images)]
    
    calibration_flags = (
        cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC + 
        cv2.fisheye.CALIB_CHECK_COND + 
        cv2.fisheye.CALIB_FIX_SKEW
    )
    
    # Hitung fisheye calibration
    rms, K, D, rvecs, tvecs = cv2.fisheye.calibrate(
        objpoints,
        imgpoints,
        gray.shape[::-1],
        K,
        D,
        rvecs,
        tvecs,
        calibration_flags,
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)
    )

    print("\n=== HASIL KALIBRASI ===")
    print(f"RMS Error: {rms:.4f}")
    print("Camera Matrix (K):")
    print(K)
    print("Distortion Coefficients (D):")
    print(D)

    # Simpan ke file .npz
    np.savez(CALIB_FILE, K=K, D=D)
    print(f"\n[+] Hasil kalibrasi disimpan di: {CALIB_FILE}")


def mode_test():
    print("=== Mode: Pengujian Real-time Undistort ===")
    if not os.path.exists(CALIB_FILE):
        print(f"[ERROR] File kalibrasi {CALIB_FILE} tidak ditemukan. Lakukan '--mode calibrate' terlebih dahulu.")
        sys.exit(1)
        
    # Load parameter
    data = np.load(CALIB_FILE)
    K = data['K']
    D = data['D']
    
    print("[+] Parameter kamera berhasil dimuat.")
    
    pipeline = gstreamer_pipeline()
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    
    if not cap.isOpened():
        print("[ERROR] Gagal membuka kamera CSI.")
        sys.exit(1)
        
    # Optimasi map untuk realtime undistort (lebih cepat dari cv2.fisheye.undistortImage)
    # balance=0.0 memotong tepi luar yang hitam, balance=1.0 menyimpan seluruh pixel
    balance = 0.0
    new_K = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(K, D, (WIDTH, HEIGHT), np.eye(3), balance=balance)
    map1, map2 = cv2.fisheye.initUndistortRectifyMap(K, D, np.eye(3), new_K, (WIDTH, HEIGHT), cv2.CV_16SC2)
    
    print("[*] Stream aktif. Q = Keluar.")
    
    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            continue
            
        # Terapkan remapping untuk menghilangkan efek mata ikan
        undistorted = cv2.remap(frame, map1, map2, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        
        # Gabungkan berdampingan untuk perbandingan
        half_w = WIDTH // 2
        half_h = HEIGHT // 2
        
        # Resize frame agar muat satu layar perbandingan
        frame_small = cv2.resize(frame, (half_w, half_h))
        undistorted_small = cv2.resize(undistorted, (half_w, half_h))
        
        comparison = np.hstack((frame_small, undistorted_small))
        
        # Info overlay
        cv2.putText(comparison, "ASLI (MATA IKAN)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.putText(comparison, "UNDISTORTED", (half_w + 10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        
        cv2.imshow("Perbandingan Fisheye vs Undistorted", comparison)
        
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
            
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="AeroNusa IMX219 CSI Calibration Tool")
    parser.add_argument("--mode", type=str, required=True, choices=["capture", "calibrate", "test"],
                        help="Mode eksekusi: capture, calibrate, atau test")
    args = parser.parse_args()
    
    if args.mode == "capture":
        mode_capture()
    elif args.mode == "calibrate":
        mode_calibrate()
    elif args.mode == "test":
        mode_test()
