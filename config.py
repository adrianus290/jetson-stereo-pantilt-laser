import os
import numpy as np

# ==========================================
# 1. PATH & KAMERA STEREO (GST + OPENCV)
# ==========================================
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CALIB_PATH = os.path.join(BASE_DIR, "stereo_calibration.npz")
RESULTS_DIR = os.path.join(BASE_DIR, "results")

LEFT_SENSOR_ID = 0
RIGHT_SENSOR_ID = 1

# Mode 2 saja: 1920x1080 @ 30fps
SENSOR_MODE = 2
CAPTURE_WIDTH = 1920
CAPTURE_HEIGHT = 1080
FPS = 30

# Profil capture yang dicoba berurutan saat start. Yang pertama prioritas,
# sisanya fallback otomatis bila bandwidth dual-CSI tidak cukup (mis. Jetson Nano).
# Setiap profil: sensor-mode + resolusi capture HARUS cocok dengan mode sensor.
CAPTURE_PROFILES = [
    {"sensor_mode": 2, "width": 1920, "height": 1080, "fps": 30},
    {"sensor_mode": 3, "width": 1280, "height": 720, "fps": 30},
    {"sensor_mode": 3, "width": 1280, "height": 720, "fps": 15},
]

# ==========================================
# 1b. PARAMETER KALIBRASI STEREO (checkerboard)
# ==========================================
# Jumlah INNER CORNER (titik dalam kotak catur), BUKAN jumlah kotak.
# Papan yang dipakai di stereo_lab: 8x10 kotak -> 7x9 inner corner.
CALIB_BOARD_COLS = 7          # inner corner horizontal (kolom)
CALIB_BOARD_ROWS = 9          # inner corner vertikal (baris)
CALIB_SQUARE_MM = 20.0        # ukuran 1 kotak (mm) - UKUR pakai penggaris!
CALIB_MIN_PAIRS = 15          # minimal pasangan frame untuk menghitung
CALIB_DIR = os.path.join(RESULTS_DIR, "calib")
CALIB_PAIRS_DIR = os.path.join(RESULTS_DIR, "calib_pairs")
CALIB_STILL_PX = 2.0          # papan dianggap diam bila gerak < 2 px/frame
CALIB_STILL_SECONDS = 0.7     # harus diam selama ini sebelum auto-capture
CALIB_MAX_VERT_ERR_PX = 5.0   # syarat kualitas: selisih vertikal rectified <= 5 px

# Ukuran frame kerja stereo & deteksi (samakan dengan resolusi kalibrasi stereo_calibration.npz)
FRAME_WIDTH = 1280
FRAME_HEIGHT = 720

ROTATE_180 = True
SHOW_STEREO_PAIR = True
CAMERA_START_DELAY_S = 1.0
ALLOW_SINGLE_CAM_FALLBACK = False   # Wajib False untuk stereo & depth UAS

# Rentang kedalaman valid (meter) untuk mode aman / validasi depth
MIN_VALID_DEPTH_M = 0.20   # 20 cm
MAX_VALID_DEPTH_M = 2.00   # 200 cm (2.0 m)

# Faktor koreksi jarak (tampilan). Kalau objek di 130 cm terbaca 110 cm,
# set 130/110 = 1.18. Default 1.0 = tanpa koreksi.
# Observasi: 130 cm terbaca ~63 cm -> faktor ~2.0.
DISTANCE_SCALE = 2.0
ROI_HALF_SIZE = 10         # Patch (2*10+1)x(2*10+1) di sekitar pusat target

# Parameter StereoSGBM (numDisparities harus kelipatan 16)
SGBM_CONFIG = {
    "minDisparity": 0,
    "numDisparities": 160,
    "blockSize": 7,
    "P1": 8 * 3 * 7**2,
    "P2": 32 * 3 * 7**2,
    "disp12MaxDiff": 1,
    "uniquenessRatio": 10,
    "speckleWindowSize": 100,
    "speckleRange": 32,
    "preFilterCap": 63,
}

# ==========================================
# 2. TARGET 3 WARNA (MERAH, HIJAU, KUNING)
# ==========================================
COLOR_TARGETS = {
    "MERAH": {
        "ranges": [
            (np.array([0, 120, 70], dtype=np.uint8), np.array([10, 255, 255], dtype=np.uint8)),
            (np.array([170, 120, 70], dtype=np.uint8), np.array([179, 255, 255], dtype=np.uint8)),
        ],
        "min_area": 1200,
    },
    "HIJAU": {
        "ranges": [
            (np.array([36, 70, 60], dtype=np.uint8), np.array([85, 255, 255], dtype=np.uint8)),
        ],
        "min_area": 1200,
    },
    "KUNING": {
        "ranges": [
            (np.array([18, 100, 90], dtype=np.uint8), np.array([35, 255, 255], dtype=np.uint8)),
        ],
        "min_area": 1200,
    },
}

TARGET_PRIORITY = ["MERAH", "HIJAU", "KUNING"]

# ==========================================
# 3. OFFSET KAMERA KE POINTER & SERVO
# ==========================================
CAMERA_TO_POINTER_OFFSET = {
    "dx": 0.00,
    "dy": -0.05,
    "dz": 0.00,
}

PAN_CENTER_DEG = 90.0
TILT_CENTER_DEG = 90.0
PAN_MIN_DEG, PAN_MAX_DEG = 0.0, 180.0
TILT_MIN_DEG, TILT_MAX_DEG = 45.0, 135.0
PAN_DIRECTION = -1.0
TILT_DIRECTION = 1.0

# Tracking berbasis piksel: berapa derajat servo bergerak saat objek
# berada di tepi kiri/kanan (pan) atau atas/bawah (tilt) frame.
# Ini JAUH lebih stabil daripada memakai X/Y/Z stereo yang noisy.
PAN_FOV_HALF_DEG = 40.0
TILT_FOV_HALF_DEG = 30.0

# Koreksi sudut laser (derajat) jika laser tetap meleset dari objek.
# Ini mengkompensasi jarak fisik antara lensa kamera dan laser (parallax).
# Observasi: saat objek di tengah, laser meleset ke KANAN & ATAS.
# -> pan dinaikkan (geser kiri), tilt dinaikkan (geser bawah).
PAN_AIM_OFFSET_DEG = 2.0
TILT_AIM_OFFSET_DEG = 4.0

# ==========================================
# 4. PIN / KANAL HARDWARE (GPIO / I2C)
# ==========================================
SERVO_MODE = "gpio"    # "gpio" atau "pca9685"
PAN_PIN = 32           # Servo 1 (pan: kiri-kanan)
TILT_PIN = 33          # Servo 2 (tilt: atas-bawah)
POINTER_PIN = 11       # Kontrol laser/LED pointer (Class 1/2)

# ==========================================
# 5. SAFE STATE & LOGGING
# ==========================================
MAX_MISSING_FRAMES = 5

