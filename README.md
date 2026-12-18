# Jetson Stereo Pan-Tilt Laser Pointer (UAS AI for Robotics)

Sistem pelacakan dan penunjukan target otomatis berbasis **Stereo Vision** menggunakan **NVIDIA Jetson Nano Developer Kit**, **Dual CSI Stereo Camera**, mekanisme **Pan-Tilt 2-Axis (2 Motor Servo)**, dan **Laser/LED Pointer** yang dikendalikan melalui **Arduino Uno** via komunikasi Serial USB.

---

## Daftar Isi
1. [Ringkasan Proyek & Tujuan](#1-ringkasan-proyek--tujuan)
2. [Struktur Repositori](#2-struktur-repositori)
3. [Spesifikasi Hardware & Software](#3-spesifikasi-hardware--software)
4. [Arsitektur & Cara Kerja Sistem](#4-arsitektur--cara-kerja-sistem)
5. [Wiring & Diagram Rangkaian](#5-wiring--diagram-rangkaian)
6. [Hasil Kalibrasi Stereo & Parameter Transformasi](#6-hasil-kalibrasi-stereo--parameter-transformasi)
7. [Instalasi & Cara Menjalankan Program](#7-instalasi--cara-menjalankan-program)
8. [Metodologi & Hasil Pengujian](#8-metodologi--hasil-pengujian)
9. [Pembagian Tugas Anggota Kelompok](#9-pembagian-tugas-anggota-kelompok)

---

## 1. Ringkasan Proyek & Tujuan

### Ringkasan Proyek
Proyek ini mengimplementasikan sistem visi komputer *real-time* yang mendeteksi tiga target warna berbeda (**MERAH**, **HIJAU**, dan **KUNING**), menghitung peta *disparity* menggunakan algoritma **StereoSGBM**, mengestimasi koordinat 3D `(X, Y, Z)` serta jarak target relatif terhadap kamera, lalu menggerakkan aktuator pan-tilt 2-axis secara otomatis untuk mengarahkan pointer laser/LED ke pusat target. Jika target tidak terdeteksi atau stream kamera terputus, sistem otomatis masuk ke kondisi aman (**Safe State**).

### Tujuan
1. Mengintegrasikan stereo vision pada NVIDIA Jetson Nano untuk estimasi kedalaman (*depth estimation*) dan lokalisasi 3D target.
2. Melakukan kalibrasi kamera stereo untuk memperoleh parameter intrinsik, ekstrinsik, dan matriks reproyeksi `Q`.
3. Mengimplementasikan deteksi multi-target otomatis berbasis Computer Vision (segmentasi ruang warna HSV + analisis kontur & momen citra).
4. Menghitung sudut pan dan tilt serta menggerakkan mekanisme 2-axis secara otomatis tanpa intervensi manual.
5. Menerapkan mekanisme *fail-safe* (*Safe State*) saat target hilang atau kedalaman tidak valid, serta mengevaluasi akurasi jarak, *pointing error*, *success rate*, dan waktu respons.

---

## 2. Struktur Repositori

```text
jetson-stereo-pantilt-laser/
├── main.py                    # Program utama: GStreamer dual-cam, pipeline deteksi, depth, kontrol & HUD
├── config.py                  # Konfigurasi kamera, SGBM, rentang HSV target, offset pointer & batas servo
├── calibrate_stereo.py        # Skrip kalibrasi stereo camera menggunakan papan catur (chessboard)
├── stereo_depth.py            # Modul rektifikasi, komputasi disparity & estimasi 3D (matriks Q)
├── detector.py                # Modul deteksi 3 target warna (MERAH, HIJAU, KUNING)
├── kinematics.py              # Modul perhitungan sudut pan-tilt, transformasi offset & komunikasi serial
├── servo_arduino.ino          # Firmware Arduino Uno untuk kontrol 2 servo, laser pointer & watchdog safety
├── stereo_calibration.npz     # File hasil kalibrasi stereo (K1, D1, K2, D2, R, T, R1, R2, P1, P2, Q, maps)
├── README.md                  # Dokumentasi utama proyek
└── docs/                      # Folder penyimpanan aset dokumentasi hasil pengujian
    ├── images/                # Foto pengujian per jarak/posisi, wiring, arsitektur & mekanik
    └── videos/                # Video demonstrasi pengujian sistem
```

> **Catatan Dependencies:** Proyek ini dijalankan di lingkungan NVIDIA Jetson Nano JetPack dengan sistem oprasi Ubuntu 18.04 dengan OpenCV & GStreamer bawaan JetPack. Daftar paket Python yang digunakan tercantum pada bagian [Spesifikasi Software](#3-spesifikasi-hardware--software) dan [Instalasi](#7-instalasi--cara-menjalankan-program).

---

## 3. Spesifikasi Hardware & Software

### Spesifikasi Hardware
| Komponen | Spesifikasi / Keterangan |
| :--- | :--- |
| **Prosesor** | NVIDIA Jetson Nano Developer Kit |
| **Kamera Stereo** | Dual CSI Camera (`sensor-id=0` untuk Kiri, `sensor-id=1` untuk Kanan)|
| **Mikrokontroler Aktuator** | Arduino Uno terhubung ke Jetson Nano via USB Serial `115200 baud` |
| **Aktuator Pan-Tilt** | Mekanisme Pan-Tilt 2-Axis dengan 2 Motor Servo (Pan: horizontal, Tilt: vertikal) |
| **Pointer** |  LED Pointer + Resistor `220 Ω` |
| **Kalibrasi** | Papan Catur (*Checkerboard*) `9 × 7` *inner corners*, ukuran kotak `20 mm` (`0.020 m`) |
| **Target Uji** | 3 objek target berwarna **MERAH**, **HIJAU**, dan **KUNING** |

### Spesifikasi Software
| Software / Library | Versi / Konfigurasi |
| :--- | :--- |
| **Sistem Operasi** | Ubuntu 18.04 LTS |
| **Bahasa Pemrograman** | Python 3.6+ & Arduino C/C++ (`Servo.h`) |
| **Multimedia Pipeline** | GStreamer 1.0 `nvarguscamerasrc`, `nvvidconv`, `appsink` via PyGObject (`gi`) |
| **Computer Vision** | OpenCV cv2`, StereoSGBM 3-Way, HSV Color Segmentation, `cv2.remap` |
| **Komputasi Numerik** | NumPy `numpy` |
| **Komunikasi Serial** | PySerial `serial` |

---

## 4. Arsitektur & Cara Kerja Sistem

### Diagram Alur Sistem
```mermaid
flowchart LR
    A["Stereo Camera (CSI 0 & CSI 1)"] --> B["GStreamer Capture & Rotate 180°"]
    B --> C["Undistort & Rectify (cv2.remap)"]
    C --> D["Target Detection (HSV + Morphology + Moments)"]
    C --> E["Disparity & Depth (StereoSGBM ROI + Q Matrix)"]
    D --> E
    D --> F["Pan-Tilt Angle Calculation & Aim Offset"]
    E --> G["Validasi Depth (0.20 m - 2.00 m)"]
    G --> F
    F --> H["Serial USB (PAN, TILT, PTR)"]
    H --> I["Arduino Uno + 2 Servo + Laser Pointer"]
    D -- "Target Hilang >= 5 Frame" --> J["SAFE_STATE (Pan 90°, Tilt 90°, Laser OFF)"]
    J --> H
```

### Penjelasan Tahapan Sistem
1. **Akuisisi Stereo Camera (`main.py` - `CombinedStereoGstReader`)**
   - Membaca dua kamera CSI secara paralel menggunakan dua pipeline GStreamer terpisah (`nvarguscamerasrc sensor-id=0` dan `sensor-id=1`) dengan :
     `sensor-mode=3` (`1280×720 @ 30 fps`)
   - Frame dikonversi dari format I420 ke BGR (`1280×720`) dan diputar 180° (`ROTATE_180 = True`).

2. **Rektifikasi & Estimasi Kedalaman (`stereo_depth.py` - `StereoDepthEstimator`)**
   - Memuat parameter kalibrasi dari `stereo_calibration.npz`, menghitung peta undistort-rectify (`initUndistortRectifyMap`), lalu melakukan `cv2.remap` pada kedua frame.
   - Menghitung *disparity* menggunakan `cv2.StereoSGBM_create` (`mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY`, `numDisparities=160`, `blockSize=7`)  pada strip ROI horizontal (`roi_v ± 40 px`) di sekitar posisi vertikal target.
   - Mengambil nilai median *disparity* pada patch `21 × 21 px` (`ROI_HALF_SIZE = 10`) di sekitar pusat target `(u, v)`, lalu merekonstruksi koordinat 3D `(X, Y, Z)` menggunakan matriks reproyeksi `Q`.
   - Rentang kedalaman valid dibatasi `0.20 m <= Z <= 2.00 m`. Nilai jarak tampilan dikalibrasi dengan faktor skala `DISTANCE_SCALE = 2.0`.

3. **Deteksi 3 Target Warna (`detector.py` - `ColorTargetDetector`)**
   - Frame didownscale `0.5×` untuk performa *real-time* di Jetson Nano, dihaluskan dengan `GaussianBlur(5×5)`, lalu dikonversi ke ruang warna **HSV**.
   - Segmentasi dilakukan untuk tiga target dengan urutan prioritas `["MERAH", "HIJAU", "KUNING"]`:
     - **MERAH**
     - **HIJAU**
     - **KUNING**

4. **Perhitungan Sudut Pan-Tilt & Kontrol Servo (`kinematics.py` & `servo_arduino.ino`)**
   - `PanTiltKinematicsController` menyediakan perhitungan sudut:
     - `compute_angles(x_m, y_m, z_m)`: Transformasi koordinat 3D.
   - Perintah dikirim ke Arduino Uno melalui Serial USB dengan format:
     - Tracking: `PAN:<derajat>,TILT:<derajat>,PTR:<0|1>\n`
     - Aman: `SAFE\n`
   

5. **Tampilan HUD & Kondisi Aman (Safe State)**
   - Program menampilkan citra stereo pair beserta *bounding box*, target aktif, status sistem (`TRACKING & POINTING`, `TRACKING (DEPTH INVALID)`, atau `SAFE_STATE`), koordinat `3D (X, Y, Z)`, estimasi jarak & *disparity*, sudut `Pan/Tilt`, status `POINTER`, dan waktu respons (`ms`).
   - **Safe State** aktif otomatis apabila:
     - Target tidak terdeteksi selama `MAX_MISSING_FRAMES = 5` frame berturut-turut,
     - Stream kamera terputus / frame kosong,
     - Program dihentikan (`Q` / `SIGINT` / `SIGTERM`), atau
     - *Watchdog* Arduino Uno (`WATCHDOG_MS = 1500 ms`) tidak menerima perintah baru → servo kembali ke posisi tengah `(90°, 90°)` dan laser dimatikan (`LOW`).

### Dokumentasi Arsitektur
> *(Tambahkan file gambar ke folder `docs/images/` agar tampil otomatis di GitHub)*

| Diagram Arsitektur Sistem | Konfigurasi Mekanik Kamera & Pan-Tilt |
| :---: | :---: |
| ![Arsitektur Sistem](docs/images/arsitektur_sistem.png) |

---

## 5. Wiring & Diagram Rangkaian

Pada implementasi ini, kontrol PWM servo dan laser pointer ditangani oleh **Arduino Uno** (`servo_arduino.ino`) yang berkomunikasi dengan **NVIDIA Jetson Nano** melalui kabel **USB Serial** (`/dev/ttyACM*` atau `/dev/ttyUSB*`, `115200 baud`).

### Tabel Koneksi Hardware
| Perangkat / Pin Asal | Terhubung Ke | Keterangan |
| :--- | :--- | :--- |
| **Kamera Kiri** | Jetson Nano `CSI-0` (`LEFT_SENSOR_ID = 0`) | Kabel fleksibel MIPI-CSI |
| **Kamera Kanan** | Jetson Nano `CSI-1` (`RIGHT_SENSOR_ID = 1`) | Kabel fleksibel MIPI-CSI |
| **Jetson Nano USB Port** | Arduino Uno USB-B | Komunikasi Serial `115200 baud` |
| **Arduino Pin `9`** | Sinyal Servo Pan (PWM) | Kontrol gerak horizontal (`15°–165°`) |
| **Arduino Pin `11`** | Sinyal Servo Tilt (PWM) | Kontrol gerak vertikal (`20°–160°`) |
| **Arduino Pin `6`** | Anoda `(+)` Laser/LED Pointer | Wajib seri dengan **resistor `220 Ω`** |
| **Power Supply 5V Eksternal** | VCC Servo Pan & Tilt + VCC Laser | Disarankan catu daya terpisah untuk arus servo |
| **GND Bersama (Common Ground)** | GND Arduino ↔ GND Servo ↔ GND Laser ↔ GND PSU 5V | Wajib disatukan agar sinyal PWM stabil |

> **Catatan:** Konstanta pin GPIO di `config.py` (`PAN_PIN = 32`, `TILT_PIN = 33`, `POINTER_PIN = 11`) merupakan konfigurasi cadangan mode GPIO, sedangkan kontrol aktif yang dijalankan `main.py` melalui `kinematics.py` adalah mode Serial ke Arduino Uno.

### Diagram Rangkaian
> *(Simpan gambar skematik/diagram wiring Anda sebagai `docs/images/wiring_diagram.png`)*

![Diagram Wiring Sistem](docs/images/wiring_diagram.png)

---



### Parameter Transformasi Koordinat & Kompensasi Pointer (`config.py`)
| Parameter | Nilai | Fungsi |
| :--- | :--- | :--- |
| `CAMERA_TO_POINTER_OFFSET` | `dx=0.00, dy=-0.05, dz=0.00` (m) | Offset posisi mekanik poros pointer terhadap lensa kamera kiri |
| `PAN_CENTER_DEG` / `TILT_CENTER_DEG` | `90.0°` / `90.0°` | Posisi tengah mekanik / Safe State |
| `PAN_MIN_DEG` – `PAN_MAX_DEG` | `0.0°` – `180.0°` (Arduino clamp `15°–165°`) | Batas gerak sudut horizontal |
| `TILT_MIN_DEG` – `TILT_MAX_DEG` | `45.0°` – `135.0°` (Arduino clamp `20°–160°`) | Batas gerak sudut vertikal |
| `PAN_DIRECTION` / `TILT_DIRECTION` | `-1.0` / `1.0` | Arah polaritas gerak servo |
| `PAN_FOV_HALF_DEG` / `TILT_FOV_HALF_DEG` | `40.0°` / `30.0°` | Pemetaan normalisasi piksel ke sudut servo |
| `PAN_AIM_OFFSET_DEG` / `TILT_AIM_OFFSET_DEG` | `+2.0°` / `+4.0°` | Koreksi paralaks fisik antara kamera dan laser pointer |
| `DISTANCE_SCALE` | `2.0` | Faktor kalibrasi skala pembacaan jarak tampilan |

---

## 7. Instalasi & Cara Menjalankan Program

### 1. Persiapan Environment di NVIDIA Jetson Nano
Pastikan menggunakan JetPack (Ubuntu 18.04) dengan dukungan GStreamer dan OpenCV:
```bash
sudo apt-get update
sudo apt-get install -y python3-pip python3-gi python3-gi-cairo gir1.2-gstreamer-1.0 \
    gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-plugins-bad
```

Clone repositori dan install dependencies Python:
```bash
git clone https://github.com/adrianus290/jetson-stereo-pantilt-laser.git
cd jetson-stereo-pantilt-laser
pip3 install numpy opencv-python pyserial
```


### 2. Upload Firmware ke Arduino Uno
1. Buka file `servo_arduino.ino` menggunakan **Arduino IDE**.
2. Pilih Board: **Arduino Uno** dan Port yang sesuai.
3. Klik **Upload**.


### 3. (Opsional) Kalibrasi Ulang Stereo Camera
Jika posisi kamera berubah atau ingin memperbarui `stereo_calibration.npz`:
```bash
# Jika kamera CSI mengalami hang sebelumnya, restart daemon terlebih dahulu:
sudo systemctl restart nvargus-daemon

python3 calibrate_stereo.py
```
- Arahkan papan catur (`9×7` inner corners, `20 mm`) hingga muncul `L:OK R:OK`.
- Tekan **`Spasi`** untuk menangkap pasangan frame (minimal `10` pasang, direkomendasikan `>= 15` pasang dari berbagai sudut & jarak).
- Tekan **`C`** untuk menghitung dan menyimpan kalibrasi baru ke `stereo_calibration.npz`.
- Tekan **`Q`** untuk keluar.

### 4. Menjalankan Sistem Utama
```bash
python3 main.py
```

## 8. Metodologi & Hasil Pengujian

### Skenario Pengujian
Pengujian sistem dilakukan secara otomatis tanpa intervensi manual dengan variasi posisi dan jarak sebagai berikut:
- **Target**: `MERAH`, `HIJAU`, `KUNING`
- **Jarak Aktual**: `30 cm`, `60 cm`, `100 cm`
- **Posisi Horizontal**: `Kiri`, `Tengah`, `Kanan`
- **Posisi Vertikal (Ketinggian)**: 2 posisi (`Atas` dan `Bawah`)
- **Metrik yang Diukur**:
  - **Estimasi Jarak Stereo (cm)** & **Error Absolut (cm)** = $|Z_{estimasi} - Z_{aktual}|$
  - **Pointing Error (cm)** = jarak antara titik sinar laser/LED pointer dan pusat target pada permukaan target
  - **Success Rate (%)** = persentase percobaan ketika titik pointer tepat berada di dalam area target (syarat keberhasilan `>= 80%`)
  - **Waktu Respons (ms)** = waktu sejak target terdeteksi hingga perintah dikirim / pointer mencapai posisi tujuan (tercatat pada kolom `response_ms` di `results/pengujian_uas_log.csv`)

---

### A. Tabel Hasil Pengujian Jarak, Pointing Error & Success Rate
> *Isi tabel di bawah ini berdasarkan rekaman `results/pengujian_uas_log.csv` dan pengukuran mistar/meteran aktual pada permukaan target.*

#### 1. Posisi Vertikal: ATAS
| Jarak Aktual (cm) | Posisi Horizontal | Target | Rata-rata Estimasi Jarak (cm) | Error Absolut Jarak (cm) | Rata-rata Pointing Error (cm) | Waktu Respons (ms) | Success Rate (%) | Keterangan |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 30 | Kiri | - | - | - | - | - | - | - |
| 30 | Tengah | - | - | - | - | - | - | - |
| 30 | Kanan | - | - | - | - | - | - | - |
| 60 | Kiri | - | - | - | - | - | - | - |
| 60 | Tengah | - | - | - | - | - | - | - |
| 60 | Kanan | - | - | - | - | - | - | - |
| 100 | Kiri | - | - | - | - | - | - | - |
| 100 | Tengah | - | - | - | - | - | - | - |
| 100 | Kanan | - | - | - | - | - | - | - |

#### 2. Posisi Vertikal: BAWAH
| Jarak Aktual (cm) | Posisi Horizontal | Target | Rata-rata Estimasi Jarak (cm) | Error Absolut Jarak (cm) | Rata-rata Pointing Error (cm) | Waktu Respons (ms) | Success Rate (%) | Keterangan |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 30 | Kiri | - | - | - | - | - | - | - |
| 30 | Tengah | - | - | - | - | - | - | - |
| 30 | Kanan | - | - | - | - | - | - | - |
| 60 | Kiri | - | - | - | - | - | - | - |
| 60 | Tengah | - | - | - | - | - | - | - |
| 60 | Kanan | - | - | - | - | - | - | - |
| 100 | Kiri | - | - | - | - | - | - | - |
| 100 | Tengah | - | - | - | - | - | - | - |
| 100 | Kanan | - | - | - | - | - | - | - |

**Ringkasan Rata-rata Pengukuran:**
- Rata-rata Error Estimasi Jarak (30 cm / 60 cm / 100 cm): `- cm / - cm / - cm`
- Rata-rata Pointing Error Keseluruhan: `- cm`
- Success Rate Keseluruhan: `- %` *(Target UAS: >= 80%)*

---

### B. Pengujian Perbandingan Monocular vs Stereo Vision & Uji Dinamis
| Skenario Pengujian | Parameter yang Diamati | Hasil Pengamatan |
| :--- | :--- | :--- |
| **Perbandingan Monocular vs Stereo Vision** | Akurasi jarak & pointing error pada jarak 30, 60, 100 cm | *(Isi hasil perbandingan: metode monocular tidak memiliki informasi kedalaman Z aktual, sedangkan stereo vision memberikan koordinat 3D dan jarak Z via disparity + matriks Q)* |
| **Perpindahan Target (Moving / Switching)** | Transisi pan-tilt antar target (Merah ↔ Hijau ↔ Kuning) & waktu respons | *(Isi hasil pengamatan saat target berpindah posisi atau prioritas diganti)* |
| **Target Hilang (Safe State Test)** | Respon sistem setelah `MAX_MISSING_FRAMES = 5` frame | Sistem masuk ke `SAFE_STATE (NO_TARGET)`, servo kembali ke `(90°, 90°)` dan pointer laser mati (`OFF`). |

---

### C. Foto Hasil Pengujian (Jarak 30 cm, 60 cm, 100 cm × Kiri, Tengah, Kanan — Posisi Atas & Bawah)
> *Letakkan foto-foto hasil pengujian ke dalam folder `docs/images/` dan sesuaikan nama filenya pada tabel di bawah ini agar langsung tampil di halaman GitHub.*

#### Posisi Atas
| Jarak | Samping Kiri | Tengah | Samping Kanan |
| :---: | :---: | :---: | :---: |
| **30 cm** | ![30cm Kiri Atas](docs/images/30cm_kiri_atas.jpg) | ![30cm Tengah Atas](docs/images/30cm_tengah_atas.jpg) | ![30cm Kanan Atas](docs/images/30cm_kanan_atas.jpg) |
| **60 cm** | ![60cm Kiri Atas](docs/images/60cm_kiri_atas.jpg) | ![60cm Tengah Atas](docs/images/60cm_tengah_atas.jpg) | ![60cm Kanan Atas](docs/images/60cm_kanan_atas.jpg) |
| **100 cm** | ![100cm Kiri Atas](docs/images/100cm_kiri_atas.jpg) | ![100cm Tengah Atas](docs/images/100cm_tengah_atas.jpg) | ![100cm Kanan Atas](docs/images/100cm_kanan_atas.jpg) |

#### Posisi Bawah
| Jarak | Samping Kiri | Tengah | Samping Kanan |
| :---: | :---: | :---: | :---: |
| **30 cm** | ![30cm Kiri Bawah](docs/images/30cm_kiri_bawah.jpg) | ![30cm Tengah Bawah](docs/images/30cm_tengah_bawah.jpg) | ![30cm Kanan Bawah](docs/images/30cm_kanan_bawah.jpg) |
| **60 cm** | ![60cm Kiri Bawah](docs/images/60cm_kiri_bawah.jpg) | ![60cm Tengah Bawah](docs/images/60cm_tengah_bawah.jpg) | ![60cm Kanan Bawah](docs/images/60cm_kanan_bawah.jpg) |
| **100 cm** | ![100cm Kiri Bawah](docs/images/100cm_kiri_bawah.jpg) | ![100cm Tengah Bawah](docs/images/100cm_tengah_bawah.jpg) | ![100cm Kanan Bawah](docs/images/100cm_kanan_bawah.jpg) |

---

### D. Video Demonstrasi Pengujian
> *Simpan file video di `docs/videos/` (jika ukuran file < 100 MB untuk GitHub) atau sematkan tautan Google Drive / YouTube.*

- **Video Pengujian Lengkap (Jarak 30 cm, 60 cm, 100 cm — Kiri, Tengah, Kanan — Atas & Bawah, Perpindahan Target, & Safe State):**
  - File lokal repositori: [Video Demonstrasi Pengujian](docs/videos/demo_pengujian.mp4)
  - Tautan eksternal *(opsional)*: `[Link Video Google Drive / YouTube]`

---

## 9. Pembagian Tugas Anggota Kelompok

| Nama / NIM | Tugas / Peran dalam Kelompok | Persentase Peran (%) |
| :--- | :--- | :---: |
| `Nama Anggota 1 / NIM` | Perancangan hardware, perakitan stereo camera & mekanik pan-tilt, wiring Arduino | `... %` |
| `Nama Anggota 2 / NIM` | Kalibrasi stereo camera, estimasi disparity & depth (`calibrate_stereo.py`, `stereo_depth.py`) | `... %` |
| `Nama Anggota 3 / NIM` | Deteksi target warna & integrasi sistem utama (`detector.py`, `main.py`, `config.py`) | `... %` |
| `Nama Anggota 4 / NIM` | Kinematika sudut pan-tilt, kontrol servo & firmware safety (`kinematics.py`, `servo_arduino.ino`) | `... %` |
| `Nama Anggota 5 / NIM` | Pengujian sistem, pengambilan data foto/video & penyusunan dokumentasi GitHub | `... %` |
