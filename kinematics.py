import glob
import math
import time
import serial
import config


class PanTiltKinematicsController:
    def __init__(self):
        self.pan_center = float(getattr(config, "PAN_CENTER_DEG", 90.0))
        self.tilt_center = float(getattr(config, "TILT_CENTER_DEG", 90.0))
        self.pan_min = float(getattr(config, "PAN_MIN_DEG", 15.0))
        self.pan_max = float(getattr(config, "PAN_MAX_DEG", 165.0))
        self.tilt_min = float(getattr(config, "TILT_MIN_DEG", 20.0))
        self.tilt_max = float(getattr(config, "TILT_MAX_DEG", 160.0))

        # Ubah antara 1.0 dan -1.0 di config.py jika arah pan atau tilt terbalik
        self.pan_dir = float(getattr(config, "PAN_DIRECTION", -1.0))
        self.tilt_dir = float(getattr(config, "TILT_DIRECTION", -1.0))

        # Offset posisi mekanik pointer terhadap titik asal kamera kiri (meter)
        offset = getattr(config, "CAMERA_TO_POINTER_OFFSET", (0.0, 0.0, 0.0))
        self.offset_x = float(offset["dx"])
        self.offset_y = float(offset["dy"])
        self.offset_z = float(offset["dz"])

        self.baudrate = int(getattr(config, "SERIAL_BAUDRATE", 115200))
        self.preferred_port = getattr(config, "SERIAL_PORT", None)

        self.current_pan = self.pan_center
        self.current_tilt = self.tilt_center
        self.pointer_active = False
        self.last_heartbeat = 0.0
        self.ser = None

        self._connect_serial()
        self.enter_safe_state(force=True)

    def _find_serial_port(self):
        if self.preferred_port:
            return self.preferred_port
        candidates = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
        return candidates[0] if candidates else None

    def _connect_serial(self):
        port = self._find_serial_port()
        if not port:
            print("[WARN KINEMATICS] Port Arduino tidak ditemukan (/dev/ttyACM* atau /dev/ttyUSB*).")
            return
        try:
            self.ser = serial.Serial(port, self.baudrate, timeout=0.05)
            # Arduino Uno reset otomatis saat serial dibuka; tunggu bootloader selesai
            time.sleep(2.0)
            self.ser.reset_input_buffer()
            print(f"[INFO KINEMATICS] Terhubung ke Arduino Uno di {port} @ {self.baudrate} baud")
        except Exception as exc:
            print(f"[ERROR KINEMATICS] Gagal membuka port serial {port}: {exc}")
            self.ser = None

    def _send_line(self, line: str):
        if self.ser is None or not self.ser.is_open:
            return
        try:
            self.ser.write((line.strip() + "\n").encode("ascii"))
            self.last_heartbeat = time.time()
        except Exception as exc:
            print(f"[ERROR KINEMATICS] Gagal kirim serial '{line}': {exc}")

    def _clamp(self, val: float, min_v: float, max_v: float) -> float:
        return max(min_v, min(max_v, val))

    def compute_angles(self, x_m: float, y_m: float, z_m: float):
        # Kompensasi translasi dari titik asal kamera ke poros pan-tilt pointer
        dx = float(x_m) - self.offset_x
        dy = float(y_m) - self.offset_y
        dz = max(float(z_m) - self.offset_z, 1e-4)

        horiz_dist = math.hypot(dx, dz)
        pan_rad = math.atan2(dx, dz)
        tilt_rad = math.atan2(dy, horiz_dist)

        pan_deg = self.pan_center + self.pan_dir * math.degrees(pan_rad)
        tilt_deg = self.tilt_center + self.tilt_dir * math.degrees(tilt_rad)

        pan_deg = self._clamp(pan_deg, self.pan_min, self.pan_max)
        tilt_deg = self._clamp(tilt_deg, self.tilt_min, self.tilt_max)
        return round(pan_deg, 1), round(tilt_deg, 1)

    def compute_angles_from_pixel(self, u: float, v: float, frame_w: int = None, frame_h: int = None):
        # Tracking berbasis posisi piksel target, TIDAK memakai X/Y/Z stereo
        # yang sangat sensitif/noisy saat objek dekat (Z kecil).
        fw = float(frame_w if frame_w is not None else config.FRAME_WIDTH)
        fh = float(frame_h if frame_h is not None else config.FRAME_HEIGHT)

        # Normalisasi posisi piksel ke rentang -1.0 .. +1.0 relatif ke tengah frame
        norm_u = (float(u) - fw / 2.0) / (fw / 2.0)
        norm_v = (float(v) - fh / 2.0) / (fh / 2.0)

        pan_fov = float(getattr(config, "PAN_FOV_HALF_DEG", 40.0))
        tilt_fov = float(getattr(config, "TILT_FOV_HALF_DEG", 30.0))

        pan_deg = self.pan_center + self.pan_dir * norm_u * pan_fov
        tilt_deg = self.tilt_center + self.tilt_dir * norm_v * tilt_fov

        # Koreksi sudut laser (parallax kamera vs pointer), tune di config.py
        pan_deg += float(getattr(config, "PAN_AIM_OFFSET_DEG", 0.0))
        tilt_deg += float(getattr(config, "TILT_AIM_OFFSET_DEG", 0.0))

        pan_deg = self._clamp(pan_deg, self.pan_min, self.pan_max)
        tilt_deg = self._clamp(tilt_deg, self.tilt_min, self.tilt_max)
        return round(pan_deg, 1), round(tilt_deg, 1)

    def move_to(self, pan_deg: float, tilt_deg: float, pointer_on: bool = True):
        pan_clamped = self._clamp(float(pan_deg), self.pan_min, self.pan_max)
        tilt_clamped = self._clamp(float(tilt_deg), self.tilt_min, self.tilt_max)
        ptr_flag = 1 if pointer_on else 0

        self.current_pan = pan_clamped
        self.current_tilt = tilt_clamped
        self.pointer_active = bool(pointer_on)

        cmd = f"PAN:{pan_clamped:.1f},TILT:{tilt_clamped:.1f},PTR:{ptr_flag}"
        self._send_line(cmd)

    def enter_safe_state(self, force: bool = False):
        already_safe = (
            not self.pointer_active
            and abs(self.current_pan - self.pan_center) < 0.2
            and abs(self.current_tilt - self.tilt_center) < 0.2
        )
        if not force and already_safe and (time.time() - self.last_heartbeat < 0.5):
            return

        self.current_pan = self.pan_center
        self.current_tilt = self.tilt_center
        self.pointer_active = False
        self._send_line("SAFE")

    def cleanup(self):
        try:
            self.enter_safe_state(force=True)
            time.sleep(0.05)
        finally:
            if self.ser is not None and self.ser.is_open:
                self.ser.close()

