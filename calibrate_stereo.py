import os
import time
import threading
import cv2
import gi
import numpy as np

gi.require_version("Gst", "1.0")
from gi.repository import Gst, GLib

import config

# Sesuaikan dengan papan catur (inner corners: kolom x baris, dan ukuran kotak dalam meter)
CHESSBOARD_SIZE = (9, 7)      # Ubah ke (7, 9) jika orientasi papan catur vertikal
SQUARE_SIZE_M = 0.020         # 20 mm = 0.020 m
TARGET_PAIRS = 18             # Minimal 15 pasang gambar


class DualCamCalibReader:
    def __init__(self):
        self.w = config.FRAME_WIDTH
        self.h = config.FRAME_HEIGHT
        self.expected_bytes = self.w * self.h * 3

        self._lock = threading.Lock()
        self._left = None
        self._right = None
        self.cnt_l = 0
        self.cnt_r = 0

        Gst.init(None)
        pipe_str = (
            f"nvarguscamerasrc sensor-id={config.LEFT_SENSOR_ID} sensor-mode={config.SENSOR_MODE} ! "
            f"video/x-raw(memory:NVMM),width={config.CAPTURE_WIDTH},height={config.CAPTURE_HEIGHT},"
            f"framerate={config.FPS}/1,format=NV12 ! "
            f"nvvidconv ! video/x-raw,width={self.w},height={self.h},format=BGRx ! "
            "videoconvert ! video/x-raw,format=BGR ! "
            "appsink name=sink0 emit-signals=true drop=true max-buffers=1 sync=false "
            f"nvarguscamerasrc sensor-id={config.RIGHT_SENSOR_ID} sensor-mode={config.SENSOR_MODE} ! "
            f"video/x-raw(memory:NVMM),width={config.CAPTURE_WIDTH},height={config.CAPTURE_HEIGHT},"
            f"framerate={config.FPS}/1,format=NV12 ! "
            f"nvvidconv ! video/x-raw,width={self.w},height={self.h},format=BGRx ! "
            "videoconvert ! video/x-raw,format=BGR ! "
            "appsink name=sink1 emit-signals=true drop=true max-buffers=1 sync=false"
        )

        self.pipeline = Gst.parse_launch(pipe_str)
        bus = self.pipeline.get_bus()
        bus.add_signal_watch()
        bus.connect("message::error", self._on_error)

        self.pipeline.get_by_name("sink0").connect("new-sample", self._on_sample, "left")
        self.pipeline.get_by_name("sink1").connect("new-sample", self._on_sample, "right")

        self.context = GLib.MainContext.new()
        self.loop = GLib.MainLoop.new(self.context, False)
        self.thread = threading.Thread(target=self._run_loop, daemon=True)
        self.thread.start()

    def _run_loop(self):
        self.context.push_thread_default()
        try:
            self.loop.run()
        finally:
            self.context.pop_thread_default()

    def _on_error(self, _bus, msg):
        err, debug = msg.parse_error()
        print(f"[GST ERROR] {err}: {debug}")

    def _on_sample(self, appsink, side):
        sample = appsink.emit("pull-sample")
        if sample is None:
            return Gst.FlowReturn.ERROR
        buf = sample.get_buffer()
        ok, map_info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return Gst.FlowReturn.ERROR
        try:
            if len(map_info.data) != self.expected_bytes:
                print(f"[WARN {side}] buffer={len(map_info.data)} != {self.expected_bytes}")
                return Gst.FlowReturn.OK
            frame = np.frombuffer(map_info.data, dtype=np.uint8).reshape((self.h, self.w, 3)).copy()
            if config.ROTATE_180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            with self._lock:
                if side == "left":
                    self._left = frame
                    self.cnt_l += 1
                else:
                    self._right = frame
                    self.cnt_r += 1
        finally:
            buf.unmap(map_info)
        return Gst.FlowReturn.OK

    def start(self):
        ret = self.pipeline.set_state(Gst.State.PLAYING)
        if ret == Gst.StateChangeReturn.FAILURE:
            return False
        deadline = time.time() + 6.0
        while time.time() < deadline:
            l, r = self.read()
            if l is not None and r is not None:
                print(f"[INFO] Kamera aktif (L={self.cnt_l}, R={self.cnt_r})")
                return True
            time.sleep(0.05)
        print(f"[WARN] Timeout frame (L={self.cnt_l}, R={self.cnt_r})")
        return False

    def read(self):
        with self._lock:
            l = self._left.copy() if self._left is not None else None
            r = self._right.copy() if self._right is not None else None
            return l, r

    def stop(self):
        self.pipeline.set_state(Gst.State.NULL)
        self.pipeline.get_state(3 * Gst.SECOND)
        if self.loop.is_running():
            self.loop.quit()


def main():
    cam = DualCamCalibReader()
    if not cam.start():
        print("[ERROR] Kamera stereo gagal start. Jalankan: sudo systemctl restart nvargus-daemon")
        cam.stop()
        return

    objp = np.zeros((CHESSBOARD_SIZE[0] * CHESSBOARD_SIZE[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0 : CHESSBOARD_SIZE[0], 0 : CHESSBOARD_SIZE[1]].T.reshape(-1, 2)
    objp *= SQUARE_SIZE_M

    objpoints = []
    imgpoints_l = []
    imgpoints_r = []

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    flags_cb = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE

    win = "Stereo Calibration (SPASI: Simpan Pair | C: Hitung Kalibrasi | Q: Batal)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 360)

    print("Arahkan papan catur agar terdeteksi di KEDUA kamera (L:OK & R:OK).")
    print("Tekan SPASI untuk menangkap pasangan sudut, lalu tekan 'C' setelah >= 15 pasang.")

    try:
        while True:
            frame_l, frame_r = cam.read()
            if frame_l is None or frame_r is None:
                time.sleep(0.02)
                continue

            gray_l = cv2.cvtColor(frame_l, cv2.COLOR_BGR2GRAY)
            gray_r = cv2.cvtColor(frame_r, cv2.COLOR_BGR2GRAY)

            found_l, corners_l = cv2.findChessboardCorners(gray_l, CHESSBOARD_SIZE, flags_cb)
            found_r, corners_r = cv2.findChessboardCorners(gray_r, CHESSBOARD_SIZE, flags_cb)

            vis_l = frame_l.copy()
            vis_r = frame_r.copy()

            if found_l:
                corners_l = cv2.cornerSubPix(gray_l, corners_l, (11, 11), (-1, -1), criteria)
                cv2.drawChessboardCorners(vis_l, CHESSBOARD_SIZE, corners_l, found_l)
            if found_r:
                corners_r = cv2.cornerSubPix(gray_r, corners_r, (11, 11), (-1, -1), criteria)
                cv2.drawChessboardCorners(vis_r, CHESSBOARD_SIZE, corners_r, found_r)

            both_ok = found_l and found_r
            status_txt = f"Pairs: {len(objpoints)}/{TARGET_PAIRS} | L:{'OK' if found_l else 'NO'} R:{'OK' if found_r else 'NO'}"
            color = (0, 255, 0) if both_ok else (0, 165, 255)

            vis = cv2.resize(np.hstack((vis_l, vis_r)), (1280, 360))
            cv2.rectangle(vis, (10, 10), (540, 52), (20, 20, 20), -1)
            cv2.putText(vis, status_txt, (20, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.72, color, 2)
            cv2.imshow(win, vis)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord(" ") and both_ok:
                objpoints.append(objp)
                imgpoints_l.append(corners_l)
                imgpoints_r.append(corners_r)
                print(f"[CAPTURED] Pasangan ke-{len(objpoints)} tersimpan.")
            elif key == ord("c") and len(objpoints) >= 10:
                print("Menghitung kalibrasi kamera tunggal & stereo, mohon tunggu...")
                img_size = (config.FRAME_WIDTH, config.FRAME_HEIGHT)

                rms1, K1, D1, _, _ = cv2.calibrateCamera(objpoints, imgpoints_l, img_size, None, None)
                rms2, K2, D2, _, _ = cv2.calibrateCamera(objpoints, imgpoints_r, img_size, None, None)

                rms_stereo, K1, D1, K2, D2, R, T, E, F = cv2.stereoCalibrate(
                    objpoints,
                    imgpoints_l,
                    imgpoints_r,
                    K1,
                    D1,
                    K2,
                    D2,
                    img_size,
                    criteria=criteria,
                    flags=cv2.CALIB_FIX_INTRINSIC,
                )

                R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
                    K1, D1, K2, D2, img_size, R, T, flags=cv2.CALIB_ZERO_DISPARITY, alpha=0
                )

                mapLx, mapLy = cv2.initUndistortRectifyMap(K1, D1, R1, P1, img_size, cv2.CV_32FC1)
                mapRx, mapRy = cv2.initUndistortRectifyMap(K2, D2, R2, P2, img_size, cv2.CV_32FC1)

                print(f"[RESULT] RMS Kiri={rms1:.4f}, RMS Kanan={rms2:.4f}, Stereo RMS={rms_stereo:.4f}")
                print("K1:\n", K1)
                print("K2:\n", K2)
                print("T (m):", T.ravel())
                print("mapLx min/max:", mapLx.min(), mapLx.max())
                print("mapLy min/max:", mapLy.min(), mapLy.max())

                if os.path.exists(config.CALIB_PATH):
                    os.replace(config.CALIB_PATH, config.CALIB_PATH + ".bak")

                np.savez(
                    config.CALIB_PATH,
                    image_size=np.array(img_size, dtype=np.int64),
                    K1=K1,
                    D1=D1,
                    K2=K2,
                    D2=D2,
                    R=R,
                    T=T,
                    E=E,
                    F=F,
                    R1=R1,
                    R2=R2,
                    P1=P1,
                    P2=P2,
                    Q=Q,
                    mapLx=mapLx,
                    mapLy=mapLy,
                    mapRx=mapRx,
                    mapRy=mapRy,
                )
                print(f"[SAVED] Kalibrasi baru tersimpan ke {config.CALIB_PATH}")
                break
    finally:
        cam.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

