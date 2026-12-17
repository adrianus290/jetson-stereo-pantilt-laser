import os

import csv

import time

import signal

import threading

import cv2

import gi

import numpy as np

 

gi.require_version("Gst", "1.0")

from gi.repository import Gst, GLib

 

import config

from stereo_depth import StereoDepthEstimator

from detector import ColorTargetDetector

from kinematics import PanTiltKinematicsController

 

 

class CombinedStereoGstReader:

    def __init__(

        self,

        left_sensor=config.LEFT_SENSOR_ID,

        right_sensor=config.RIGHT_SENSOR_ID,

        out_width=config.FRAME_WIDTH,

        out_height=config.FRAME_HEIGHT,

        profiles=config.CAPTURE_PROFILES,

        rotate_180=config.ROTATE_180,

        preview=False,

        preview_size=(960, 540),

    ):

        self.left_sensor = left_sensor

        self.right_sensor = right_sensor

        self.out_width = out_width

        self.out_height = out_height

        self.profiles = profiles

        self.rotate_180 = rotate_180

        self.preview = preview

        self.preview_size = preview_size

        self.active_profile = None

        # I420 memiliki ukuran tepat width * height * 3 // 2 byte

        self.i420_rows = (out_height * 3) // 2

        self.expected_bytes = out_width * self.i420_rows

 

        self._lock = threading.Lock()

        self._latest_left = None

        self._latest_right = None

        self.left_frames_count = 0

        self.right_frames_count = 0

        self.last_error = ""

 

        self._stop_event = threading.Event()

        self._pipelines = {}

        self._sinks = {}

        self._threads = []

 

        Gst.init(None)

 

    def _build_pipelines(self, profile):

        pipelines = {}

        sinks = {}

        pw, ph = self.preview_size

        # Dua sumber tidak boleh digabung dalam satu rantai linear.

        # Setiap kamera dibuatkan pipeline + appsink sendiri.

        for side, sensor_id in (("left", self.left_sensor), ("right", self.right_sensor)):

            src = (

                f"nvarguscamerasrc sensor-id={sensor_id} sensor-mode={profile['sensor_mode']} ! "

                f"video/x-raw(memory:NVMM),width={profile['width']},height={profile['height']},"

                f"framerate={profile['fps']}/1,format=NV12"

            )

            cap = (

                f"nvvidconv ! video/x-raw,width={self.out_width},height={self.out_height},format=I420 ! "

                f"appsink name=sink_{side} emit-signals=false drop=true max-buffers=1 sync=false"

            )

            if self.preview:

                x = 0 if side == "left" else pw

                flip = " flip-method=2" if self.rotate_180 else ""

                pipe_str = (

                    f"{src} ! tee name=t_{side} "

                    f"t_{side}. ! queue ! nvvidconv{flip} ! "

                    f"video/x-raw(memory:NVMM),width={pw},height={ph} ! "

                    f"nv3dsink sync=false window-x={x} window-y=0 "

                    f"window-width={pw} window-height={ph} "

                    f"t_{side}. ! queue ! {cap}"

                )

            else:

                pipe_str = f"{src} ! {cap}"

 

            pipeline = Gst.parse_launch(pipe_str)

            sink = pipeline.get_by_name(f"sink_{side}")

            if sink is None:

                raise RuntimeError(f"Gagal mengambil appsink untuk kamera {side}.")

            pipelines[side] = pipeline

            sinks[side] = sink

        return pipelines, sinks

 

    def _run_pipeline(self, side):

        pipeline = self._pipelines[side]

        sink = self._sinks[side]

        bus = pipeline.get_bus()

 

        while not self._stop_event.is_set():

            msg = bus.pop_filtered(Gst.MessageType.ERROR)

            if msg is not None:

                err, debug = msg.parse_error()

                self.last_error = f"[{side.upper()}] {err}"

                print(f"[GST ERROR {side.upper()}] {err}: {debug}")

 

            sample = sink.emit("try-pull-sample", 10 * Gst.MSECOND)

            if sample is None:

                continue

            self._handle_sample(side, sample)

 

    def _handle_sample(self, side, sample):

        buf = sample.get_buffer()

        ok, map_info = buf.map(Gst.MapFlags.READ)

        if not ok:

            return

 

        try:

            actual_bytes = len(map_info.data)

            if actual_bytes < self.expected_bytes:

                print(f"[WARN {side}] Buffer terlalu kecil: {actual_bytes} < {self.expected_bytes}")

                return

 

            yuv = np.frombuffer(map_info.data, dtype=np.uint8, count=self.expected_bytes).reshape(

                (self.i420_rows, self.out_width)

            )

            frame = cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_I420)

            if self.rotate_180:

                frame = cv2.rotate(frame, cv2.ROTATE_180)

 

            with self._lock:

                if side == "left":

                    self._latest_left = frame

                    self.left_frames_count += 1

                else:

                    self._latest_right = frame

                    self.right_frames_count += 1

        except Exception as exc:

            print(f"[ERR {side}] {exc}")

        finally:

            buf.unmap(map_info)

 

    def _try_start_profile(self, profile):

        self._stop_event.clear()

        self.last_error = ""

        with self._lock:

            self._latest_left = None

            self._latest_right = None

            self.left_frames_count = 0

            self.right_frames_count = 0

 

        self._pipelines, self._sinks = self._build_pipelines(profile)

 

        for side, pipeline in self._pipelines.items():

            ret = pipeline.set_state(Gst.State.PLAYING)

            if ret == Gst.StateChangeReturn.FAILURE:

                print(f"[ERROR] Pipeline kamera {side} gagal masuk PLAYING.")

                return False

 

        for side in self._pipelines:

            t = threading.Thread(target=self._run_pipeline, args=(side,), daemon=True)

            t.start()

            self._threads.append(t)

 

        deadline = time.time() + 8.0

        while time.time() < deadline:

            left, right, cnt_l, cnt_r = self.read()

            if left is not None and right is not None:

                return True

            time.sleep(0.05)

 

        _, _, cnt_l, cnt_r = self.read()

        print(

            f"[WARN] Profil sensor-mode={profile['sensor_mode']} "

            f"{profile['width']}x{profile['height']}@{profile['fps']} gagal (L={cnt_l}, R={cnt_r})"

        )

        return False

 

    def start(self):

        for profile in self.profiles:

            print(

                f"[INFO] Mencoba kamera: sensor-mode={profile['sensor_mode']} "

                f"{profile['width']}x{profile['height']}@{profile['fps']}fps"

            )

            if self._try_start_profile(profile):

                self.active_profile = profile

                print(

                    f"[INFO] Kedua kamera stereo aktif via sensor-mode={profile['sensor_mode']} "

                    f"(L={self.left_frames_count}, R={self.right_frames_count})"

                )

                return True

            self._teardown()

 

        print("[ERROR] Semua profil kamera gagal aktif.")

        return False

 

    def read(self):

        with self._lock:

            left = self._latest_left

            right = self._latest_right

            return left, right, self.left_frames_count, self.right_frames_count

 

    def _teardown(self):

        self._stop_event.set()

        for pipeline in self._pipelines.values():

            try:

                pipeline.set_state(Gst.State.NULL)

                pipeline.get_state(5 * Gst.SECOND)

            except Exception:

                pass

        for t in self._threads:

            t.join(timeout=2.0)

        self._threads.clear()

        self._pipelines.clear()

        self._sinks.clear()

 

    def stop(self):

        self._teardown()

 

 

def init_csv_logger():

    os.makedirs(config.RESULTS_DIR, exist_ok=True)

    csv_path = os.path.join(config.RESULTS_DIR, "pengujian_uas_log.csv")

    file_exists = os.path.exists(csv_path)

    f = open(csv_path, mode="a", newline="", encoding="utf-8")

    writer = csv.writer(f)

    if not file_exists:

        writer.writerow([

            "timestamp",

            "target_label",

            "u_px",

            "v_px",

            "disparity_px",

            "X_m",

            "Y_m",

            "Z_m",

            "distance_cm",

            "pan_deg",

            "tilt_deg",

            "response_ms",

            "status",

        ])

    return f, writer

 

 

def format_display(frame_l, frame_r, cnt_l, cnt_r, err_msg=""):

    w, h = config.FRAME_WIDTH, config.FRAME_HEIGHT

    left_img = frame_l if frame_l is not None else np.zeros((h, w, 3), dtype=np.uint8)

    right_img = frame_r if frame_r is not None else np.zeros((h, w, 3), dtype=np.uint8)

 

    if frame_l is None:

        cv2.putText(

            left_img,

            f"CAM {config.LEFT_SENSOR_ID} NO FRAME (cnt={cnt_l})",

            (40, 280),

            cv2.FONT_HERSHEY_SIMPLEX,

            0.85,

            (0, 180, 255),

            2,

        )

    if frame_r is None:

        cv2.putText(

            right_img,

            f"CAM {config.RIGHT_SENSOR_ID} NO FRAME (cnt={cnt_r})",

            (40, 280),

            cv2.FONT_HERSHEY_SIMPLEX,

            0.85,

            (0, 180, 255),

            2,

        )

    if err_msg:

        cv2.putText(

            right_img,

            err_msg[:65],

            (40, 330),

            cv2.FONT_HERSHEY_SIMPLEX,

            0.65,

            (0, 0, 255),

            2,

        )

 

    if config.SHOW_STEREO_PAIR:

        combined = np.hstack((left_img, right_img))

        return cv2.resize(combined, (1280, 360), interpolation=cv2.INTER_LINEAR)

 

    active_single = left_img if frame_l is not None else right_img

    return cv2.resize(active_single, (960, 540), interpolation=cv2.INTER_LINEAR)

 

 

def main():

    depth_estimator = StereoDepthEstimator()

    detector = ColorTargetDetector()

    controller = PanTiltKinematicsController()

    camera = CombinedStereoGstReader()

 

    running = True

 

    def _handle_sigint(signum, frame):

        nonlocal running

        running = False

 

    signal.signal(signal.SIGINT, _handle_sigint)

    signal.signal(signal.SIGTERM, _handle_sigint)

 

    if not camera.start():

        _, _, cnt_l, cnt_r = camera.read()

        print(f"[ERROR] Gagal sinkronisasi kamera stereo (L={cnt_l}, R={cnt_r}).")

        camera.stop()

        controller.cleanup()

        return

 

    log_file, csv_writer = init_csv_logger()

    missing_counter = 0

    last_valid_dist_cm = 0.0

    forced_label = None

    last_metrics = {

        "label": "-",

        "u": 0,

        "v": 0,

        "disp": 0.0,

        "X": 0.0,

        "Y": 0.0,

        "Z": 0.0,

        "dist_cm": 0.0,

        "pan": controller.current_pan,

        "tilt": controller.current_tilt,

        "resp_ms": 0.0,

        "status": "SAFE_STATE (INIT)",

    }

 

    win_name = "UAS Stereo Vision - Pan-Tilt Pointing"

    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)

    cv2.resizeWindow(win_name, 1280, 360 if config.SHOW_STEREO_PAIR else 540)

 

    print("Sistem UAS Stereo Pointing berjalan. Tekan 'S' simpan log/foto, 'Q' keluar.")

 

    try:

        while running:

            t_start = time.time()

            frame_l, frame_r, cnt_l, cnt_r = camera.read()

            if cnt_l == 0 or cnt_r == 0:
                print(f"[STATUS] Frame missing - L:{cnt_l} R:{cnt_r}")

 

            if frame_l is None or frame_r is None:

                controller.enter_safe_state()

                last_metrics["status"] = f"SAFE_STATE (WAIT_CAM L:{cnt_l} R:{cnt_r})"

                vis = format_display(frame_l, frame_r, cnt_l, cnt_r, camera.last_error)

            else:

                rect_l, rect_r = depth_estimator.rectify(frame_l, frame_r)

 

                detections, active_target = detector.detect(rect_l)

                if forced_label is not None:

                    matched = [d for d in detections if d["label"] == forced_label]

                    active_target = matched[0] if matched else None

 

                if active_target is None:

                    missing_counter += 1

                    if missing_counter >= config.MAX_MISSING_FRAMES:

                        controller.enter_safe_state()

                    last_metrics["label"] = "-"

                    last_metrics["status"] = "SAFE_STATE (NO_TARGET)"

                else:

                    disp_map = depth_estimator.compute_disparity(rect_l, rect_r, roi_v=active_target["v"])

                    pt3d = depth_estimator.estimate_3d_point(disp_map, active_target["u"], active_target["v"])

 

                    if not pt3d["valid"]:

                        # Depth invalid, TAPI objek terdeteksi -> tetap arahkan laser
                        # ke titik tengah bounding box (aim tidak butuh depth).
                        bx, by, bw, bh = active_target["bbox"]

                        center_u = bx + bw / 2.0

                        center_v = by + bh / 2.0

                        pan_deg, tilt_deg = controller.compute_angles_from_pixel(center_u, center_v)

                        controller.move_to(pan_deg, tilt_deg, pointer_on=True)

                        missing_counter = 0

                        last_metrics["label"] = active_target["label"]

                        last_metrics["u"] = center_u

                        last_metrics["v"] = center_v

                        last_metrics["pan"] = pan_deg

                        last_metrics["tilt"] = tilt_deg

                        # Depth invalid -> pakai jarak valid terakhir agar tidak meledak.
                        last_metrics["dist_cm"] = last_valid_dist_cm

                        last_metrics["status"] = "TRACKING (DEPTH INVALID)"

                    else:

                        missing_counter = 0

                        # Ambil titik tengah bounding box objek:
                        # center_x = x + w/2 , center_y = y + h/2
                        bx, by, bw, bh = active_target["bbox"]
                        center_u = bx + bw / 2.0
                        center_v = by + bh / 2.0

                        pan_deg, tilt_deg = controller.compute_angles_from_pixel(center_u, center_v)

                        controller.move_to(pan_deg, tilt_deg, pointer_on=True)

                        resp_ms = (time.time() - t_start) * 1000.0

                        dist_cm = abs(pt3d["Z"]) * 100.0 * float(getattr(config, "DISTANCE_SCALE", 1.0))

                        last_valid_dist_cm = dist_cm


 

                        last_metrics = {

                            "label": active_target["label"],

                            "u": active_target["u"],

                            "v": active_target["v"],

                            "disp": pt3d["disparity"],

                            "X": pt3d["X"],

                            "Y": pt3d["Y"],

                            "Z": pt3d["Z"],

                            "dist_cm": dist_cm,

                            "pan": pan_deg,

                            "tilt": tilt_deg,

                            "resp_ms": resp_ms,

                            "status": "TRACKING & POINTING",

                        }

 

                det_vis = detector.draw_detections(rect_l, detections, active_target)

                vis = format_display(det_vis, rect_r, cnt_l, cnt_r, camera.last_error)

 

            is_tracking = last_metrics["status"].startswith("TRACKING")

            status_color = (0, 255, 0) if is_tracking else (0, 0, 255)

 

            sub_box = vis[10:195, 10:520]

            bg_box = np.full_like(sub_box, (20, 20, 20))

            cv2.addWeighted(bg_box, 0.4, sub_box, 0.6, 0, dst=vis[10:195, 10:520])

            lines = [

                f"STATUS   : {last_metrics['status']}",

                f"TARGET   : {last_metrics['label']} (Mode: {forced_label or 'AUTO'})",

                f"3D (X,Y,Z): ({last_metrics['X']:+.3f}, {last_metrics['Y']:+.3f}, {last_metrics['Z']:.3f}) m",

                f"JARAK    : {last_metrics['dist_cm']:.1f} cm | Disp: {last_metrics['disp']:.1f} px",

                f"PAN/TILT : Pan={last_metrics['pan']:.1f} deg | Tilt={last_metrics['tilt']:.1f} deg",

                f"POINTER  : {'ON' if controller.pointer_active else 'OFF'} | Resp: {last_metrics['resp_ms']:.1f} ms",

            ]

            for idx, text in enumerate(lines):

                color = status_color if idx == 0 else (240, 240, 240)

                cv2.putText(vis, text, (18, 34 + idx * 26), cv2.FONT_HERSHEY_SIMPLEX, 0.56, color, 2)

 

            cv2.imshow(win_name, vis)

            key = cv2.waitKey(1) & 0xFF

 

            if key == ord("q"):

                break

            elif key == ord("0"):

                forced_label = None

            elif key == ord("1"):

                forced_label = "MERAH"

            elif key == ord("2"):

                forced_label = "HIJAU"

            elif key == ord("3"):

                forced_label = "KUNING"

            elif key in (ord("s"), ord(" ")):

                ts = time.strftime("%Y%m%d_%H%M%S")

                img_path = os.path.join(config.RESULTS_DIR, f"capture_{ts}.png")

                cv2.imwrite(img_path, vis)

                csv_writer.writerow([

                    ts,

                    last_metrics["label"],

                    last_metrics["u"],

                    last_metrics["v"],

                    round(last_metrics["disp"], 2),

                    round(last_metrics["X"], 4),

                    round(last_metrics["Y"], 4),

                    round(last_metrics["Z"], 4),

                    round(last_metrics["dist_cm"], 2),

                    round(last_metrics["pan"], 2),

                    round(last_metrics["tilt"], 2),

                    round(last_metrics["resp_ms"], 1),

                    last_metrics["status"],

                ])

                log_file.flush()

                print(f"[SAVED] {img_path} & baris log ke pengujian_uas_log.csv")

 

    finally:

        camera.stop()

        controller.cleanup()

        log_file.close()

        cv2.destroyAllWindows()

 

 

if __name__ == "__main__":

    main()
