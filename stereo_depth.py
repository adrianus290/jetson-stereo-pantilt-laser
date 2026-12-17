import cv2
import numpy as np
import config


class StereoDepthEstimator:
    def __init__(self, calib_path=config.CALIB_PATH):
        data = np.load(calib_path)
        keys = set(data.keys())

        self.K1 = data["K1"]
        self.D1 = data["D1"]
        self.K2 = data["K2"]
        self.D2 = data["D2"]
        self.R = data["R"]
        self.T = data["T"]

        self._img_size = None
        self.R1 = None
        self.R2 = None
        self.P1 = None
        self.P2 = None
        self.Q = None
        self.map1_x = None
        self.map1_y = None
        self.map2_x = None
        self.map2_y = None
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None
        self.baseline = float(np.linalg.norm(self.T))

        self.rect_valid = {"left": 0.0, "right": 0.0}
        self.calibration_ok = False
        self._warned_invalid = {"left": False, "right": False}

        self._has_precomputed_rect = {"R1", "R2", "P1", "P2", "Q"}.issubset(keys)
        self._has_precomputed_maps = {"map1_x", "map1_y", "map2_x", "map2_y"}.issubset(keys)
        if self._has_precomputed_rect:
            self.R1 = data["R1"]
            self.R2 = data["R2"]
            self.P1 = data["P1"]
            self.P2 = data["P2"]
            self.Q = data["Q"]
        if self._has_precomputed_maps:
            self.map1_x = data["map1_x"]
            self.map1_y = data["map1_y"]
            self.map2_x = data["map2_x"]
            self.map2_y = data["map2_y"]

        self._init_rectification((config.FRAME_WIDTH, config.FRAME_HEIGHT))

        sgbm_cfg = config.SGBM_CONFIG
        self.stereo = cv2.StereoSGBM_create(
            minDisparity=sgbm_cfg["minDisparity"],
            numDisparities=sgbm_cfg["numDisparities"],
            blockSize=sgbm_cfg["blockSize"],
            P1=sgbm_cfg["P1"],
            P2=sgbm_cfg["P2"],
            disp12MaxDiff=sgbm_cfg["disp12MaxDiff"],
            uniquenessRatio=sgbm_cfg["uniquenessRatio"],
            speckleWindowSize=sgbm_cfg["speckleWindowSize"],
            speckleRange=sgbm_cfg["speckleRange"],
            preFilterCap=sgbm_cfg["preFilterCap"],
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
        )

    def _init_rectification(self, img_size):
        if self._img_size == img_size and self.map1_x is not None:
            return
        self._img_size = img_size

        if not self._has_precomputed_rect:
            self.R1, self.R2, self.P1, self.P2, self.Q, _, _ = cv2.stereoRectify(
                self.K1,
                self.D1,
                self.K2,
                self.D2,
                img_size,
                self.R,
                self.T,
                flags=cv2.CALIB_ZERO_DISPARITY,
                alpha=0,
            )

        if not self._has_precomputed_maps or self.map1_x.shape[:2] != (img_size[1], img_size[0]):
            self.map1_x, self.map1_y = cv2.initUndistortRectifyMap(
                self.K1, self.D1, self.R1, self.P1, img_size, cv2.CV_32FC1
            )
            self.map2_x, self.map2_y = cv2.initUndistortRectifyMap(
                self.K2, self.D2, self.R2, self.P2, img_size, cv2.CV_32FC1
            )

        self.fx = float(self.K1[0, 0])
        self.fy = float(self.K1[1, 1])
        self.cx = float(self.K1[0, 2])
        self.cy = float(self.K1[1, 2])

        self._assess_calibration()

    @staticmethod
    def _map_in_range_fraction(map_x, map_y):
        h, w = map_x.shape
        mask = (map_x >= 0) & (map_x < w - 1) & (map_y >= 0) & (map_y < h - 1)
        return float(mask.mean())

    def _assess_calibration(self):
        self.rect_valid["left"] = self._map_in_range_fraction(self.map1_x, self.map1_y)
        self.rect_valid["right"] = self._map_in_range_fraction(self.map2_x, self.map2_y)
        self.calibration_ok = min(self.rect_valid.values()) >= 0.5

        if not self.calibration_ok:
            print(
                "[WARN] Kalibrasi stereo tidak konsisten! Map valid: "
                f"kiri={self.rect_valid['left'] * 100:.1f}% "
                f"kanan={self.rect_valid['right'] * 100:.1f}% "
                "(butuh >=50% di kedua sisi)."
            )
            for side in ("left", "right"):
                if self.rect_valid[side] < 0.5:
                    print(
                        f"[WARN] Sisi {side} ditampilkan TANPA rectifikasi. "
                        "Estimasi depth dinonaktifkan sampai stereo_calibration.npz diperbaiki."
                    )

    def rectify(self, frame_left, frame_right):
        h, w = frame_left.shape[:2]
        self._init_rectification((w, h))

        if self.rect_valid["left"] >= 0.5:
            rect_left = cv2.remap(frame_left, self.map1_x, self.map1_y, cv2.INTER_LINEAR)
        else:
            if not self._warned_invalid["left"]:
                print("[WARN] map kiri invalid -> frame kiri dipakai apa adanya (tanpa rectify).")
                self._warned_invalid["left"] = True
            rect_left = frame_left.copy()

        if self.rect_valid["right"] >= 0.5:
            rect_right = cv2.remap(frame_right, self.map2_x, self.map2_y, cv2.INTER_LINEAR)
        else:
            if not self._warned_invalid["right"]:
                print("[WARN] map kanan invalid -> frame kanan dipakai apa adanya (tanpa rectify).")
                self._warned_invalid["right"] = True
            rect_right = frame_right.copy()

        return rect_left, rect_right

    def compute_disparity(self, rect_left, rect_right, roi_v=None):
        gray_l = cv2.cvtColor(rect_left, cv2.COLOR_BGR2GRAY)
        gray_r = cv2.cvtColor(rect_right, cv2.COLOR_BGR2GRAY)
        if roi_v is not None:
            h, w = gray_l.shape
            margin = 40
            y1 = max(0, int(roi_v) - margin)
            y2 = min(h, int(roi_v) + margin)
            disp_sub = self.stereo.compute(gray_l[y1:y2, :], gray_r[y1:y2, :]).astype(np.float32) / 16.0
            disp_raw = np.zeros((h, w), dtype=np.float32)
            disp_raw[y1:y2, :] = disp_sub
            return disp_raw
        disp_raw = self.stereo.compute(gray_l, gray_r).astype(np.float32) / 16.0
        return disp_raw

    def estimate_3d_point(self, disparity_map, u, v):
        h, w = disparity_map.shape
        r = config.ROI_HALF_SIZE
        x1, x2 = max(0, int(u) - r), min(w, int(u) + r + 1)
        y1, y2 = max(0, int(v) - r), min(h, int(v) + r + 1)

        patch = disparity_map[y1:y2, x1:x2]
        # Include 0-disparity (no-texture) and positive, exclude -1 (invalid)
        valid_disp = patch[(patch >= 0) & (patch < 1000)]

        min_pixels = max(1, int(0.1 * patch.size))
        if valid_disp.size < min_pixels:
            # Fallback: use all values if too few valid, replace -1 with 0
            valid_disp = patch.copy()
            valid_disp[patch == -1] = 0

        if valid_disp.size == 0:
            return {"valid": False, "disparity": 0.0, "X": 0.0, "Y": 0.0, "Z": 0.0, "distance": 0.0}

        disp = float(np.median(valid_disp))

        # Minimum disparity floor to avoid divide-by-zero and very large Z
        if disp <= 0:
            disp = 0.5

        # Use Q matrix for proper 3D reconstruction (more accurate than simple formula)
        # Q maps (u, v, disp, 1) -> (X, Y, Z, W), actual Z = Z_proj / W
        point_homogeneous = np.array([u, v, disp, 1.0], dtype=np.float32)
        projected = self.Q @ point_homogeneous
        Z = float(projected[2] / projected[3])
        X = float(projected[0] / projected[3])
        Y = float(projected[1] / projected[3])

        # Jarak = kedalaman Z (sumbu optik). X/Y bisa rusak karena kalibrasi,
        # jadi JANGAN dipakai sqrt(X^2+Y^2+Z^2) -> bikin jarak meledak.
        distance = abs(float(Z))

        if not (config.MIN_VALID_DEPTH_M <= Z <= config.MAX_VALID_DEPTH_M):
            return {"valid": False, "disparity": disp, "X": X, "Y": Y, "Z": Z, "distance": distance}

        return {
            "valid": True,
            "disparity": disp,
            "X": X,
            "Y": Y,
            "Z": Z,
            "distance": distance,
        }

