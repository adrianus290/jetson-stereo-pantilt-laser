import cv2
import numpy as np
import config


class ColorTargetDetector:
    def __init__(self):
        self.targets = config.COLOR_TARGETS
        self.priority = config.TARGET_PRIORITY
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self.box_colors = {
            "MERAH": (0, 0, 255),
            "HIJAU": (0, 255, 0),
            "KUNING": (0, 255, 255),
        }

    def detect(self, frame_bgr):
        h_orig, w_orig = frame_bgr.shape[:2]
        small_w, small_h = w_orig // 2, h_orig // 2
        frame_small = cv2.resize(frame_bgr, (small_w, small_h), interpolation=cv2.INTER_NEAREST)

        blurred = cv2.GaussianBlur(frame_small, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        detections = []
        for label in self.priority:
            spec = self.targets[label]
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lower, upper in spec["ranges"]:
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))

            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue

            largest = max(contours, key=cv2.contourArea)
            area_small = cv2.contourArea(largest)
            if area_small < (spec["min_area"] / 4.0):
                continue

            x_s, y_s, w_s, h_s = cv2.boundingRect(largest)
            M = cv2.moments(largest)
            if M["m00"] > 0:
                u_s = int(M["m10"] / M["m00"])
                v_s = int(M["m01"] / M["m00"])
            else:
                u_s = x_s + w_s // 2
                v_s = y_s + h_s // 2

            # Skalakan kembali ke koordinat resolusi asli
            u = u_s * 2
            v = v_s * 2
            x = x_s * 2
            y = y_s * 2
            w = w_s * 2
            h = h_s * 2
            area = float(area_small * 4.0)

            detections.append(
                {
                    "label": label,
                    "u": u,
                    "v": v,
                    "bbox": (x, y, w, h),
                    "area": area,
                }
            )

        active_target = detections[0] if detections else None
        return detections, active_target

    def draw_detections(self, frame_bgr, detections, active_target=None):
        vis = frame_bgr.copy()
        for det in detections:
            label = det["label"]
            x, y, w, h = det["bbox"]
            u, v = det["u"], det["v"]
            color = self.box_colors.get(label, (255, 255, 255))
            is_active = active_target is not None and det == active_target

            thickness = 3 if is_active else 1
            cv2.rectangle(vis, (x, y), (x + w, y + h), color, thickness)
            cv2.circle(vis, (u, v), 5, color, -1)
            tag = f"{label} {'[AKTIF]' if is_active else ''}"
            cv2.putText(vis, tag, (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        return vis

