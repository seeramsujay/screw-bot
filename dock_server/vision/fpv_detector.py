"""Onboard FPV UDP MJPEG reassembler and fastener detector (YOLO / classical fallback)."""

from dataclasses import dataclass
import time
from typing import Dict, List, Optional, Tuple
import cv2
import numpy as np

from dock_server.comms.udp_protocol import unpack_fpv_chunk


@dataclass
class FPVBoxDetection:
    visual_class: str
    confidence: float
    bbox_xyxy: Tuple[int, int, int, int]
    floor_rel_xy_m: Tuple[float, float]


class UDPFrameReassembler:
    """Reassembles 512B UDP chunks into complete JPEG images."""

    def __init__(self, stale_timeout_s: float = 0.25) -> None:
        self.stale_timeout_s = stale_timeout_s
        self._frames: Dict[int, Tuple[float, int, Dict[int, bytes]]] = {}

    def push_packet(self, raw: bytes) -> Optional[np.ndarray]:
        parsed = unpack_fpv_chunk(raw)
        if parsed is None:
            return None
        frame_id, chunk_idx, total_chunks, payload = parsed
        if total_chunks == 0 or chunk_idx >= total_chunks:
            return None

        now = time.monotonic()
        stale_ids = [fid for fid, (ts, _, _) in self._frames.items() if now - ts > self.stale_timeout_s]
        for fid in stale_ids:
            del self._frames[fid]

        if frame_id not in self._frames:
            self._frames[frame_id] = (now, total_chunks, {})
        _, expected, chunks = self._frames[frame_id]
        chunks[chunk_idx] = payload

        if len(chunks) == expected:
            jpeg_bytes = b"".join(chunks[i] for i in range(expected))
            del self._frames[frame_id]
            arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
            return cv2.imdecode(arr, cv2.IMREAD_COLOR)
        return None


class FPVFastenerDetector:
    """Detects Bolts, Screws, Nuts, and Washers ahead of the magnetic drum."""

    CLASS_NAMES = ("Bolt", "Screw", "Nut", "Washer")

    def __init__(
        self,
        model_path: Optional[str] = None,
        conf_threshold: float = 0.35,
        fov_forward_m: Tuple[float, float] = (0.12, 0.45),
        fov_lateral_m: float = 0.26,
    ) -> None:
        self.conf_threshold = conf_threshold
        self.fov_forward_m = fov_forward_m
        self.fov_lateral_m = fov_lateral_m
        self.yolo_model = None

        if model_path:
            try:
                from ultralytics import YOLO
                self.yolo_model = YOLO(model_path)
            except Exception:
                self.yolo_model = None

    def _project_pixel_to_rover_floor(self, u: float, v: float, w: int, h: int) -> Tuple[float, float]:
        """Map downward-angled FPV image bottom-center point (u, v) to rover-frame (x_f, y_f) meters."""
        x_near, x_far = self.fov_forward_m
        # v = h is nearest to drum, v = 0 is farthest ahead
        norm_v = max(0.0, min(1.0, 1.0 - (v / max(1, h))))
        x_f = x_near + norm_v * (x_far - x_near)
        # u = 0 is left (+y), u = w is right (-y)
        norm_u = (0.5 - (u / max(1, w)))
        y_f = norm_u * self.fov_lateral_m
        return x_f, y_f

    def detect(self, frame_bgr: np.ndarray) -> List[FPVBoxDetection]:
        h, w = frame_bgr.shape[:2]
        if self.yolo_model is not None:
            results = self.yolo_model.predict(frame_bgr, conf=self.conf_threshold, verbose=False)
            detections: List[FPVBoxDetection] = []
            for res in results:
                if res.boxes is None:
                    continue
                for box in res.boxes:
                    x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                    conf = float(box.conf[0])
                    cls_id = int(box.cls[0])
                    cls_name = (
                        self.CLASS_NAMES[cls_id]
                        if 0 <= cls_id < len(self.CLASS_NAMES)
                        else "Bolt"
                    )
                    rel_xy = self._project_pixel_to_rover_floor(0.5 * (x1 + x2), float(y2), w, h)
                    detections.append(FPVBoxDetection(cls_name, conf, (x1, y1, x2, y2), rel_xy))
            return detections

        # Classical metallic specular + edge contour fallback for bench/sim without weights
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blurred, 60, 160)
        dilated = cv2.dilate(edges, np.ones((3, 3), np.uint8), iterations=1)
        contours, _ = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detections = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < 60 or area > 0.25 * w * h:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            aspect = max(bw, bh) / max(1.0, min(bw, bh))
            cls_name = "Bolt" if aspect > 1.8 else "Nut"
            rel_xy = self._project_pixel_to_rover_floor(x + 0.5 * bw, float(y + bh), w, h)
            detections.append(
                FPVBoxDetection(cls_name, 0.55, (x, y, x + bw, y + bh), rel_xy)
            )
        return detections
