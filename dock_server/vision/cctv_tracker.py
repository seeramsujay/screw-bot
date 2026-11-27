"""Ceiling CCTV tracker: undistortion, homography, parallax correction & car segmentation."""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple
import cv2
import numpy as np


@dataclass
class TagPoseDetection:
    tag_id: int
    x_m: float
    y_m: float
    theta_rad: float
    area_ratio: float
    t_cap_s: float


class CCTVTracker:
    """Tracks rover fiducial pose and segments vehicles on an overhead 1080p CCTV feed."""

    def __init__(
        self,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
        homography_floor_to_px: np.ndarray,
        camera_height_m: float = 3.5,
        camera_nadir_xy_m: Tuple[float, float] = (3.0, 2.0),
        tag_height_m: float = 0.095,
        whitelisted_tag_id: int = 7,
        nominal_tag_area_px: float = 1600.0,
    ) -> None:
        self.K = np.asarray(camera_matrix, dtype=np.float64)
        self.dist = np.asarray(dist_coeffs, dtype=np.float64)
        self.H = np.asarray(homography_floor_to_px, dtype=np.float64)
        self.H_inv = np.linalg.inv(self.H)
        self.camera_height_m = camera_height_m
        self.nadir_x_m, self.nadir_y_m = camera_nadir_xy_m
        self.tag_height_m = tag_height_m
        self.whitelisted_tag_id = whitelisted_tag_id
        self.nominal_tag_area_px = nominal_tag_area_px

        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        params = cv2.aruco.DetectorParameters()
        params.adaptiveThreshWinSizeStep = 1
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, params)

        self.empty_bay_ref: Optional[np.ndarray] = None
        self.mog2 = cv2.createBackgroundSubtractorMOG2(history=200, varThreshold=36, detectShadows=True)

    def set_empty_bay_reference(self, frame_bgr: np.ndarray) -> None:
        self.empty_bay_ref = frame_bgr.copy()

    def _undistort_and_project_corners(self, corners_px: np.ndarray) -> np.ndarray:
        """Undistort 4 tag corners and project onto floor plane with parallax correction."""
        pts = corners_px.reshape(-1, 1, 2).astype(np.float64)
        undist = cv2.undistortPoints(pts, self.K, self.dist, P=self.K).reshape(-1, 2)
        ones = np.ones((undist.shape[0], 1), dtype=np.float64)
        homog = np.hstack([undist, ones])
        floor_h = (self.H_inv @ homog.T).T
        floor_xy = floor_h[:, :2] / floor_h[:, 2:3]

        # Tag-height parallax correction
        scale = 1.0 - (self.tag_height_m / self.camera_height_m)
        corrected = np.empty_like(floor_xy)
        corrected[:, 0] = self.nadir_x_m + (floor_xy[:, 0] - self.nadir_x_m) * scale
        corrected[:, 1] = self.nadir_y_m + (floor_xy[:, 1] - self.nadir_y_m) * scale
        return corrected

    def detect_rover(self, frame_bgr: np.ndarray, t_cap_s: float) -> Optional[TagPoseDetection]:
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY) if frame_bgr.ndim == 3 else frame_bgr
        corners_list, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return None

        for corners, tag_id_val in zip(corners_list, ids.flatten()):
            tid = int(tag_id_val)
            if tid != self.whitelisted_tag_id:
                continue
            pts_px = corners[0]
            area_px = float(cv2.contourArea(pts_px.astype(np.float32)))
            area_ratio = area_px / max(1.0, self.nominal_tag_area_px)

            world_corners = self._undistort_and_project_corners(pts_px)
            center = world_corners.mean(axis=0)
            # Heading from top-edge vector (corner 0 -> corner 1) rotated by -90 deg or +X axis
            front_vec = world_corners[1] - world_corners[0]
            theta = math.atan2(float(front_vec[1]), float(front_vec[0]))
            return TagPoseDetection(
                tag_id=tid,
                x_m=float(center[0]),
                y_m=float(center[1]),
                theta_rad=theta,
                area_ratio=area_ratio,
                t_cap_s=t_cap_s,
            )
        return None

    def detect_human_motion(self, frame_bgr: np.ndarray, min_area_px: int = 3500) -> bool:
        """Short-term MOG2 motion check to pause rover when a mechanic walks into bay."""
        fg = self.mog2.apply(frame_bgr, learningRate=0.01)
        _, fg_bin = cv2.threshold(fg, 200, 255, cv2.THRESH_BINARY)
        fg_bin = cv2.morphologyEx(fg_bin, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(fg_bin, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        return any(cv2.contourArea(c) >= min_area_px for c in contours)

    def segment_vehicle_footprint(
        self, frame_bgr: np.ndarray, diff_thresh: int = 30
    ) -> List[Tuple[float, float, float, float]]:
        """Compare against empty_bay_ref to return vehicle bounding boxes (xmin, ymin, xmax, ymax) in meters."""
        if self.empty_bay_ref is None:
            return []
        hsv_cur = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        hsv_ref = cv2.cvtColor(self.empty_bay_ref, cv2.COLOR_BGR2HSV)
        # Chromaticity + value diff with shadow tolerance
        diff = cv2.absdiff(hsv_cur[:, :, 1:], hsv_ref[:, :, 1:])
        mag = np.linalg.norm(diff.astype(np.float32), axis=2)
        mask = (mag > diff_thresh).astype(np.uint8) * 255
        kernel = np.ones((7, 7), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        boxes_m: List[Tuple[float, float, float, float]] = []
        for c in contours:
            if cv2.contourArea(c) < 5000:
                continue
            x, y, w, h = cv2.boundingRect(c)
            corners_px = np.array([[x, y], [x + w, y], [x + w, y + h], [x, y + h]], dtype=np.float64)
            pts = cv2.undistortPoints(corners_px.reshape(-1, 1, 2), self.K, self.dist, P=self.K).reshape(-1, 2)
            homog = np.hstack([pts, np.ones((4, 1))])
            floor_h = (self.H_inv @ homog.T).T
            floor_xy = floor_h[:, :2] / floor_h[:, 2:3]
            boxes_m.append((
                float(floor_xy[:, 0].min()),
                float(floor_xy[:, 1].min()),
                float(floor_xy[:, 0].max()),
                float(floor_xy[:, 1].max()),
            ))
        return boxes_m
