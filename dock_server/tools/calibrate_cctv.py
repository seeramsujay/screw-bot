"""ChArUco intrinsic calibration & planar floor homography CLI."""

import argparse
from pathlib import Path
from typing import List, Tuple
import cv2
import numpy as np
import yaml


def calibrate_intrinsics_from_images(
    image_paths: List[Path],
    squares_x: int = 7,
    squares_y: int = 5,
    square_length_m: float = 0.040,
    marker_length_m: float = 0.028,
) -> Tuple[float, np.ndarray, np.ndarray]:
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard((squares_x, squares_y), square_length_m, marker_length_m, aruco_dict)
    detector = cv2.aruco.CharucoDetector(board)

    all_corners = []
    all_ids = []
    img_size = None

    for path in image_paths:
        img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        img_size = (img.shape[1], img.shape[0])
        charuco_corners, charuco_ids, _, _ = detector.detectBoard(img)
        if charuco_ids is not None and len(charuco_ids) >= 6:
            all_corners.append(charuco_corners)
            all_ids.append(charuco_ids)

    if len(all_corners) < 5 or img_size is None:
        raise RuntimeError("Need at least 5 valid ChArUco frames for intrinsic calibration.")

    rms, K, dist, _, _ = cv2.aruco.calibrateCameraCharuco(
        all_corners, all_ids, board, img_size, None, None
    )
    return float(rms), K, dist


def compute_floor_homography(
    world_points_m: np.ndarray,
    pixel_points: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
) -> np.ndarray:
    pts = pixel_points.reshape(-1, 1, 2).astype(np.float64)
    undist_px = cv2.undistortPoints(pts, K, dist, P=K).reshape(-1, 2)
    H, _ = cv2.findHomography(world_points_m.astype(np.float64), undist_px, cv2.RANSAC, 2.0)
    if H is None:
        raise RuntimeError("Homography estimation failed.")
    return H


def main() -> None:
    parser = argparse.ArgumentParser(description="Screw-Bot Ceiling CCTV Calibration Tool")
    parser.add_argument("--mode", choices=["intrinsics", "homography"], required=True)
    parser.add_argument("--images-dir", type=Path, help="Directory of ChArUco calibration images")
    parser.add_argument("--config-dir", type=Path, default=Path(__file__).resolve().parents[1] / "config")
    args = parser.parse_args()

    if args.mode == "intrinsics":
        if not args.images_dir or not args.images_dir.exists():
            raise SystemExit("--images-dir must point to a valid directory of ChArUco images.")
        imgs = sorted(list(args.images_dir.glob("*.png")) + list(args.images_dir.glob("*.jpg")))
        rms, K, dist = calibrate_intrinsics_from_images(imgs)
        out = {
            "image_width": 1920,
            "image_height": 1080,
            "camera_matrix": K.tolist(),
            "dist_coeffs": dist.flatten().tolist(),
            "reprojection_rms_px": rms,
        }
        out_path = args.config_dir / "camera_intrinsics.yaml"
        out_path.write_text(yaml.safe_dump(out, sort_keys=False), encoding="utf-8")
        print(f"Saved intrinsics to {out_path} (RMS={rms:.3f} px)")
    else:
        print("Homography mode expects interactive/JSON floor-to-pixel correspondences.")


if __name__ == "__main__":
    main()
