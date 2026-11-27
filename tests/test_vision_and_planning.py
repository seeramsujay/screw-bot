"""Tests for CCTV tracking, FPV reassembly, two-layer PWH planning, and FastAPI server."""

import cv2
from fastapi.testclient import TestClient
import numpy as np

from dock_server.api.server import create_app
from dock_server.comms.udp_protocol import FMT_FPV_CHUNK
from dock_server.planning.coverage_planner import TwoLayerCoveragePlanner, VehicleFootprint
from dock_server.planning.path_follower import PathFollower
from dock_server.vision.cctv_tracker import CCTVTracker
from dock_server.vision.fpv_detector import FPVFastenerDetector, UDPFrameReassembler
import struct


def test_cctv_tracker_aruco_and_parallax():
    K = np.array([[960.0, 0.0, 640.0], [0.0, 960.0, 360.0], [0.0, 0.0, 1.0]])
    dist = np.zeros(5)
    # 200 px/m homography
    H = np.array([[200.0, 0.0, 100.0], [0.0, 200.0, 100.0], [0.0, 0.0, 1.0]])

    tracker = CCTVTracker(
        camera_matrix=K,
        dist_coeffs=dist,
        homography_floor_to_px=H,
        camera_height_m=3.5,
        camera_nadir_xy_m=(0.0, 0.0),
        tag_height_m=0.095,
        whitelisted_tag_id=7,
        nominal_tag_area_px=10000.0,
    )

    canvas = np.full((720, 1280, 3), 240, dtype=np.uint8)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = cv2.aruco.generateImageMarker(aruco_dict, 7, 100)
    marker_bgr = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
    # Center at (500, 500) -> apparent world (2.0, 2.0)
    canvas[450:550, 450:550] = marker_bgr

    det = tracker.detect_rover(canvas, t_cap_s=1.0)
    assert det is not None
    assert det.tag_id == 7
    expected_scale = 1.0 - (0.095 / 3.5)
    assert abs(det.x_m - 2.0 * expected_scale) < 0.03
    assert abs(det.y_m - 2.0 * expected_scale) < 0.03


def test_fpv_udp_reassembler_and_detector():
    img = np.full((240, 320, 3), 40, dtype=np.uint8)
    cv2.rectangle(img, (140, 100), (190, 118), (220, 220, 220), -1)
    ok, enc = cv2.imencode(".jpg", img)
    assert ok
    payload = enc.tobytes()

    reassembler = UDPFrameReassembler()
    chunk_size = 512
    total = (len(payload) + chunk_size - 1) // chunk_size
    decoded = None
    for idx in range(total):
        chunk = payload[idx * chunk_size : (idx + 1) * chunk_size]
        pkt = struct.pack(FMT_FPV_CHUNK, 1, idx, total) + chunk
        decoded = reassembler.push_packet(pkt)

    assert decoded is not None
    detector = FPVFastenerDetector(model_path=None)
    boxes = detector.detect(decoded)
    assert len(boxes) >= 1


def test_two_layer_planner_and_bumper_replan():
    planner = TwoLayerCoveragePlanner(bay_bounds_m=(0.0, 0.0, 6.0, 4.0))
    planner.add_vehicle(VehicleFootprint("Bay_1_Sedan", center_x_m=3.1, center_y_m=2.0))
    plan1 = planner.plan()
    assert len(plan1.hard_obstacles) == 4
    assert len(plan1.undercarriage_zones) == 1
    assert len(plan1.waypoints) > 20
    assert "Under_Chassis" in planner.resolve_zone_label(3.1, 2.0)

    planner.add_bumper_obstacle(3.1, 2.0, 0.0)
    plan2 = planner.plan()
    assert len(plan2.hard_obstacles) >= 4

    follower = PathFollower()
    follower.set_waypoints(plan2.waypoints)
    v, w = follower.compute_command(0.3, 0.3, 0.0, fpv_target_rel_xy=(0.25, 0.05))
    assert v >= 0.0
    assert abs(w) <= follower.max_omega_rads


def test_fastapi_server_and_demo_run(tmp_path):
    app = create_app(db_path=tmp_path / "api_test.db")
    client = TestClient(app)

    assert client.get("/api/health").status_code == 200
    assert client.get("/api/plan").status_code == 200

    res = client.post("/api/sim/demo_run?steps=60")
    assert res.status_code == 200
    data = res.json()
    assert data["logged_events"] >= 2

    ev_res = client.get("/api/events")
    assert ev_res.status_code == 200
    assert ev_res.json()["count"] >= 2
