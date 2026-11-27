"""Tests for Ring-Buffer DC-EKF occlusion bridging and Spatial Provenance Engine."""

import math
import numpy as np

from dock_server.estimation.dc_ekf import DelayCompensatedEKF
from dock_server.estimation.provenance import FPVFloorDetection, ProvenanceEngine


def test_dc_ekf_delayed_update_and_occlusion_drift():
    ekf = DelayCompensatedEKF(initial_state=[1.0, 1.0, 0.0, 0.0])
    dt = 0.02
    v = 0.25

    # 1. Open floor run for 1.0s with delayed CCTV measurements (200 ms lag)
    for step in range(50):
        t = step * dt
        ekf.predict(t, v * dt, 0.0, dt, occluded=False)
        if step >= 10 and step % 5 == 0:
            t_cap = t - 0.20
            true_x_cap = 1.0 + v * t_cap
            ekf.update_cctv(t_cap, np.array([true_x_cap, 1.0, 0.0]))

    # 2. Under-vehicle 2.5m blind run (10s at 0.25 m/s) with realistic 1.5% slip + 0.3 deg/s gyro noise
    for step in range(50, 550):
        t = step * dt
        ekf.predict(t, (v * 0.985) * dt, 0.002, dt, occluded=True)

    true_x_exit = 1.0 + v * (549 * dt)
    err_exit = math.hypot(ekf.x[0] - true_x_exit, ekf.x[1] - 1.0)
    # Phase 2 Validation Gate: <= 80 mm drift across 2.5m occlusion
    assert err_exit <= 0.080

    # 3. Partial tag clipping at bumper edge must be rejected
    assert ekf.update_cctv(549 * dt, np.array([true_x_exit, 1.0, 0.0]), area_ratio=0.60) is False

    # 4. Mahalanobis outlier must be rejected
    assert ekf.update_cctv(549 * dt, np.array([true_x_exit + 3.0, 5.0, 0.0])) is False

    # 5. Valid re-acquisition must be accepted
    assert ekf.update_cctv(549 * dt, np.array([true_x_exit, 1.0, 0.0])) is True


def test_provenance_transit_lag_back_projection(tmp_path):
    db_file = tmp_path / "prov_test.db"
    ekf = DelayCompensatedEKF(initial_state=[0.0, 0.0, 0.0, 0.0])
    dt = 0.02
    v = 0.25

    for step in range(150):
        t = step * dt
        ekf.predict(t, v * dt, 0.0, dt, occluded=False)

    prov = ProvenanceEngine(db_path=db_file, drum_lever_arm_m=0.115, transit_lag_s={2: 0.78})
    t_drop = 2.50
    t_pickup = t_drop - 0.78
    expected_x = v * t_pickup + 0.115

    prov.add_fpv_detection(FPVFloorDetection(t_s=t_pickup - 0.05, x_m=expected_x, y_m=0.01, visual_class="Bolt", confidence=0.92))
    rec = prov.record_bin_drop(bin_id=2, t_drop_s=t_drop, ekf=ekf, session_id="s1")

    assert rec.size_bin == "Medium_M5_M6"
    assert rec.visual_class == "Bolt"
    assert abs(rec.pickup_x_m - expected_x) <= 0.015
    assert len(prov.query_events(session_id="s1", size_bin="Medium_M5_M6")) == 1
    prov.close()
