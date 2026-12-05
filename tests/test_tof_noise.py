"""Real-sensor noise: VL53L5CX noise model, floor calibration, and noise-robust grasp verification.

Sensor presets follow DS13754 Rev 13 Table 21 (4x4: +/-4-8 % at 2.7 sigma incl. bias) and bench data
(3-7 mm repeatability at 25-60 cm, 18-30 mm per-unit offsets); see ToFGeometry.noise_*.
"""

import math

import pytest

from dock_server.mission.verification import (EMPTY, STILL, SpotEvidence, VerifyParams, beam_llr,
                                              candidate_offsets, decide, object_range)
from dock_server.perception.tof_scanner import ToFGeometry, ToFScanProcessor
from dock_server.sim.pickup_world import PickupWorld, SimObject, calibrate_world_tof, random_zone_bias

TYPICAL = dict(tof_noise_a_m=0.002, tof_noise_b=0.010, tof_dropout=0.03, tof_outlier=0.002)
PESSIMISTIC = dict(tof_noise_a_m=0.003, tof_noise_b=0.025, tof_dropout=0.08, tof_outlier=0.005)


@pytest.mark.parametrize("noise", [TYPICAL, PESSIMISTIC], ids=["typical", "pessimistic"])
def test_floor_calibration_recovers_offsets_and_noise(noise):
    w = PickupWorld(objects=[], tof_zone_bias_m=random_zone_bias(16, seed=4), **noise)
    geom, cal = calibrate_world_tof(w, seconds=8.0)
    floor_zones = [k for k in range(16) if k not in cal.uncalibrated_zones]
    assert len(floor_zones) == 12                       # top row looks above the horizon
    for k in floor_zones:
        assert abs(cal.zone_offset_m[k] - w.tof_zone_bias_m[k]) < 0.003
    true_ring = noise["tof_noise_a_m"] + noise["tof_noise_b"] * 0.64
    fit_ring = cal.noise_a_m + cal.noise_b * 0.64
    assert abs(fit_ring - true_ring) < 0.25 * true_ring
    assert geom.zone_offset_m == cal.zone_offset_m


def test_object_range_model():
    # beam from (0,0) at 70 mm aimed at floor 0.6 m ahead; a 20 mm tall cap 0.5 m ahead blocks it
    d_floor = math.hypot(0.6, 0.07)
    d = object_range(0, 0, 0.6, 0, d_floor, 0.07, 0.5, 0.0, 0.01, 0.02)
    assert d is not None and d < d_floor - 0.05        # shadowed: cut short by several cm
    assert object_range(0, 0, 0.6, 0, d_floor, 0.07, 0.5, 0.05, 0.01, 0.02) is None   # beam passes beside it
    assert object_range(0, 0, 0.6, 0, d_floor, 0.07, 0.2, 0.0, 0.01, 0.02) is None    # beam passes above it


def test_beam_llr_clipping():
    p = VerifyParams()
    assert beam_llr(0.60, 0.60, 0.50, 0.008, p) == p.llr_clip_neg      # reads floor: strongly "empty"
    assert beam_llr(0.50, 0.60, 0.50, 0.008, p) == p.llr_clip_pos      # reads the object: capped (ghost-safe)
    assert beam_llr(0.60, 0.60, 0.595, 0.008, p) is None                # can't tell 5 mm apart at 8 mm sigma


def _verify_trial(seed, obj, offset, noise, mapped_r=0.012, mapped_h=0.02):
    """The mission's verification on one spot: up to 3 sweeps, candidate grid, thin-object rule."""
    p = VerifyParams()
    w = PickupWorld(objects=[obj] if obj else [], pose=[1.0, 1.0, 0.0], seed=seed, **noise)
    g = w.geom
    tx, ty = 1.0 + g.mount_x_m + g.verify_distance_m(mapped_h), 1.0
    if obj:
        obj.x, obj.y = tx + offset[0], ty + offset[1]
        w._cache_objects()
    cands = candidate_offsets(p)
    ev = SpotEvidence(n_candidates=len(cands), tof_usable=not (obj is not None and obj.height < p.thin_height_m))
    for _ in range(p.max_sweeps):
        proc = ToFScanProcessor(g)
        while not proc.sweep_complete:
            w.step()
            for pkt, t, q in w.poll_tof():
                proc.add_frame(pkt, t, q)
        for h in proc.hits:
            if math.hypot(h.x_m - tx, h.y_m - ty) < 0.08 and h.z_m > max(p.proud_min_m, p.proud_k * h.z_sigma_m):
                ev.proud += 1
                continue
            if math.isnan(h.fx_m):
                continue
            s_f = math.hypot(h.fx_m - h.sx_m, h.fy_m - h.sy_m)
            d_f = math.hypot(s_f, g.mount_height_m)
            for k, (ox, oy) in enumerate(cands):
                d_o = object_range(h.sx_m, h.sy_m, h.fx_m, h.fy_m, d_f, g.mount_height_m, tx + ox, ty + oy, mapped_r, mapped_h)
                if d_o is None:
                    continue
                llr = beam_llr(d_f - h.deficit_m, d_f, d_o, h.sigma_m, p)
                if llr is not None:
                    ev.llr[k] += llr
                    ev.beams[k] += 1
        verdict, _ = decide(ev, p)
        if verdict != "unknown":
            return verdict
    return "unknown"


@pytest.mark.parametrize("offset", [(0.0, 0.0), (0.0, 0.03), (0.03, 0.0)], ids=["on-spot", "nudged-side", "nudged-radial"])
def test_missed_cap_is_never_called_empty_under_pessimistic_noise(offset):
    verdicts = [_verify_trial(s, SimObject(0, 0, 0.010, 0.016, False, "cap"), offset, PESSIMISTIC) for s in range(4)]
    assert EMPTY not in verdicts, verdicts


@pytest.mark.parametrize("noise", [TYPICAL, PESSIMISTIC], ids=["typical", "pessimistic"])
def test_empty_spot_is_confirmed(noise):
    verdicts = [_verify_trial(s, None, (0, 0), noise) for s in range(4)]
    assert verdicts.count(EMPTY) >= 3, verdicts
    assert STILL not in verdicts, verdicts


def test_thin_washer_needs_the_camera():
    """3 mm washers are below ToF resolution: the ToF must never be the one to say "empty"."""
    verdicts = [_verify_trial(s, SimObject(0, 0, 0.012, 0.003, True, "Washer"), (0, 0), TYPICAL) for s in range(3)]
    assert EMPTY not in verdicts


def test_calibration_file_overrides_config(tmp_path, monkeypatch):
    import dock_server.config_loader as cl
    from dock_server.mission.run_pickup import tof_geometry_from_config

    (tmp_path / "tof_calibration.yaml").write_text("zone_offset_m: [" + ", ".join(["0.02"] * 16) + "]\nnoise_a_m: 0.004\nnoise_b: 0.02\n")
    monkeypatch.setattr(cl, "CONFIG_DIR", tmp_path)
    g = tof_geometry_from_config({"tof": {"tilt_deg": 12.0}})
    assert g.zone_offset_m == tuple([0.02] * 16) and g.noise_a_m == 0.004 and g.noise_b == 0.02
    assert tof_geometry_from_config({"tof": {}}, with_calibration=False).zone_offset_m == ()
    assert g.self_occlusion is not None                                          # CAD mask loaded by default
    assert tof_geometry_from_config({"tof": {"self_occlusion": False}}).self_occlusion is None


def test_offsets_are_applied_to_readings():
    g = ToFGeometry(zone_offset_m=tuple([0.03] * 16))
    w = PickupWorld(objects=[], geom=ToFGeometry(), tof_zone_bias_m=tuple([0.03] * 16), tof_dropout=0, tof_outlier=0)
    proc = ToFScanProcessor(g)
    while not proc.sweep_complete:
        w.step()
        for pkt, t, q in w.poll_tof():
            proc.add_frame(pkt, t, q)
    deficits = [h.deficit_m for h in proc.hits if not math.isnan(h.deficit_m)]
    assert abs(sum(deficits) / len(deficits)) < 0.002   # offset removed: bare floor reads as bare floor


def test_drum_self_occlusion_is_dropped_not_mapped():
    """The real drum shadows the head's view past ~+/-80 deg (CAD ray-cast mask). Drum returns must
    never become floor objects, and the forward sector must stay fully clear."""
    from dataclasses import replace

    from dock_server.perception.tof_occlusion import SelfOcclusion

    occ = SelfOcclusion.load()
    assert all(not occ.occluded(a, k) for a in range(-60, 61, 5) for k in range(16))   # forward sector clear
    assert sum(occ.occluded(135.0, k) for k in range(16)) >= 10                          # looking back: mostly drum
    w = PickupWorld(objects=[], self_occlusion=occ, tof_dropout=0, tof_outlier=0)
    g = replace(w.geom, self_occlusion=occ)
    proc = ToFScanProcessor(g)
    while not proc.sweep_complete:      # one full -135..+135 sweep on bare floor
        w.step()
        for pkt, t, q in w.poll_tof():
            proc.add_frame(pkt, t, q)
    assert proc.hits                                   # the clear sector still sees floor
    assert not [h for h in proc.hits if h.is_object]   # the drum never shows up as an object
