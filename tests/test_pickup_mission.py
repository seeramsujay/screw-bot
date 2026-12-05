"""Rotating-ToF perception, semantic world model, DUM-E client and the pickup mission."""

import json
import math
import threading

import pytest

from dock_server.comms.udp_protocol import ToFFramePacket
from dock_server.manipulation.dume_client import DumeArmClient, MockArm, pick_program
from dock_server.mission.pickup_mission import PickupMission
from dock_server.perception.tof_scanner import ObjectCluster, ToFGeometry, ToFScanProcessor
from dock_server.planning.coverage_planner import TwoLayerCoveragePlanner
from dock_server.semantic.world_model import METHOD_ARM, METHOD_DRUM, FloorSemanticMap
from dock_server.sim.pickup_world import PickupWorld, SimArm, SimObject, demo_world

EXPLORE = TwoLayerCoveragePlanner(bay_bounds_m=(0.2, 0.2, 2.8, 2.3), sweep_spacing_m=0.45).plan().waypoints


# --- protocol ----------------------------------------------------------------------
@pytest.mark.parametrize("n", [1, 16, 64])
def test_tof_frame_roundtrip(n):
    pkt = ToFFramePacket(seq=9, rover_timestamp_us=123456789, angle_cdeg=-13500, zones_mm=tuple(range(100, 100 + n)))
    raw = pkt.pack()
    assert len(raw) == 17 + 2 * n + 1
    assert ToFFramePacket.unpack(raw) == pkt
    bad = bytearray(raw)
    bad[18] ^= 0xFF
    assert ToFFramePacket.unpack(bytes(bad)) is None


# --- geometry / clustering -----------------------------------------------------------
def _sweep(world: PickupWorld, proc: ToFScanProcessor):
    world.drive(0.0, 0.0, 0)
    while not proc.sweep_complete:
        world.step()
        for pkt, t, pose in world.poll_tof():
            proc.add_frame(pkt, t, pose)


def test_flat_floor_has_no_objects():
    w = PickupWorld(objects=[], pose=[1.0, 1.0, 0.3])
    proc = ToFScanProcessor(w.geom)
    _sweep(w, proc)
    assert proc.hits, "floor returns expected"
    assert proc.clusters() == []
    # realistic sensor: noise + rare ghost returns; almost every return must still classify as floor
    assert sum(h.is_object for h in proc.hits) <= 0.01 * len(proc.hits)


def test_box_is_located_and_sized():
    box = SimObject(1.45, 1.10, 0.035, 0.040, False, "box")
    w = PickupWorld(objects=[box], pose=[1.0, 1.0, 0.0])
    proc = ToFScanProcessor(w.geom)
    _sweep(w, proc)
    cl = proc.clusters()
    assert len(cl) == 1
    assert math.hypot(cl[0].x_m - box.x, cl[0].y_m - box.y) < 0.025
    assert cl[0].size_class in ("large", "tall")


def test_geometry_band_and_look_distance():
    g = ToFGeometry()
    near, far = g.floor_band_m()
    assert 0.08 < near < far < 1.0
    # a 12 mm object parked at the look distance is above the shallowest floor beam
    look = g.look_distance_m(0.012)
    assert near < look < far


# --- semantic world model ---------------------------------------------------------------
def test_world_model_merges_and_escalates():
    wm = FloorSemanticMap()
    c = ObjectCluster(1.0, 1.0, 0.012, 0.02, 4, 0.0)
    wm.update_from_sweep([c], lambda x, y: True, now_s=0.0)
    wm.update_from_sweep([ObjectCluster(1.02, 0.99, 0.014, 0.02, 4, 1.0)], lambda x, y: True, now_s=1.0)
    assert len(wm.map.objects) == 1, "two sightings 2 cm apart are one object"
    obj = next(iter(wm.map.objects.values()))
    assert obj.attributes["n_obs"] == 2 and obj.attributes["source"] == "tof"

    tgt = wm.next_target((0.0, 0.0), arm_available=True)
    assert tgt.method == METHOD_DRUM and tgt.confirmed
    wm.mark_attempt_failed(tgt.object_id, METHOD_DRUM)
    assert wm.next_target((0.0, 0.0), arm_available=True).method == METHOD_ARM
    assert wm.next_target((0.0, 0.0), arm_available=False) is None


def test_world_model_fpv_label_and_ghost_expiry():
    wm = FloorSemanticMap()
    wm.update_from_fpv([("Bolt", 0.9, 0.5, 0.5)], now_s=0.0)
    obj = next(iter(wm.map.objects.values()))
    assert obj.attributes["label"] == "Bolt" and obj.attributes["material"] == "ferrous"

    tall = ObjectCluster(2.0, 2.0, 0.09, 0.06, 20, 0.0)
    wm.update_from_sweep([tall], lambda x, y: True, now_s=0.0)
    wm.update_from_sweep([tall], lambda x, y: True, now_s=1.0)
    assert len(wm.remaining()) == 2
    for t in (2.0, 3.0):  # tall object vanishes from two stationary sweeps that should see it
        wm.update_from_sweep([], lambda x, y: True, now_s=t)
    labels = sorted(o.attributes["label"] for o in wm.remaining())
    assert labels == ["Bolt"], "fpv-only small object must survive ToF misses"


def test_semantic_map_persists(tmp_path):
    from semantic_mapping_core import SemanticMap

    wm = FloorSemanticMap()
    wm.update_from_fpv([("Nut", 0.8, 1.0, 2.0)], now_s=0.0)
    path = tmp_path / "map.json"
    wm.map.save_to_json(path)
    back = SemanticMap.load_from_json(path)
    assert next(iter(back.objects.values())).attributes["label"] == "Nut"


# --- DUM-E client ------------------------------------------------------------------------------
def test_pick_program_is_rgc1_skill_calls():
    prog = pick_program("front", "right")
    assert 'M98 P"pick_front"' in prog and 'M98 P"place_right"' in prog and prog.strip().endswith("M400")
    with pytest.raises(ValueError):
        pick_program("floor", "right")


def test_dume_client_against_fake_executor():
    from websockets.sync.server import serve

    seen = []

    def handler(ws):
        for raw in ws:
            frame = json.loads(raw)
            seen.append(frame)
            if frame["type"] == "program":
                ws.send(json.dumps({"type": "accepted", "id": frame["id"], "duration_s": 8.5}))
                ws.send(json.dumps({"type": "progress", "id": frame["id"], "line": 2}))
                ws.send(json.dumps({"type": "done", "id": frame["id"], "elapsed_s": 8.4}))

    with serve(handler, "127.0.0.1", 0) as server:
        port = server.socket.getsockname()[1]
        t = threading.Thread(target=server.serve_forever, daemon=True)
        t.start()
        arm = DumeArmClient(f"ws://127.0.0.1:{port}", timeout_s=5.0, heartbeat_s=0.05)
        res = arm.pick_and_stow("front", "right")
        import time
        time.sleep(0.15)
        arm.close()
        server.shutdown()
    assert res.ok and res.duration_s == pytest.approx(8.4)
    programs = [f for f in seen if f["type"] == "program"]
    assert len(programs) == 1 and 'pick_front' in programs[0]["gcode"]
    assert any(f["type"] == "ping" for f in seen), "executor requires heartbeats"


def test_dume_client_reports_fault():
    from websockets.sync.server import serve

    def handler(ws):
        for raw in ws:
            frame = json.loads(raw)
            if frame["type"] == "program":
                ws.send(json.dumps({"type": "fault", "code": "FAULT_SAFETY", "message": "tool below table", "id": frame["id"]}))

    with serve(handler, "127.0.0.1", 0) as server:
        port = server.socket.getsockname()[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        arm = DumeArmClient(f"ws://127.0.0.1:{port}", timeout_s=5.0)
        res = arm.pick_and_stow("front", "right")
        arm.close()
        server.shutdown()
    assert not res.ok and "FAULT_SAFETY" in res.message


# --- end-to-end mission ---------------------------------------------------------------------------
def _run(world, arm=True, max_time=900):
    m = PickupMission(world, FloorSemanticMap(), ToFScanProcessor(world.geom),
                      arm=SimArm(world) if arm else None, explore_waypoints=EXPLORE)
    return m.run(max_time), m


def test_mission_picks_everything_with_drum_and_arm():
    world = demo_world(seed=0)
    report, mission = _run(world)
    assert report["state"] == "DONE"
    by = {o.label: o.picked_by for o in world.objects}
    assert by == {"Bolt": "drum", "Nut": "drum", "Washer": "drum", "bottle": "arm", "box": "arm", "cap": "arm"}
    # the cap is small: the drum is tried first, misses (plastic), then the arm takes it
    fails = [e for e in report["events"] if e["event"] == "pick_failed"]
    assert any(e["method"] == METHOD_DRUM for e in fails)
    assert report["objects"]["pending"] == 0


def test_mission_without_arm_uses_drum_and_keeps_obstacles():
    world = demo_world(seed=0)
    report, mission = _run(world, arm=False)
    assert report["state"] == "DONE"
    by = {o.label: o.picked_by for o in world.objects}
    assert by["Bolt"] == by["Nut"] == by["Washer"] == "drum"
    assert by["bottle"] is None and by["box"] is None
    assert len(mission.world.obstacles()) >= 2


def test_mission_tolerates_localisation_error():
    world = demo_world(seed=1)
    world.pose_error_m = 0.01
    report, _ = _run(world)
    picked = sum(o.picked_by is not None for o in world.objects)
    assert report["state"] == "DONE" and picked == 6


def test_arm_miss_is_detected_and_retried():
    class FlakyArm(SimArm):
        """First grasp closes on air (program completes, nothing picked)."""
        def pick_and_stow(self, location, stow="right"):
            self.calls.append((location, stow))
            if len(self.calls) == 1:
                from dock_server.manipulation.dume_client import ArmResult
                return ArmResult(True, "done", 8.5)
            return self.world.arm_pick(location, stow)

    # 0.40 m ahead of the ToF head: inside the floor band of a stationary sweep
    world = PickupWorld(objects=[SimObject(0.95, 0.6, 0.035, 0.04, False, "box")], pose=[0.4, 0.6, 0.0])
    arm = FlakyArm(world)
    m = PickupMission(world, FloorSemanticMap(), ToFScanProcessor(world.geom), arm=arm)
    report = m.run(400)
    assert world.objects[0].picked_by == "arm"
    assert len(arm.calls) == 2
    assert any(e["event"] == "pick_failed" and "still seen" in e["reason"] for e in report["events"])


def test_mock_arm_validates_locations():
    arm = MockArm(fail_every=2)
    assert arm.pick_and_stow("front").ok
    assert not arm.pick_and_stow("left").ok


def test_api_pickup_sim_endpoint(tmp_path):
    from fastapi.testclient import TestClient
    from dock_server.api.server import create_app

    client = TestClient(create_app(db_path=tmp_path / "p.db"))
    r = client.post("/api/pickup/sim_run", params={"seed": 0, "arm": True})
    assert r.status_code == 200 and r.json()["state"] == "DONE"
    assert all(g["picked_by"] for g in r.json()["ground_truth"]), r.json()["ground_truth"]
    objs = client.get("/api/semantic/objects").json()
    # fasteners the drum sweeps up before they are mapped never become map objects, so the map can
    # hold fewer than 6; what must hold is that nothing mapped is left pending
    assert objs["count"] >= 3
    assert all(o["attributes"]["status"] == "picked" for o in objs["objects"])
