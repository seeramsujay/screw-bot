"""Full-garage environment: ground truth, planner, and the failure modes found by the evaluation.

Each test here pins a bug the garage evaluation (dock_server/sim/evaluate.py) exposed:
  * arm pick spot inside the ToF head footprint (rover rammed every box it tried to hand to DUM-E)
  * ToF returns from the car underbody / walls becoming "objects"
  * mission flagging arm-reachable objects unreachable because only the drum pose was tried
  * failed objects re-created by every new sighting (unreachable flagged 70x)
  * rover wedged against a box behind it, reversing into it forever
  * post-grasp check accepting a grazing hit on a missed box as "bare floor" (false pick claim)
"""

import math

import pytest

from dock_server.mission.pickup_mission import PickupConfig, PickupMission
from dock_server.perception.tof_scanner import ObjectCluster, ToFGeometry, ToFScanProcessor
from dock_server.planning.geometry import HEAD_REACH_X, StaticBox, pose_is_free
from dock_server.planning.grid_planner import GridPlanner
from dock_server.semantic.world_model import FAILED, FloorSemanticMap
from dock_server.sim.pickup_world import PickupWorld, SimArm, SimObject
from dock_server.sim.scenarios import expected_outcome, garage_boxes, garage_scenario


# ---------------------------------------------------------------- scenario + ground truth
@pytest.mark.parametrize("difficulty", ["open", "full", "hard"])
def test_scenarios_are_consistent(difficulty):
    sc = garage_scenario(1, difficulty)
    assert len(sc.objects) == len(sc.expected) == len(sc.notes)
    blocking = sc.blocking_boxes()
    for o in sc.objects:
        assert not any(b.inflated_contains(o.x, o.y, 0.0) for b in blocking), "object inside furniture"
    assert pose_is_free(*sc.rover_pose, sc.boxes)
    assert set(sc.expected) <= {"drum", "arm", "too_big", "unreachable"}
    if difficulty != "open":
        assert any(n == "under_car" for n in sc.notes)


def test_ground_truth_reachability():
    boxes, _ = garage_boxes(with_car=False)
    against_wall = SimObject(3.0, 0.02, 0.006, 0.006, True, "Bolt")       # 2 cm from the south wall
    open_floor = SimObject(3.0, 2.0, 0.006, 0.006, True, "Bolt")
    paint_can = SimObject(3.0, 1.0, 0.08, 0.12, False, "paint_can")
    assert expected_outcome(open_floor, boxes) == "drum"
    assert expected_outcome(against_wall, boxes) in ("arm", "unreachable")
    assert expected_outcome(paint_can, boxes) == "too_big"


def test_arm_pick_spot_clears_the_tof_head():
    cfg = PickupConfig()
    x_pick = cfg.arm_taught_xy[cfg.arm_location][0]
    assert x_pick - 0.045 > HEAD_REACH_X, "a gripper-sized object at the pick spot would overlap the head"


# ---------------------------------------------------------------- planner
def test_grid_planner_routes_under_the_car_and_around_tyres():
    sc = garage_scenario(0, "full")
    gp = GridPlanner(sc.bounds, sc.boxes, inflate_m=0.21)
    assert gp.free((3.1, 1.85)), "the car body is above the rover: its footprint must stay drivable"
    for b in sc.boxes:
        if "tyre" in b.name:
            assert not gp.free(((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2))
    path = gp.plan((0.45, 0.45), (5.0, 3.2))
    assert path is not None and path[-1] == (5.0, 3.2)
    pts = [(0.45, 0.45)] + path
    for a, b in zip(pts, pts[1:]):
        assert gp.segment_free(a, b, margin=-0.01)


def test_grid_planner_nearest_free_moves_wall_waypoints():
    gp = GridPlanner((0, 0, 6, 4), [], inflate_m=0.21)
    p = gp.nearest_free((3.0, 0.05))
    assert p is not None and gp.free(p) and abs(p[0] - 3.0) < 0.06


# ---------------------------------------------------------------- perception filters
def test_overhead_and_static_returns_are_ignored():
    g = ToFGeometry()
    proc = ToFScanProcessor(g)
    wall = StaticBox("wall", 2.0, -1, 2.1, 1, 0, 1.2)
    proc.ignore_fn = lambda x, y, z: wall.inflated_contains(x, y, 0.03)
    # a car underbody 0.15 m up, right above the rover, and a wall ahead: neither may become an object
    w = PickupWorld(objects=[], pose=[1.5, 0.0, 0.0], boxes=[wall, StaticBox("body", 0.5, -1, 3.0, 1, 0.15, 1.4)])
    w.drive(0, 0, 0)
    while not proc.sweep_complete:
        w.step()
        for pkt, t, p in w.poll_tof():
            proc.add_frame(pkt, t, p)
    assert proc.hits and proc.clusters() == []
    assert max(h.z_m for h in proc.hits) <= g.max_hit_z_m


# ---------------------------------------------------------------- world model
def test_failed_object_absorbs_new_sightings():
    wm = FloorSemanticMap()
    wm.update_from_fpv([("Screw", 0.9, 1.0, 1.0)], now_s=0)
    oid = next(iter(wm.map.objects))
    wm.mark_unreachable(oid, "test")
    for k in range(5):
        wm.update_from_fpv([("Screw", 0.9, 1.0 + 0.01 * k, 1.0)], now_s=k + 1)
    assert len(wm.map.objects) == 1 and wm.map.get_object(oid).attributes["status"] == FAILED


def test_too_wide_for_gripper_is_left_alone():
    wm = FloorSemanticMap()
    can = ObjectCluster(2.0, 2.0, 0.09, 0.15, 30, 0.0)
    wm.update_from_sweep([can], lambda x, y: True, now_s=0)
    wm.update_from_sweep([can], lambda x, y: True, now_s=1)
    assert wm.next_target((0, 0), arm_available=True) is None
    assert wm.obstacles(), "it must stay on the map as an obstacle"


# ---------------------------------------------------------------- mission behaviour
def _mission(world, boxes=(), arm=True, wps=(), bounds=None):
    return PickupMission(world, FloorSemanticMap(), ToFScanProcessor(world.geom), arm=SimArm(world) if arm else None,
                         explore_waypoints=wps, bounds=bounds, static_boxes=boxes)


def test_object_against_wall_goes_to_the_arm():
    boxes, _ = garage_boxes(with_car=False)
    cap = SimObject(3.0, 3.90, 0.012, 0.03, False, "cap")      # 10 cm from the north wall
    w = PickupWorld(objects=[cap], pose=[3.0, 3.35, math.pi / 2], boxes=boxes)   # cap inside the ToF floor band
    m = _mission(w, boxes, bounds=(0, 0, 6, 4))
    rep = m.run(600)
    kinds = [e["event"] for e in rep["events"]]
    assert cap.picked_by == "arm", kinds
    assert "unreachable" not in kinds


def test_wedged_rover_escapes_instead_of_reversing_into_a_box():
    box_behind = SimObject(0.70, 1.0, 0.035, 0.05, False, "box")
    w = PickupWorld(objects=[box_behind], pose=[0.92, 1.0, math.pi], seed=3)   # rear corner almost touching it
    m = _mission(w, wps=[(2.5, 1.0), (2.5, 2.0)], arm=False)
    rep = m.run(120)
    assert w.pose[0] > 1.2, "rover never got away from the box"
    assert not any(e["event"] == "stuck" for e in rep["events"])


def test_missed_grasp_is_never_claimed():
    class AirGrab(SimArm):
        def pick_and_stow(self, location, stow="right"):
            from dock_server.manipulation.dume_client import ArmResult
            self.calls.append((location, stow))
            return ArmResult(True, "done", 8.5)      # program completes, gripper closes on nothing

    box = SimObject(0.95, 0.6, 0.035, 0.04, False, "box")
    w = PickupWorld(objects=[box], pose=[0.4, 0.6, 0.0])
    m = PickupMission(w, FloorSemanticMap(), ToFScanProcessor(w.geom), arm=AirGrab(w))
    rep = m.run(400)
    assert box.picked_by is None
    assert not any(e["event"] == "picked" for e in rep["events"]), "claimed a pick that never happened"
    assert sum(e["event"] == "pick_failed" for e in rep["events"]) >= 3


def test_full_garage_run_scores():
    """One complete garage (car, furniture, 38 objects): no false claims, no ghosts, finishes."""
    from dock_server.sim.evaluate import run_py

    r = run_py("full", 1, max_time_s=3600)
    assert r.state == "DONE"
    assert r.false_claims == 0
    assert r.recall >= 0.75, r.missed
    assert r.too_big_touched == 0
    assert r.bumps <= 30


def test_bin_pulse_from_a_neighbour_is_not_credited_to_the_target():
    """The drum is 14 cm wide: during a pass at a plastic cap it sweeps up a screw lying beside it.
    That pulse must not mark the cap as picked (it is still on the floor)."""
    cap = SimObject(1.20, 0.60, 0.015, 0.02, False, "cap")
    screw = SimObject(1.05, 0.66, 0.004, 0.004, True, "Screw")      # in the drum swath, before the cap
    w = PickupWorld(objects=[cap, screw], pose=[0.75, 0.6, 0.0], seed=2)   # screw in camera view, cap in the ToF band
    m = PickupMission(w, FloorSemanticMap(), ToFScanProcessor(w.geom), arm=None)
    rep = m.run(300)
    cap_ids = {o.id for o in m.world.map.objects.values()
               if abs(o.pose.position.x - cap.x) < 0.05 and abs(o.pose.position.y - cap.y) < 0.05}
    false = [e for e in rep["events"] if e["event"] == "picked" and e["object_id"] in cap_ids and cap.picked_by is None]
    assert screw.picked_by == "drum"
    assert not false, "the screw's bin pulse was credited to the cap"


def test_gap_fill_revisits_floor_the_camera_never_saw():
    """A coverage path with a hole: the mission must notice the unseen patch and go look at it."""
    bolt = SimObject(2.0, 1.5, 0.006, 0.006, True, "Bolt")
    w = PickupWorld(objects=[bolt], pose=[0.5, 0.5, 0.0])
    path = [(0.5, 0.5), (3.5, 0.5), (3.5, 2.5), (0.5, 2.5)]      # a ring that never passes over (2.0, 1.5)
    m = PickupMission(w, FloorSemanticMap(), ToFScanProcessor(w.geom), arm=None, explore_waypoints=path,
                      bounds=(0, 0, 4, 3))
    rep = m.run(900)
    assert any(e["event"] == "gap_fill" for e in rep["events"])
    assert bolt.picked_by == "drum"
