"""Score the pickup mission against ground truth over many garage scenarios.

    python -m dock_server.sim.evaluate --difficulty open,full,hard --seeds 0-9 --jobs 8
    python -m dock_server.sim.evaluate --difficulty full --seeds 0-2 --pose-error 0.02 --md report.md
    python -m dock_server.sim.evaluate --backend gz --difficulty full --seeds 0      # Gazebo (needs gz)

Per run it reports, against each object's geometric ground truth (drum / arm /
too_big / unreachable):
  recall        picked / (objects a correct robot can pick)
  drum_ok       expected-drum objects picked by the drum
  arm_ok        expected-arm objects picked by the arm
  false_claims  "picked" events for which nothing was actually removed  <- must be 0
  ghosts        map objects with no real object within 8 cm
  bumps         collisions (bumper presses)
"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict, dataclass, field
import json
import math
from multiprocessing import Pool
import os
import statistics
import time
from typing import Dict, List, Optional, Sequence


# Sensor presets for the simulated VL53L5CX (noise a + b*d, zone dropout, ghost returns, per-zone offset).
# typical: datasheet-consistent (4x4, grey floor, indoors); pessimistic: dark floor / daylight through
# the garage door (DS13754 Table 21 gives up to +/-8-11 % at 2.7 sigma in 5 klx).
NOISE = {
    "ideal": dict(tof_noise_a_m=0.003, tof_noise_b=0.0, tof_dropout=0.0, tof_outlier=0.0, bias=False),
    "typical": dict(tof_noise_a_m=0.002, tof_noise_b=0.010, tof_dropout=0.03, tof_outlier=0.002, bias=True),
    "pessimistic": dict(tof_noise_a_m=0.003, tof_noise_b=0.025, tof_dropout=0.08, tof_outlier=0.005, bias=True),
}


@dataclass
class RunResult:
    scenario: str
    seed: int
    difficulty: str
    backend: str
    state: str
    sim_s: float
    wall_s: float
    n_objects: int
    expected: Dict[str, int]
    pickable: int
    picked_pickable: int
    picked_bonus: int          # picked although ground truth says unreachable
    drum_expected: int
    drum_ok: int
    arm_expected: int
    arm_ok: int
    wrong_tool: int            # picked, but by the other tool than expected
    too_big_touched: int
    false_claims: int
    ghosts: int
    bumps: int
    unreachable_flagged: int
    missed: List[dict] = field(default_factory=list)
    noise: str = "typical"
    verify_unknown: int = 0    # arm picks rejected as "could not verify" (cost: a retry)

    @property
    def recall(self) -> float:
        return self.picked_pickable / self.pickable if self.pickable else 1.0


def _score(sc, picked_by: Sequence[Optional[str]], mission, bumps: int, state: str, sim_s: float,
           wall_s: float, backend: str, difficulty: str, seed: int,
           picked_at: Sequence[Optional[float]] = ()) -> RunResult:
    exp = sc.expected
    pickable_idx = [i for i, e in enumerate(exp) if e in ("drum", "arm")]
    picked_pickable = sum(picked_by[i] is not None for i in pickable_idx)
    drum_idx = [i for i, e in enumerate(exp) if e == "drum"]
    arm_idx = [i for i, e in enumerate(exp) if e == "arm"]
    wrong = sum(1 for i in pickable_idx if picked_by[i] is not None and picked_by[i] != exp[i])

    # false claim = a "picked" event while the object it refers to is still on the floor, or a pick of
    # something that never existed (no real object near the mapped spot and nothing removed recently).
    false_claims = 0
    for e in mission.events:
        if e["event"] != "picked":
            continue
        t = e["t"]
        obj = mission.world.map.get_object(e["object_id"])
        if obj is None:
            continue
        ox, oy = obj.pose.position.x, obj.pose.position.y
        near = [(math.hypot(o.x - ox, o.y - oy), k) for k, o in enumerate(sc.objects)
                if math.hypot(o.x - ox, o.y - oy) < 0.15 + o.radius]
        if not near:
            if not any(rt is not None and t - 25.0 <= rt <= t + 0.05 for rt in picked_at):
                false_claims += 1          # picked a ghost
            continue
        _, k = min(near)
        rt = picked_at[k] if k < len(picked_at) else None
        if rt is None or rt > t + 0.05:
            # the nearest real object was still on the floor; accept if some other object right
            # there was removed (clusters: one drum pass takes several fasteners)
            if not any(picked_at[j] is not None and picked_at[j] <= t + 0.05 for _, j in near):
                false_claims += 1

    ghosts = 0
    for o in mission.world.map.objects.values():
        if o.attributes.get("kind") != "floor_object":
            continue
        ox, oy = o.pose.position.x, o.pose.position.y
        if not any(math.hypot(g.x - ox, g.y - oy) < 0.08 + g.radius for g in sc.objects):
            ghosts += 1

    missed = [dict(i=i, label=sc.objects[i].label, x=round(sc.objects[i].x, 3), y=round(sc.objects[i].y, 3),
                   expected=exp[i], tag=sc.notes[i] if i < len(sc.notes) else "")
              for i in pickable_idx if picked_by[i] is None]
    return RunResult(
        scenario=sc.name, seed=seed, difficulty=difficulty, backend=backend, state=state,
        sim_s=round(sim_s, 1), wall_s=round(wall_s, 1), n_objects=len(sc.objects), expected=dict(Counter(exp)),
        pickable=len(pickable_idx), picked_pickable=picked_pickable,
        picked_bonus=sum(1 for i, e in enumerate(exp) if e == "unreachable" and picked_by[i] is not None),
        drum_expected=len(drum_idx), drum_ok=sum(picked_by[i] == "drum" for i in drum_idx),
        arm_expected=len(arm_idx), arm_ok=sum(picked_by[i] == "arm" for i in arm_idx),
        wrong_tool=wrong,
        too_big_touched=sum(1 for i, e in enumerate(exp) if e == "too_big" and picked_by[i] is not None),
        false_claims=false_claims, ghosts=ghosts, bumps=bumps,
        unreachable_flagged=sum(1 for e in mission.events if e["event"] == "unreachable"),
        missed=missed,
        verify_unknown=sum(1 for e in mission.events if e["event"] == "pick_failed"
                           and e.get("reason") == "could not verify the spot is empty"),
    )


def run_py(difficulty: str, seed: int, arm: bool = True, pose_error_m: float = 0.0, max_time_s: float = 3600.0,
           verbose: bool = False, noise: str = "typical", self_occlusion: bool = True) -> RunResult:
    from dock_server.mission.pickup_mission import PickupMission
    from dock_server.perception.tof_scanner import ToFScanProcessor
    from dock_server.semantic.world_model import FloorSemanticMap
    from dock_server.sim.pickup_world import PickupWorld, SimArm
    from dock_server.sim.scenarios import coverage_waypoints, garage_scenario

    sc = garage_scenario(seed, difficulty)
    preset = dict(NOISE[noise])
    bias = preset.pop("bias")
    world = PickupWorld.from_scenario(sc, pose_error_m=pose_error_m, seed=seed, **preset)
    if self_occlusion:   # the real head sees the rover's drum past ~+/-80 deg (CAD ray-cast mask)
        from dataclasses import replace

        from dock_server.perception.tof_occlusion import SelfOcclusion
        world.self_occlusion = SelfOcclusion.load()
        world.geom = replace(world.geom, self_occlusion=world.self_occlusion)
    geom = world.geom
    if bias:   # a real unit has per-zone offsets: calibrate on bare floor first, as an operator would
        from dock_server.sim.pickup_world import calibrate_world_tof, random_zone_bias
        world.tof_zone_bias_m = random_zone_bias(len(world.geom.zone_beams), seed=seed)
        geom, _ = calibrate_world_tof(world)
    mission = PickupMission(world, FloorSemanticMap(), ToFScanProcessor(geom),
                            arm=SimArm(world) if arm else None, explore_waypoints=coverage_waypoints(sc),
                            bounds=sc.bounds, static_boxes=sc.boxes,
                            on_event=(lambda e: print(json.dumps(e))) if verbose else None)
    t0 = time.time()
    rep = mission.run(max_time_s)
    r = _score(sc, [o.picked_by for o in sc.objects], mission, world.bumps, rep["state"], rep["elapsed_s"],
               time.time() - t0, "py", difficulty, seed, [o.picked_at for o in sc.objects])
    r.noise = noise
    return r


def run_gz(difficulty: str, seed: int, arm: bool = True, pose_error_m: float = 0.0, max_time_s: float = 3600.0,
           verbose: bool = False, gui: bool = False, noise: str = "typical") -> RunResult:
    from dock_server.mission.pickup_mission import PickupConfig, PickupMission
    from dock_server.perception.tof_scanner import ToFGeometry, ToFScanProcessor
    from dock_server.semantic.world_model import FloorSemanticMap
    from dock_server.sim.gz_rover_io import GzArm, GzProcess, GzRoverIO
    from dock_server.sim.pickup_world import random_zone_bias
    from dock_server.sim.scenarios import coverage_waypoints, garage_scenario
    from sim_gz.build_world import DEFAULT_WORLD, scenario_dict, write_world

    # One Gazebo world is effectively single-core (physics + systems run in one thread, lockstep waits on
    # Python). Parallel runs are separate gz processes; each gets its own transport partition so their
    # identically named topics and services never see each other.
    os.environ["GZ_PARTITION"] = f"screwbot_{difficulty}_{seed}_{os.getpid()}"
    sc = garage_scenario(seed, difficulty)
    sdf, _ = write_world(sc.objects, sc.rover_pose, sc.bounds, DEFAULT_WORLD.with_name(f"{sc.name}.sdf"),
                         boxes=sc.boxes)
    scen = scenario_dict(sc.objects, sc.rover_pose, sc.bounds)
    scen["occlusion_zones"] = sc.occlusion_zones
    cfg = PickupConfig()
    preset = dict(NOISE[noise])
    bias = random_zone_bias(16, seed=seed) if preset.pop("bias") else ()
    geom = ToFGeometry()
    if bias:   # same sensor model in the bridge; calibrate it on a bare floor (pure-Python, same model)
        from dock_server.sim.pickup_world import PickupWorld, calibrate_world_tof
        geom, _ = calibrate_world_tof(PickupWorld(objects=[], geom=geom, tof_zone_bias_m=bias, **preset))
    t0 = time.time()
    with GzProcess(sdf, gui=gui, log=sdf.with_suffix(".log")):
        io = GzRoverIO(scen, pose_error_m=pose_error_m, seed=seed, tof_zone_bias_m=bias, **preset)
        io.wait_ready()
        manip = GzArm(io, cfg.arm_taught_xy) if arm else None
        mission = PickupMission(io, FloorSemanticMap(), ToFScanProcessor(geom), arm=manip, cfg=cfg,
                                explore_waypoints=coverage_waypoints(sc), bounds=sc.bounds, static_boxes=sc.boxes,
                                on_event=(lambda e: print(json.dumps(e), flush=True)) if verbose else None)
        rep = mission.run(max_time_s)
        bumps = io.bumps
    picked_by = [io.picked.get(o["name"]) for o in scen["objects"]]
    picked_at = [io.picked_at.get(o["name"]) for o in scen["objects"]]
    r = _score(sc, picked_by, mission, bumps, rep["state"], rep["elapsed_s"], time.time() - t0, "gz",
               difficulty, seed, picked_at)
    r.noise = noise
    return r


def _job(args):
    backend, difficulty, seed, arm, pose_error, max_time, noise, occl = args
    try:
        if backend == "py":
            return run_py(difficulty, seed, arm, pose_error, max_time, noise=noise, self_occlusion=occl)
        return run_gz(difficulty, seed, arm, pose_error, max_time, noise=noise)
    except Exception as exc:  # noqa: BLE001 - a crash is a result too
        import traceback
        return {"scenario": f"garage_{difficulty}_{seed}", "error": repr(exc), "trace": traceback.format_exc()}


def summarize(results: List[RunResult]) -> Dict[str, dict]:
    out = {}
    by: Dict[str, List[RunResult]] = {}
    for r in results:
        by.setdefault(r.difficulty, []).append(r)
    for d, rs in by.items():
        pk = sum(r.pickable for r in rs)
        out[d] = dict(
            runs=len(rs),
            done=sum(r.state == "DONE" for r in rs),
            recall=round(sum(r.picked_pickable for r in rs) / pk, 4) if pk else 1.0,
            recall_min=round(min(r.recall for r in rs), 4),
            drum=f"{sum(r.drum_ok for r in rs)}/{sum(r.drum_expected for r in rs)}",
            arm=f"{sum(r.arm_ok for r in rs)}/{sum(r.arm_expected for r in rs)}",
            wrong_tool=sum(r.wrong_tool for r in rs),
            false_claims=sum(r.false_claims for r in rs),
            ghosts=sum(r.ghosts for r in rs),
            bumps=sum(r.bumps for r in rs),
            too_big_touched=sum(r.too_big_touched for r in rs),
            verify_unknown=sum(r.verify_unknown for r in rs),
            bonus_picks=sum(r.picked_bonus for r in rs),
            sim_min_median=round(statistics.median(r.sim_s for r in rs) / 60, 1),
            missed_by_tag=dict(Counter(m["tag"] for r in rs for m in r.missed)),
        )
    return out


def markdown(summary: Dict[str, dict], results: List[RunResult], crashes: List[dict]) -> str:
    lines = ["| difficulty | runs | done | recall | worst run | drum | arm | wrong tool | false claims | ghosts | bumps | unverified grasps | median sim min |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for d, s in summary.items():
        lines.append(f"| {d} | {s['runs']} | {s['done']} | {s['recall']:.1%} | {s['recall_min']:.1%} | {s['drum']} | {s['arm']} | "
                     f"{s['wrong_tool']} | {s['false_claims']} | {s['ghosts']} | {s['bumps']} | {s['verify_unknown']} | {s['sim_min_median']} |")
    lines.append("")
    for d, s in summary.items():
        if s["missed_by_tag"]:
            lines.append(f"* {d}: missed objects by placement: {s['missed_by_tag']}")
    for c in crashes:
        lines.append(f"* CRASH {c['scenario']}: {c['error']}")
    return "\n".join(lines)


def _parse_seeds(s: str) -> List[int]:
    out = []
    for part in s.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=["py", "gz"], default="py")
    ap.add_argument("--difficulty", default="full")
    ap.add_argument("--seeds", default="0-4")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--no-arm", action="store_true")
    ap.add_argument("--pose-error", type=float, default=0.0)
    ap.add_argument("--noise", choices=sorted(NOISE), default="typical",
                    help="simulated ToF: ideal (old 3 mm model), typical (VL53L5CX datasheet-consistent, "
                         "per-zone offsets calibrated out), pessimistic (dark floor / daylight)")
    ap.add_argument("--no-self-occlusion", action="store_true",
                    help="py backend: ignore the drum/deck shadowing the head's view past ~+/-80 deg (CAD mask)")
    ap.add_argument("--max-time", type=float, default=3600.0)
    ap.add_argument("--out", default=None, help="write full JSON results here")
    ap.add_argument("--md", default=None, help="write a markdown summary here")
    ap.add_argument("--stream", default=None, help="append each finished run as a JSON line here")
    ap.add_argument("--wall-limit", type=float, default=6 * 3600, help="give up on runs not finished by then, s")
    ap.add_argument("-v", "--verbose", action="store_true", help="single run: print mission events")
    args = ap.parse_args(argv)

    jobs = [(args.backend, d, s, not args.no_arm, args.pose_error, args.max_time, args.noise, not args.no_self_occlusion)
            for d in args.difficulty.split(",") for s in _parse_seeds(args.seeds)]
    if args.verbose and len(jobs) == 1:
        if args.backend == "py":
            raw = [run_py(jobs[0][1], jobs[0][2], jobs[0][3], jobs[0][4], jobs[0][5], verbose=True, noise=args.noise,
                          self_occlusion=not args.no_self_occlusion)]
        else:
            raw = [run_gz(jobs[0][1], jobs[0][2], jobs[0][3], jobs[0][4], jobs[0][5], verbose=True, noise=args.noise)]
    elif args.jobs > 1 and len(jobs) > 1:
        # one task per worker process (a crashed / OOM-killed worker cannot take others with it);
        # results stream to --stream as they finish so a long sweep keeps its partial results
        raw = []
        stream = open(args.stream, "a") if args.stream else None
        with Pool(args.jobs, maxtasksperchild=1) as pool:
            pending = {pool.apply_async(_job, (j,)): j for j in jobs}
            deadline = time.time() + args.wall_limit
            while pending and time.time() < deadline:
                for fut in [f for f in pending if f.ready()]:
                    j = pending.pop(fut)
                    r = fut.get()
                    raw.append(r)
                    tag = f"garage_{j[1]}_{j[2]}"
                    if isinstance(r, RunResult):
                        print(f"[done {len(raw)}/{len(jobs)}] {tag} recall {r.picked_pickable}/{r.pickable} "
                              f"false {r.false_claims} wall {r.wall_s:.0f}s", flush=True)
                        if stream:
                            stream.write(json.dumps(asdict(r)) + "\n")
                            stream.flush()
                    else:
                        print(f"[crash] {tag}: {r['error']}", flush=True)
                time.sleep(1.0)
            for fut, j in pending.items():
                raw.append({"scenario": f"garage_{j[1]}_{j[2]}", "error": "no result before --wall-limit (worker lost?)",
                            "trace": ""})
            pool.terminate()
        if stream:
            stream.close()
    else:
        raw = [_job(j) for j in jobs]
    results = [r for r in raw if isinstance(r, RunResult)]
    crashes = [r for r in raw if not isinstance(r, RunResult)]
    summary = summarize(results)
    md = markdown(summary, results, crashes)
    print(md)
    for r in results:
        flag = "" if r.recall == 1.0 and r.false_claims == 0 else "  <--"
        print(f"{r.scenario:<18} {r.state:<8} recall {r.picked_pickable}/{r.pickable} drum {r.drum_ok}/{r.drum_expected} "
              f"arm {r.arm_ok}/{r.arm_expected} false {r.false_claims} ghosts {r.ghosts} bumps {r.bumps} "
              f"sim {r.sim_s:.0f}s wall {r.wall_s:.0f}s{flag}")
    for c in crashes:
        print(c["trace"])
    if args.out:
        with open(args.out, "w") as f:
            json.dump({"summary": summary, "runs": [asdict(r) | {"recall": r.recall} for r in results],
                       "crashes": crashes}, f, indent=2)
    if args.md:
        with open(args.md, "w") as f:
            f.write(md + "\n")
    return 0 if not crashes and all(r.false_claims == 0 for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
