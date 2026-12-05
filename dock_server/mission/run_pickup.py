"""Run the object-pickup mission.

    # simulator, with a simulated DUM-E arm
    python -m dock_server.mission.run_pickup --sim

    # simulator, no arm (drum only; big objects stay mapped as obstacles)
    python -m dock_server.mission.run_pickup --sim --no-arm

    # Gazebo Sim 8 (needs gz + python3-gz-transport13; see sim_gz/README.md)
    python -m dock_server.mission.run_pickup --gz              # headless, simulated arm
    python -m dock_server.mission.run_pickup --gz --gui        # watch it in the Gazebo GUI
    python -m dock_server.mission.run_pickup --gz --arm ws://localhost:8765   # + real DUM-E executor

    # real rover over UDP, real DUM-E executor (robot/server.py in dum-eevee)
    python -m dock_server.mission.run_pickup --rover --arm ws://dume.local:8765

The final semantic map (Semantic Mapping Engine format) is written to --map-out.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any, Dict, Optional

from dock_server.config_loader import load_all_configs
from dock_server.mission.pickup_mission import PickupConfig, PickupMission
from dock_server.perception.tof_scanner import ToFGeometry, ToFScanProcessor
from dock_server.planning.coverage_planner import TwoLayerCoveragePlanner
from dock_server.semantic.world_model import FloorSemanticMap


def tof_geometry_from_config(rover_cfg: Dict[str, Any], with_calibration: bool = True) -> ToFGeometry:
    """rover_params.yaml `tof:`, overlaid with config/tof_calibration.yaml (per-zone offsets and the
    measured noise model) when the floor calibration has been run, plus the drum self-occlusion mask."""
    t = dict(rover_cfg.get("tof", {}))
    if with_calibration:
        from dock_server.config_loader import CONFIG_DIR, load_yaml
        cal_path = CONFIG_DIR / "tof_calibration.yaml"
        if cal_path.exists():
            t.update(load_yaml(cal_path))
    fields = {k: v for k, v in t.items() if k in ToFGeometry.__dataclass_fields__ and k != "self_occlusion"}
    if "zone_offset_m" in fields:
        fields["zone_offset_m"] = tuple(float(v) for v in fields["zone_offset_m"])
    # zones that see the rover's own drum/deck (CAD ray-cast, hardware/tof_head/cad): dropped by the scanner.
    # `tof: self_occlusion: false` turns it off (e.g. for a head mounted somewhere else).
    if t.get("self_occlusion", True):
        from dock_server.perception.tof_occlusion import DEFAULT_PATH, SelfOcclusion
        if DEFAULT_PATH.exists():
            fields["self_occlusion"] = SelfOcclusion.load(DEFAULT_PATH)
    return ToFGeometry(**fields)


def build_explore_path(cfg: Dict[str, Any], bounds=None, spacing_m: Optional[float] = None):
    plan_cfg = cfg["rover"]["planning"]
    b = cfg["homography"]["bay_bounds_m"]
    bounds = bounds or (b["min_x"], b["min_y"], b["max_x"], b["max_y"])
    spacing = spacing_m or float(cfg["rover"].get("pickup", {}).get("explore_spacing_m", 0.45))
    planner = TwoLayerCoveragePlanner(
        bay_bounds_m=bounds,
        sweep_spacing_m=spacing,
        obstacle_inflation_m=plan_cfg["obstacle_inflation_m"],
        bumper_hole_size_m=plan_cfg["bumper_hole_size_m"],
    )
    return planner.plan().waypoints


def run_sim(arm: bool, seed: int, max_time_s: float, verbose: bool) -> Dict[str, Any]:
    from dock_server.sim.pickup_world import SimArm, demo_world

    cfgs = load_all_configs()
    world = demo_world(seed)
    world.geom = tof_geometry_from_config(cfgs["rover"])
    world.self_occlusion = world.geom.self_occlusion     # the drum shadows the real head: model it in the sim too
    mission = PickupMission(
        io=world,
        world=FloorSemanticMap(),
        tof=ToFScanProcessor(world.geom),
        arm=SimArm(world) if arm else None,
        cfg=PickupConfig.from_rover_params(cfgs["rover"]),
        explore_waypoints=build_explore_path(cfgs, bounds=(0.2, 0.2, 2.8, 2.3)),
        on_event=(lambda e: print(json.dumps(e))) if verbose else None,
    )
    report = mission.run(max_time_s)
    report["ground_truth"] = [
        {"label": o.label, "x": o.x, "y": o.y, "picked_by": o.picked_by} for o in world.objects
    ]
    return report, mission


def run_gz(arm: bool, arm_url: Optional[str], seed: int, max_time_s: float, verbose: bool, gui: bool,
           pose_error_m: float = 0.0, log: Optional[str] = None):
    from dock_server.sim.gz_rover_io import GzArm, GzProcess, GzRoverIO
    from dock_server.sim.pickup_world import demo_world
    from sim_gz.build_world import DEFAULT_WORLD, scenario_dict, write_world

    cfgs = load_all_configs()
    rover = cfgs["rover"]
    geom = tof_geometry_from_config(rover)
    pcfg = PickupConfig.from_rover_params(rover)
    scen_world = demo_world(seed)
    bounds = (0.2, 0.2, 2.8, 2.3)
    world_sdf, _ = write_world(scen_world.objects, tuple(scen_world.pose), bounds, DEFAULT_WORLD)
    scenario = scenario_dict(scen_world.objects, tuple(scen_world.pose), bounds)

    with GzProcess(world_sdf, gui=gui, log=Path(log) if log else None):
        io = GzRoverIO(scenario, sweep_limit_deg=geom.sweep_limit_deg, zone_grid=geom.zone_grid,
                       tof_range=(geom.min_range_m, geom.max_range_m),
                       drum_lever_arm_m=pcfg.drum_lever_arm_m, pose_error_m=pose_error_m, seed=seed)
        io.wait_ready()
        manip = GzArm(io, pcfg.arm_taught_xy, executor_url=arm_url) if (arm or arm_url) else None
        mission = PickupMission(
            io=io,
            world=FloorSemanticMap(),
            tof=ToFScanProcessor(geom),
            arm=manip,
            cfg=pcfg,
            explore_waypoints=build_explore_path(cfgs, bounds=bounds),
            on_event=(lambda e: print(json.dumps(e), flush=True)) if verbose else None,
        )
        try:
            report = mission.run(max_time_s)
        finally:
            if manip is not None:
                manip.close()
    report["ground_truth"] = [
        {"label": o["label"], "x": o["x"], "y": o["y"], "picked_by": io.picked.get(o["name"])}
        for o in scenario["objects"]
    ]
    return report, mission


def run_rover(arm_url: Optional[str], max_time_s: float, verbose: bool):
    from dock_server.comms.rover_link import RoverLink
    from dock_server.estimation.dc_ekf import DelayCompensatedEKF
    from dock_server.vision.fpv_detector import FPVFastenerDetector

    cfgs = load_all_configs()
    rover = cfgs["rover"]
    ekf_cfg = rover["ekf"]
    ekf = DelayCompensatedEKF(
        initial_state=[0.35, 0.35, 0.0, 0.0],
        q_s_per_m=ekf_cfg["q_s_per_m"],
        q_theta_rad2=ekf_cfg["q_theta_rad2"],
        q_bias_rad2_s=ekf_cfg["q_bias_rad2_s"],
        r_cam_xy_m2=ekf_cfg["r_cam_xy_m2"],
        r_cam_theta_rad2=ekf_cfg["r_cam_theta_rad2"],
    )
    ports = dict(rover["network"])
    ports.setdefault("tof_port", 5010)
    link = RoverLink(
        ekf,
        rover_ip=ports["rover_ip"],
        ports=ports,
        wheel_radius_m=rover["dimensions_m"]["wheel_radius_m"],
        ticks_per_rev=rover["dimensions_m"]["encoder_ticks_per_rev"],
        fpv_detector=FPVFastenerDetector(),
    )
    if not link.wait_for_sync(10.0):
        link.close()
        raise SystemExit(f"no clock-sync reply from rover at {ports['rover_ip']}:{ports['clock_sync_port']}")
    arm = None
    if arm_url:
        from dock_server.manipulation.dume_client import DumeArmClient
        arm = DumeArmClient(arm_url)
    geom = tof_geometry_from_config(rover)
    mission = PickupMission(
        io=link,
        world=FloorSemanticMap(),
        tof=ToFScanProcessor(geom),
        arm=arm,
        cfg=PickupConfig.from_rover_params(rover),
        explore_waypoints=build_explore_path(cfgs),
        on_event=(lambda e: print(json.dumps(e), flush=True)) if verbose else None,
    )
    try:
        report = mission.run(max_time_s)
    except KeyboardInterrupt:
        mission.abort("keyboard interrupt")
        report = mission.report()
    finally:
        link.close()
        if arm is not None:
            arm.close()
    return report, mission


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--sim", action="store_true")
    mode.add_argument("--rover", action="store_true")
    mode.add_argument("--gz", action="store_true", help="Gazebo Sim 8 (lockstep)")
    ap.add_argument("--gui", action="store_true", help="--gz: open the Gazebo GUI")
    ap.add_argument("--pose-error", type=float, default=0.0, help="--gz: 1-sigma localisation error, m")
    ap.add_argument("--gz-log", default=None, help="--gz: write gz sim output to this file")
    ap.add_argument("--arm", default=None, help="DUM-E executor URL (ws://host:8765). --sim uses a simulated arm.")
    ap.add_argument("--no-arm", action="store_true", help="--sim/--gz: run without an arm")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-time", type=float, default=1200.0)
    ap.add_argument("--map-out", default="pickup_map.json")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args(argv)

    if args.sim:
        report, mission = run_sim(not args.no_arm, args.seed, args.max_time, args.verbose)
    elif args.gz:
        report, mission = run_gz(not args.no_arm, args.arm, args.seed, args.max_time, args.verbose,
                                 args.gui, args.pose_error, args.gz_log)
    else:
        report, mission = run_rover(args.arm, args.max_time, args.verbose)

    mission.world.map.save_to_json(Path(args.map_out))
    picks = [e for e in report["events"] if e["event"] == "picked"]
    print(f"mission {report['state']} in {report['elapsed_s']} s: {report['objects']}")
    for e in picks:
        print(f"  picked object {e['object_id']} with the {e['method']}")
    if "ground_truth" in report:
        for g in report["ground_truth"]:
            print(f"  [truth] {g['label']:<7} ({g['x']:.2f}, {g['y']:.2f}) -> {g['picked_by'] or 'left on floor'}")
    print(f"semantic map written to {args.map_out}")
    return 0 if report["state"] == "DONE" else 1


if __name__ == "__main__":
    sys.exit(main())
