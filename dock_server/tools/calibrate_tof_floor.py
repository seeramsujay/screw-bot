"""Calibrate the rotating ToF head on bare floor: per-zone offsets + the unit's noise model.

    # on the real rover: park on a bare, flat patch (nothing within ~0.8 m), after ~15 min warm-up
    python -m dock_server.tools.calibrate_tof_floor --rover --seconds 20

    # dry run against the simulator (with a simulated unit's per-zone offsets)
    python -m dock_server.tools.calibrate_tof_floor --sim --noise typical

Writes dock_server/config/tof_calibration.yaml (zone_offset_m, noise_a_m, noise_b). The ToF
geometry loader merges that file over rover_params.yaml `tof:`, so the mission's verification
thresholds then scale with *this* sensor's measured noise.
"""

from __future__ import annotations

import argparse
import math
import time
from pathlib import Path

import yaml

from dock_server.config_loader import CONFIG_DIR, load_all_configs
from dock_server.perception.tof_calibration import FloorCalibration, calibrate_floor

OUT = CONFIG_DIR / "tof_calibration.yaml"


def _geom():
    from dock_server.mission.run_pickup import tof_geometry_from_config
    return tof_geometry_from_config(load_all_configs()["rover"], with_calibration=False)


def collect_rover(seconds: float):
    """ToF frames from the live rover (UDP), rover parked."""
    from dock_server.comms.rover_link import RoverLink
    from dock_server.estimation.dc_ekf import DelayCompensatedEKF

    cfg = load_all_configs()["rover"]
    ports = dict(cfg["network"])
    ports.setdefault("tof_port", 5010)
    link = RoverLink(DelayCompensatedEKF(initial_state=[0.0, 0.0, 0.0, 0.0]), ports["rover_ip"], ports)
    frames = []
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            link.drive(0.0, 0.0, 0)           # keep the watchdog fed, base stopped, drum off
            link.step()
            frames += [pkt for pkt, _, _ in link.poll_tof()]
    finally:
        link.close()
    return frames


def collect_sim(seconds: float, noise: str, seed: int):
    from dock_server.sim.evaluate import NOISE
    from dock_server.sim.pickup_world import PickupWorld, random_zone_bias

    preset = dict(NOISE[noise])
    bias = preset.pop("bias")
    w = PickupWorld(objects=[], pose=[1.0, 1.0, 0.0], geom=_geom(), seed=seed, **preset)
    if bias:
        w.tof_zone_bias_m = random_zone_bias(len(w.geom.zone_beams), seed=seed)
    frames = []
    w.drive(0.0, 0.0, 0)
    for _ in range(int(seconds / w.dt)):
        w.step()
        frames += [pkt for pkt, _, _ in w.poll_tof()]
    return frames, w.tof_zone_bias_m


def report(cal: FloorCalibration, true_bias=None) -> str:
    lines = ["zone  floor range  samples  offset mm   sigma mm" + ("   true offset mm" if true_bias else "")]
    for k in range(len(cal.zone_offset_m)):
        fr = cal.zone_floor_range_m[k]
        line = (f"{k:4d}  {'  sky' if math.isnan(fr) else f'{fr * 1000:7.0f} mm'}  {cal.zone_samples[k]:7d}  "
                f"{cal.zone_offset_m[k] * 1000:9.1f}  {cal.zone_sigma_m[k] * 1000:9.1f}")
        if true_bias:
            line += f"   {true_bias[k] * 1000:12.1f}"
        lines.append(line)
    lines.append(f"noise model: sigma(d) = {cal.noise_a_m * 1000:.1f} mm + {cal.noise_b * 100:.2f} % of range "
                 f"(= {(cal.noise_a_m + cal.noise_b * 0.64) * 1000:.1f} mm at the 0.64 m floor ring)")
    if cal.uncalibrated_zones:
        lines.append(f"zones {list(cal.uncalibrated_zones)} never see the floor (upper row): offset left at 0")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--rover", action="store_true")
    src.add_argument("--sim", action="store_true")
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--noise", default="typical", help="--sim only: ideal | typical | pessimistic")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=str(OUT))
    ap.add_argument("--dry-run", action="store_true", help="print, do not write the file")
    args = ap.parse_args(argv)

    true_bias = None
    if args.rover:
        frames = collect_rover(args.seconds)
    else:
        frames, true_bias = collect_sim(args.seconds, args.noise, args.seed)
    if not frames:
        print("no ToF frames received")
        return 1
    cal = calibrate_floor(frames, _geom())
    print(f"{len(frames)} frames")
    print(report(cal, true_bias))
    if not args.dry_run:
        Path(args.out).write_text("# written by dock_server/tools/calibrate_tof_floor.py\n" + yaml.safe_dump(cal.to_config()))
        print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
