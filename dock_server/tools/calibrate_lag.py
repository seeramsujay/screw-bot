"""Empirical per-bin mechanical transit-lag calibration utility."""

import argparse
import json
from pathlib import Path
from typing import Dict, List
import numpy as np
import yaml


def compute_bin_lags(samples: Dict[int, List[float]]) -> Dict[int, Dict[str, float]]:
    results: Dict[int, Dict[str, float]] = {}
    for bin_id, lags in samples.items():
        arr = np.asarray(lags, dtype=float)
        results[int(bin_id)] = {
            "mean_s": float(np.mean(arr)),
            "std_s": float(np.std(arr)),
            "n": int(len(arr)),
        }
    return results


def main() -> None:
    parser = argparse.ArgumentParser(description="Calibrate per-bin mechanical transit lag (dt_mech)")
    parser.add_argument("--samples-json", type=Path, required=True, help="JSON mapping bin_id -> list of lag_s")
    parser.add_argument(
        "--rover-config",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "config" / "rover_params.yaml",
    )
    args = parser.parse_args()

    raw = json.loads(args.samples_json.read_text(encoding="utf-8"))
    parsed = {int(k): [float(v) for v in vals] for k, vals in raw.items()}
    stats = compute_bin_lags(parsed)

    cfg = yaml.safe_load(args.rover_config.read_text(encoding="utf-8"))
    cfg["transit_lag_s"] = {bid: round(s["mean_s"], 4) for bid, s in stats.items()}
    args.rover_config.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
    print(f"Updated transit_lag_s in {args.rover_config}: {cfg['transit_lag_s']}")


if __name__ == "__main__":
    main()
