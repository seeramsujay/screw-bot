"""Floor calibration for the rotating ToF head: per-zone range offsets and the unit's noise model.

On flat bare floor every floor-facing zone has a known true slant range,
d_floor = mount_height / sin(depression). This holds at any head angle, so a
stationary sweep gives hundreds of samples per zone. Per zone:

    offset  = median(measured - d_floor)                (VL53L5CX units: ~18-30 mm, drifts while warming up)
    sigma   = 1.4826 * MAD(measured - d_floor)          (robust to the odd object / outlier)

and a least-squares fit sigma(d) = a + b * d over the zones gives the noise model the
verification thresholds scale with. Zones that look above the horizon never see the
floor; their offset stays 0 (flagged in the result).

Calibrate after the ~15 min thermal warm-up, on a bare patch with nothing within ~0.8 m.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np

from dock_server.comms.udp_protocol import ToFFramePacket
from dock_server.perception.tof_scanner import ToFGeometry


@dataclass
class FloorCalibration:
    zone_offset_m: Tuple[float, ...]
    zone_sigma_m: Tuple[float, ...]       # NaN for zones that never see the floor
    zone_samples: Tuple[int, ...]
    zone_floor_range_m: Tuple[float, ...]
    noise_a_m: float
    noise_b: float
    uncalibrated_zones: Tuple[int, ...] = field(default_factory=tuple)

    def to_config(self) -> Dict[str, object]:
        """Keys for rover_params.yaml `tof:` (or config/tof_calibration.yaml)."""
        return {
            "zone_offset_m": [round(v, 4) for v in self.zone_offset_m],
            "noise_a_m": round(self.noise_a_m, 4),
            "noise_b": round(self.noise_b, 4),
        }


def floor_ranges(geom: ToFGeometry) -> List[Optional[float]]:
    """True slant range to flat floor per zone, None for zones that do not reach it in range."""
    out: List[Optional[float]] = []
    for _, dep in geom.zone_beams:
        if dep <= math.radians(0.5):
            out.append(None)
            continue
        d = geom.mount_height_m / math.sin(dep)
        out.append(d if d <= geom.max_range_m else None)
    return out


def calibrate_floor(frames: Iterable[ToFFramePacket], geom: ToFGeometry, gate_m: float = 0.08,
                    min_samples: int = 30) -> FloorCalibration:
    """Estimate per-zone offsets and the sigma(d) model from frames taken on bare flat floor."""
    expected = floor_ranges(geom)
    n = len(expected)
    resid: List[List[float]] = [[] for _ in range(n)]
    for f in frames:
        if len(f.zones_mm) != n:
            raise ValueError(f"frame has {len(f.zones_mm)} zones, geometry has {n}")
        for k, mm in enumerate(f.zones_mm):
            if mm == 0 or expected[k] is None:
                continue
            r = mm * 1e-3 - expected[k]
            if abs(r) <= gate_m:          # anything further off is not floor (object, wall, multipath)
                resid[k].append(r)
    offsets, sigmas, counts, unc = [], [], [], []
    for k in range(n):
        r = np.asarray(resid[k])
        counts.append(int(r.size))
        if expected[k] is None or r.size < min_samples:
            offsets.append(0.0)
            sigmas.append(float("nan"))
            unc.append(k)
            continue
        med = float(np.median(r))
        offsets.append(med)
        sigmas.append(float(1.4826 * np.median(np.abs(r - med))))
    # sigma(d) = a + b d over calibrated zones
    pts = [(expected[k], sigmas[k]) for k in range(n) if expected[k] is not None and not math.isnan(sigmas[k])]
    if len(pts) >= 2 and len({round(d, 3) for d, _ in pts}) >= 2:
        A = np.array([[1.0, d] for d, _ in pts])
        y = np.array([s for _, s in pts])
        (a, b), *_ = np.linalg.lstsq(A, y, rcond=None)
        a, b = float(a), float(b)
        if b < 0:                         # noise cannot shrink with range; fall back to a constant
            a, b = float(np.mean(y)), 0.0
        a = max(a, 0.0005)
    elif pts:
        a, b = float(np.mean([s for _, s in pts])), 0.0
    else:
        a, b = geom.noise_a_m, geom.noise_b
    return FloorCalibration(tuple(offsets), tuple(sigmas), tuple(counts),
                            tuple(float("nan") if e is None else e for e in expected), a, b, tuple(unc))
