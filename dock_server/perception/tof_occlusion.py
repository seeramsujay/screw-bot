"""Self-occlusion of the rotating ToF head by the rover's own structure.

The head sits at the front of the chassis with its optical centre at z = 70 mm. The sorting drum
behind it is taller (crest at z = 76 mm), so when the head looks sideways-back (past ~+/-80 deg)
part of the 4x4 zone array sees the drum instead of the floor beside the rover.

The mask is produced from the CAD by ray-casting every zone (hardware/tof_head/cad/build_tof_head.py
-> dock_server/config/tof_self_occlusion.json): for each head angle (5 deg steps over +/-135 deg) and
each zone, the fraction of the zone's useful sub-rays (those aimed at floor outside the rover's
footprint) that hit the rover first, and the median range at which they hit it.

Used in two places:
* the scanner drops occluded zones (a drum return is not floor and not an object);
* the simulator returns the drum range in occluded zones, so coverage is not over-estimated.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Optional, Tuple

DEFAULT_PATH = Path(__file__).resolve().parents[1] / "config" / "tof_self_occlusion.json"


@dataclass(frozen=True)
class SelfOcclusion:
    start_deg: float
    step_deg: float
    fraction: Tuple[Tuple[float, ...], ...]     # [angle bin][physical zone]
    range_m: Tuple[Tuple[float, ...], ...]      # NaN where nothing is hit
    threshold: float = 0.25                     # zone treated as occluded at >= this blocked fraction

    @classmethod
    def load(cls, path: Path = DEFAULT_PATH, threshold: float = 0.25) -> "SelfOcclusion":
        d = json.loads(Path(path).read_text())
        mask = sorted(d["mask"], key=lambda e: e["head_deg"])
        frac = tuple(tuple(float(v) for v in e["blocked_fraction"]) for e in mask)
        rng = tuple(tuple(math.nan if v is None else float(v) * 1e-3 for v in e["occluder_range_mm"]) for e in mask)
        step = float(d.get("sweep_step_deg", mask[1]["head_deg"] - mask[0]["head_deg"]))
        return cls(float(mask[0]["head_deg"]), step, frac, rng, threshold)

    def _bin(self, head_deg: float) -> int:
        i = int(round((head_deg - self.start_deg) / self.step_deg))
        return max(0, min(len(self.fraction) - 1, i))

    def occluder_m(self, head_deg: float, phys_zone: int) -> Optional[float]:
        """Range (m) to the rover structure seen by this zone at this head angle, or None if clear."""
        i = self._bin(head_deg)
        if self.fraction[i][phys_zone] < self.threshold:
            return None
        r = self.range_m[i][phys_zone]
        return None if math.isnan(r) else r

    def occluded(self, head_deg: float, phys_zone: int) -> bool:
        return self.fraction[self._bin(head_deg)][phys_zone] >= self.threshold

    def clear_fraction(self) -> float:
        """Share of (angle, zone) cells that see past the rover: a one-number coverage summary."""
        cells = [v for row in self.fraction for v in row]
        return sum(v < self.threshold for v in cells) / len(cells)
