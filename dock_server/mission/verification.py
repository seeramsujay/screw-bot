"""Post-grasp verification: is the spot empty, still occupied, or not yet decidable?

DUM-E has no grasp sensor, so the dock decides from a ToF sweep taken after backing up
until the spot sits on the floor ring.

With real VL53L5CX noise (sigma ~ 2 mm + 1 % of range, about 8 mm at the ring; more on dark floors or
in daylight), comparing single beams with a threshold doesn't work: a 1 cm cap shortens a beam aimed
at it by only ~1-2 sigma, and only a few beams land right on it. So each beam is tested against a
model instead. If an object the size of the target stood at the spot (a cylinder of the mapped radius
and height), what range would this beam read? Compare that with the bare-floor range. At the shallow
floor-ring depression an object also *shadows* beams aimed far beyond it (up to H / tan(dep), ~18 cm
for a 2 cm cap), and those beams are cut short by many sigma, so the test has real power.

Per beam that the hypothetical object would block (separation >= 1.5 sigma):

    LLR = [(d - d_floor)^2 - (d - d_object)^2] / (2 sigma^2),   clipped to [-2, +4]

Positive favours "still there". The clip keeps one multipath/crosstalk ghost (a short return) from
deciding alone, and it makes "empty" need at least 3 agreeing beams. The sum over all beams and sweeps
is compared with +/- ln(100):

* STILL: sum > +4.6, or >= 3 returns near the spot standing 4 sigma proud of the floor (catches an
  object the pose error displaced off the modelled spot), or an FPV detection there;
* EMPTY: sum < -4.6 with >= min_beams informative beams at *every* candidate position within 4 cm
  (a missed grasp can nudge the object), or a fastener class the FPV detector would see, looked at for
  0.5 s without a detection. Objects thinner than 10 mm (washers, small screws) are below ToF
  resolution: for them only the FPV camera can say "empty".
* UNKNOWN: sweep again (up to max_sweeps), then fail the attempt. A wrong "still there" costs a
  retry; a wrong "picked" leaves the object on the floor.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple

STILL, EMPTY, UNKNOWN = "still", "empty", "unknown"


@dataclass
class VerifyParams:
    proud_k: float = 4.0              # "proud" return near the spot: z > max(proud_min_m, proud_k * z_sigma)
    proud_min_m: float = 0.006
    proud_count: int = 3              # this many proud returns = something still there (ghost-robust)
    llr_decide: float = 4.6           # ln(100): 100:1 evidence either way
    llr_clip_pos: float = 4.0
    llr_clip_neg: float = -2.0
    min_separation_k: float = 1.5     # beam is informative if object-vs-floor ranges differ by >= this sigma
    min_beams: int = 4
    min_radius_m: float = 0.01        # hypothetical object size floor (mapped size can be underestimated)
    min_height_m: float = 0.012
    max_sweeps: int = 3
    search_radius_m: float = 0.04     # a missed grasp can nudge the object: test positions within this
    search_step_m: float = 0.02
    thin_height_m: float = 0.010      # objects lower than this are below ToF resolution: FPV must confirm


def candidate_offsets(p: VerifyParams) -> List[Tuple[float, float]]:
    """Positions (relative to the mapped spot) where a nudged object could now be."""
    n = int(p.search_radius_m / p.search_step_m)
    out = []
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            dx, dy = i * p.search_step_m, j * p.search_step_m
            if math.hypot(dx, dy) <= p.search_radius_m + 1e-9:
                out.append((dx, dy))
    return out


@dataclass
class SpotEvidence:
    n_candidates: int = 1
    llr: List[float] = field(default_factory=list)      # per candidate position
    beams: List[int] = field(default_factory=list)      # informative beams per candidate
    proud: int = 0
    fpv_seen: int = 0
    fpv_view_s: float = 0.0
    fpv_can_see: bool = False          # the target is a fastener class the FPV detector knows
    tof_usable: bool = True            # False for objects too thin for the ToF (washers, small screws)

    def __post_init__(self) -> None:
        if not self.llr:
            self.llr = [0.0] * self.n_candidates
            self.beams = [0] * self.n_candidates

    def summary(self) -> Dict[str, float]:
        return {"llr_max": round(max(self.llr), 2), "llr_centre": round(self.llr[len(self.llr) // 2], 2),
                "beams_min": min(self.beams), "proud": self.proud, "fpv_seen": self.fpv_seen,
                "fpv_view_s": round(self.fpv_view_s, 2), "tof_usable": self.tof_usable}


def object_range(sx: float, sy: float, fx: float, fy: float, d_floor: float, mount_h: float,
                 tx: float, ty: float, radius: float, height: float) -> Optional[float]:
    """Slant range at which a beam (sensor (sx, sy) at mount_h, floor intercept (fx, fy), floor slant
    range d_floor) would hit a vertical cylinder at (tx, ty), or None if it passes clear."""
    vx, vy = fx - sx, fy - sy
    s_f = math.hypot(vx, vy)
    if s_f < 1e-6:
        return None
    ux, uy = vx / s_f, vy / s_f
    dx, dy = tx - sx, ty - sy
    proj = dx * ux + dy * uy
    perp2 = dx * dx + dy * dy - proj * proj
    if perp2 > radius * radius or proj <= 0:
        return None
    half = math.sqrt(radius * radius - perp2)
    s_in, s_out = max(0.0, proj - half), proj + half
    if s_in >= s_f:
        return None
    tan_d = mount_h / s_f
    z_in = mount_h - s_in * tan_d
    if z_in <= height:
        s_hit = s_in
    else:
        s_top = (mount_h - height) / tan_d
        if s_top > min(s_out, s_f):
            return None
        s_hit = s_top
    return s_hit * d_floor / s_f          # horizontal -> slant along the same beam


def beam_llr(measured: float, d_floor: float, d_object: float, sigma: float, p: VerifyParams) -> Optional[float]:
    """Log-likelihood ratio object-vs-floor for one beam, or None if the beam can't tell them apart."""
    if sigma <= 0 or d_floor - d_object < p.min_separation_k * sigma:
        return None
    llr = ((measured - d_floor) ** 2 - (measured - d_object) ** 2) / (2.0 * sigma * sigma)
    return max(p.llr_clip_neg, min(p.llr_clip_pos, llr))


def decide(ev: SpotEvidence, p: VerifyParams) -> Tuple[str, Dict[str, float]]:
    info: Dict[str, float] = ev.summary()
    k = max(1, len(ev.llr))
    # testing k positions: demand ln(k) more evidence for "still somewhere" (multiple comparisons)
    still_threshold = p.llr_decide + math.log(k)
    if ev.fpv_seen > 0 or ev.proud >= p.proud_count or (ev.tof_usable and max(ev.llr) > still_threshold):
        return STILL, info
    # empty only if *every* position a nudged object could occupy is clearly empty
    if ev.tof_usable and all(b >= p.min_beams for b in ev.beams) and max(ev.llr) < -p.llr_decide:
        return EMPTY, info
    if ev.fpv_can_see and ev.fpv_view_s >= 0.5:
        return EMPTY, info              # a fastener the detector would see, looked at for 0.5 s: gone
    return UNKNOWN, info
