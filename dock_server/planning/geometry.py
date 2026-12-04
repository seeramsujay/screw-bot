"""Shared 2.5-D geometry for simulators, planner and ground truth: static boxes, rover footprint, ray casts."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

BODY_HALF_L, BODY_HALF_W = 0.14, 0.12
HEAD_REACH_X = 0.175            # ToF head + bumper ahead of the rover centre
ROVER_HEIGHT = 0.098


@dataclass(frozen=True)
class StaticBox:
    name: str
    xmin: float
    ymin: float
    xmax: float
    ymax: float
    zmin: float = 0.0
    zmax: float = 1.0

    @property
    def blocks_rover(self) -> bool:
        """Low enough that the rover body cannot pass under it."""
        return self.zmin < ROVER_HEIGHT

    def inflated_contains(self, x: float, y: float, margin: float) -> bool:
        return self.xmin - margin <= x <= self.xmax + margin and self.ymin - margin <= y <= self.ymax + margin

    def to_dict(self) -> dict:
        return dict(name=self.name, xmin=self.xmin, ymin=self.ymin, xmax=self.xmax, ymax=self.ymax,
                    zmin=self.zmin, zmax=self.zmax)


def rect_corners(cx: float, cy: float, th: float, front: float, back: float, half_w: float):
    c, s = math.cos(th), math.sin(th)
    return [(cx + c * lx - s * ly, cy + s * lx + c * ly)
            for lx, ly in ((front, half_w), (front, -half_w), (-back, -half_w), (-back, half_w))]


def rect_hits_box(corners, b: StaticBox, margin: float = 0.0) -> bool:
    """Separating-axis test: oriented rectangle vs axis-aligned box."""
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    if max(xs) < b.xmin - margin or min(xs) > b.xmax + margin or max(ys) < b.ymin - margin or min(ys) > b.ymax + margin:
        return False
    bx = [(b.xmin - margin, b.ymin - margin), (b.xmax + margin, b.ymin - margin),
          (b.xmax + margin, b.ymax + margin), (b.xmin - margin, b.ymax + margin)]
    for i in range(2):
        ex, ey = corners[i + 1][0] - corners[i][0], corners[i + 1][1] - corners[i][1]
        nx, ny = -ey, ex
        pa = [nx * x + ny * y for x, y in corners]
        pb = [nx * x + ny * y for x, y in bx]
        if max(pa) < min(pb) or max(pb) < min(pa):
            return False
    return True


def footprint(x: float, y: float, th: float):
    return rect_corners(x, y, th, HEAD_REACH_X, BODY_HALF_L, BODY_HALF_W)


def pose_is_free(x: float, y: float, th: float, boxes: Sequence[StaticBox], margin: float = 0.01) -> bool:
    corners = footprint(x, y, th)
    return not any(rect_hits_box(corners, b, margin) for b in boxes if b.blocks_rover)


def ray_box(mx: float, my: float, h: float, ux: float, uy: float, tan_d: float, b: StaticBox, s_max: float) -> float:
    """Horizontal distance at which a beam (origin height h, horizontal dir u, slope -tan_d)
    first enters box b, or inf. z(s) = h - s * tan_d."""
    lo, hi = 0.0, s_max
    for o, u, a, c in ((mx, ux, b.xmin, b.xmax), (my, uy, b.ymin, b.ymax)):
        if abs(u) < 1e-12:
            if o < a or o > c:
                return math.inf
            continue
        t1, t2 = (a - o) / u, (c - o) / u
        if t1 > t2:
            t1, t2 = t2, t1
        lo, hi = max(lo, t1), min(hi, t2)
        if lo > hi:
            return math.inf
    # restrict to where the beam height lies inside [zmin, zmax]
    if abs(tan_d) < 1e-12:
        return lo if b.zmin <= h <= b.zmax else math.inf
    sa, sb = (h - b.zmax) / tan_d, (h - b.zmin) / tan_d
    if sa > sb:
        sa, sb = sb, sa
    lo, hi = max(lo, sa), min(hi, sb)
    return lo if lo <= hi else math.inf
