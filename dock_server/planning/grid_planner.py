"""Grid A* for the rover base: known static boxes + mapped obstacles, inflated by the rover footprint.

Used for transit legs (approach a target, detour around something on the
coverage path). 5 cm cells over the bay; 8-connected; a clearance cost keeps
paths away from walls when there is room; line-of-sight smoothing at the end.
"""

from __future__ import annotations

import heapq
import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

from dock_server.planning.geometry import StaticBox

Point = Tuple[float, float]


class GridPlanner:
    def __init__(self, bounds: Tuple[float, float, float, float], boxes: Sequence[StaticBox] = (),
                 inflate_m: float = 0.20, res_m: float = 0.05, clearance_weight: float = 0.6) -> None:
        self.x0, self.y0, x1, y1 = bounds
        self.res = res_m
        self.nx = int(math.ceil((x1 - self.x0) / res_m)) + 1
        self.ny = int(math.ceil((y1 - self.y0) / res_m)) + 1
        self.inflate = inflate_m
        self.clearance_weight = clearance_weight
        xs = self.x0 + np.arange(self.nx) * res_m
        ys = self.y0 + np.arange(self.ny) * res_m
        self._X, self._Y = np.meshgrid(xs, ys, indexing="ij")
        self.static = np.zeros((self.nx, self.ny), dtype=bool)
        self._dist_static = np.full((self.nx, self.ny), np.inf)
        # the bay boundary is a wall
        edge = np.minimum.reduce([self._X - self.x0, x1 - self._X, self._Y - self.y0, y1 - self._Y])
        self._dist_static = np.minimum(self._dist_static, edge)
        for b in boxes:
            if b.blocks_rover:
                self._dist_static = np.minimum(self._dist_static, self._dist_to_box(b))
        self.static = self._dist_static < inflate_m
        self.occ = self.static.copy()
        self.dist = self._dist_static.copy()

    def _dist_to_box(self, b: StaticBox) -> np.ndarray:
        dx = np.maximum.reduce([b.xmin - self._X, np.zeros_like(self._X), self._X - b.xmax])
        dy = np.maximum.reduce([b.ymin - self._Y, np.zeros_like(self._Y), self._Y - b.ymax])
        return np.hypot(dx, dy)

    def set_dynamic(self, circles: Iterable[Tuple[float, float, float]]) -> None:
        """Mapped obstacles (x, y, radius), replacing the previous set."""
        d = self._dist_static.copy()
        for cx, cy, r in circles:
            d = np.minimum(d, np.hypot(self._X - cx, self._Y - cy) - r)
        self.dist = d
        self.occ = d < self.inflate

    # -- queries ------------------------------------------------------------------
    def cell(self, p: Point) -> Tuple[int, int]:
        return (int(round((p[0] - self.x0) / self.res)), int(round((p[1] - self.y0) / self.res)))

    def point(self, c: Tuple[int, int]) -> Point:
        return (self.x0 + c[0] * self.res, self.y0 + c[1] * self.res)

    def in_grid(self, c) -> bool:
        return 0 <= c[0] < self.nx and 0 <= c[1] < self.ny

    def free(self, p: Point, margin: float = 0.0) -> bool:
        c = self.cell(p)
        return self.in_grid(c) and self.dist[c] >= self.inflate + margin

    def nearest_free(self, p: Point, max_dist_m: float = 0.4) -> Optional[Point]:
        """Closest free cell centre to p within max_dist_m (p itself if free)."""
        if self.free(p):
            return p
        c = self.cell(p)
        r = int(math.ceil(max_dist_m / self.res))
        best = None
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                q = (c[0] + dx, c[1] + dy)
                if not self.in_grid(q) or self.occ[q]:
                    continue
                d = math.hypot(dx, dy) * self.res
                if d <= max_dist_m and (best is None or d < best[0]):
                    best = (d, q)
        return self.point(best[1]) if best else None

    def clearance(self, p: Point) -> float:
        c = self.cell(p)
        return float(self.dist[c]) if self.in_grid(c) else -1.0

    def segment_free(self, a: Point, b: Point, margin: float = 0.0) -> bool:
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res * 0.5)))
        return all(self.free((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n), margin) for k in range(n + 1))

    def plan(self, start: Point, goal: Point, max_expansions: int = 60000,
             inflate: Optional[float] = None) -> Optional[List[Point]]:
        """A* from start to goal. The start cell may be inside the inflation (we are there already):
        the search escapes it to the nearest free cell first. `inflate` overrides the clearance,
        e.g. a straight-driving clearance for narrow gaps the rotation-safe one closes."""
        if inflate is not None and inflate != self.inflate:
            saved = (self.inflate, self.occ)
            self.inflate, self.occ = inflate, self.dist < inflate
            try:
                return self.plan(start, goal, max_expansions)
            finally:
                self.inflate, self.occ = saved
        s, g = self.cell(start), self.cell(goal)
        if not self.in_grid(g) or self.occ[g]:
            return None
        if self.segment_free(start, goal):
            return [goal]
        if not self.in_grid(s):
            return None
        open_: List[Tuple[float, float, Tuple[int, int]]] = [(0.0, 0.0, s)]
        came = {s: None}
        cost = {s: 0.0}
        steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        n = 0
        while open_ and n < max_expansions:
            _, gc, cur = heapq.heappop(open_)
            if cur == g:
                break
            if gc > cost.get(cur, math.inf):
                continue
            n += 1
            cur_blocked = self.occ[cur]
            for dx, dy, w in steps:
                nb = (cur[0] + dx, cur[1] + dy)
                if not self.in_grid(nb):
                    continue
                if self.occ[nb] and not (cur_blocked and self.dist[nb] >= self.dist[cur]):
                    continue  # blocked, unless we are escaping from inside the inflation
                clear_pen = self.clearance_weight * max(0.0, 0.35 - float(self.dist[nb])) / 0.35
                nc = gc + w * self.res * (1.0 + clear_pen)
                if nc < cost.get(nb, math.inf):
                    cost[nb] = nc
                    came[nb] = cur
                    hdist = math.hypot(g[0] - nb[0], g[1] - nb[1]) * self.res
                    heapq.heappush(open_, (nc + hdist, nc, nb))
        if g not in came:
            return None
        cells = []
        c = g
        while c is not None:
            cells.append(c)
            c = came[c]
        cells.reverse()
        pts = [self.point(c) for c in cells]
        pts[-1] = goal
        return self._smooth(start, pts)

    def _smooth(self, start: Point, pts: List[Point]) -> List[Point]:
        out: List[Point] = []
        anchor = start
        i = 0
        while i < len(pts):
            j = len(pts) - 1
            while j > i and not self.segment_free(anchor, pts[j]):
                j -= 1
            out.append(pts[j])
            anchor = pts[j]
            i = j + 1
        return out
