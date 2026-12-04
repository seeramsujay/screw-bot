"""Test environments for the pickup mission: a full garage bay with ground truth.

`garage_scenario(seed, difficulty)` builds the 6 x 4 m bay from
`floor_homography.yaml` with:

* walls on all four sides;
* a parked sedan (`VehicleFootprint`): tyres are hard obstacles, and the body sits
  on 150 mm of clearance, so the rover drives underneath (CCTV is blind there and
  the pose error grows);
* a workbench on legs, a tool chest, a tall shelf and a bin;
* fasteners M3-M12 (scattered, in tight clusters, under the car, next to walls
  and tyres), plastic bits the magnet cannot lift, boxes / cans, bottles, and
  paint cans too wide for DUM-E's gripper.

Every object carries the outcome a correct robot should reach, worked out from
geometry alone (not from the mission code): `drum`, `arm`, `too_big` or
`unreachable`. The evaluator scores runs against these.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import random
from typing import List, Optional, Sequence, Tuple

from dock_server.planning.coverage_planner import VehicleFootprint
from dock_server.sim.pickup_world import SimObject

from dock_server.planning.geometry import StaticBox, pose_is_free  # noqa: F401  (re-exported)

DRUM_LEVER = 0.115
ARM_REACH = 0.24
GRIPPER_MAX_RADIUS = 0.045
DRUM_MAX_HEIGHT = 0.03


@dataclass
class Scenario:
    name: str
    bounds: Tuple[float, float, float, float]
    rover_pose: Tuple[float, float, float]
    objects: List[SimObject]
    boxes: List[StaticBox]
    vehicles: List[VehicleFootprint] = field(default_factory=list)
    occlusion_zones: List[Tuple[float, float, float, float]] = field(default_factory=list)  # CCTV-blind rectangles
    expected: List[str] = field(default_factory=list)   # per object: drum | arm | too_big | unreachable
    notes: List[str] = field(default_factory=list)       # per object: placement tag

    def blocking_boxes(self) -> List[StaticBox]:
        return [b for b in self.boxes if b.blocks_rover]


def reachable(ox: float, oy: float, reach: float, boxes: Sequence[StaticBox], headings: int = 24) -> bool:
    """Is there a heading at which the rover can stand with its tool (drum/arm) over (ox, oy)?"""
    for k in range(headings):
        th = 2 * math.pi * k / headings
        if pose_is_free(ox - reach * math.cos(th), oy - reach * math.sin(th), th, boxes):
            return True
    return False


def expected_outcome(o: SimObject, boxes: Sequence[StaticBox]) -> str:
    if o.ferrous and o.height < DRUM_MAX_HEIGHT:
        if reachable(o.x, o.y, DRUM_LEVER, boxes):
            return "drum"
        # the drum cannot get over it (e.g. against a wall); the arm reaches further out
        return "arm" if reachable(o.x, o.y, ARM_REACH, boxes) else "unreachable"
    if o.radius > GRIPPER_MAX_RADIUS:
        return "too_big"
    return "arm" if reachable(o.x, o.y, ARM_REACH, boxes) else "unreachable"


# --------------------------------------------------------------------------- the garage
def _car_boxes(v: VehicleFootprint, clearance: float = 0.15) -> List[StaticBox]:
    out = [StaticBox(f"{v.vehicle_id}_body", v.center_x_m - v.length_m / 2, v.center_y_m - v.width_m / 2,
                     v.center_x_m + v.length_m / 2, v.center_y_m + v.width_m / 2, clearance, 1.40)]
    dx, dy = 0.32 * v.length_m, 0.42 * v.width_m
    for i, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        cx, cy = v.center_x_m + sx * dx, v.center_y_m + sy * dy
        out.append(StaticBox(f"{v.vehicle_id}_tyre{i}", cx - 0.275, cy - 0.14, cx + 0.275, cy + 0.14, 0.0, 0.62))
    return out


def garage_boxes(bounds=(0.0, 0.0, 6.0, 4.0), with_car: bool = True) -> Tuple[List[StaticBox], List[VehicleFootprint]]:
    x0, y0, x1, y1 = bounds
    t = 0.10
    boxes = [
        StaticBox("wall_s", x0 - t, y0 - t, x1 + t, y0, 0.0, 1.2),
        StaticBox("wall_n", x0 - t, y1, x1 + t, y1 + t, 0.0, 1.2),
        StaticBox("wall_w", x0 - t, y0, x0, y1, 0.0, 1.2),
        StaticBox("wall_e", x1, y0, x1 + t, y1, 0.0, 1.2),
        # workbench along the north wall: top on four legs (the rover fits under the top)
        StaticBox("bench_top", 1.2, 3.45, 3.2, 3.95, 0.75, 0.90),
        StaticBox("bench_leg0", 1.2, 3.45, 1.26, 3.51, 0.0, 0.75),
        StaticBox("bench_leg1", 3.14, 3.45, 3.2, 3.51, 0.0, 0.75),
        StaticBox("bench_leg2", 1.2, 3.89, 1.26, 3.95, 0.0, 0.75),
        StaticBox("bench_leg3", 3.14, 3.89, 3.2, 3.95, 0.0, 0.75),
        StaticBox("tool_chest", 0.05, 3.3, 0.75, 3.95, 0.0, 1.0),
        StaticBox("shelf", 5.45, 2.6, 5.95, 3.95, 0.0, 1.8),
        StaticBox("bin", 5.5, 0.05, 5.95, 0.5, 0.0, 0.7),
    ]
    vehicles = []
    if with_car:
        car = VehicleFootprint("sedan", center_x_m=3.1, center_y_m=1.85)
        vehicles.append(car)
        boxes += _car_boxes(car)
    return boxes, vehicles


def _free_spot(rng: random.Random, bounds, boxes, placed: List[SimObject], radius: float,
               region: Optional[Tuple[float, float, float, float]] = None, min_gap: float = 0.10,
               tries: int = 400) -> Optional[Tuple[float, float]]:
    x0, y0, x1, y1 = region or bounds
    for _ in range(tries):
        x, y = rng.uniform(x0 + radius, x1 - radius), rng.uniform(y0 + radius, y1 - radius)
        if any(b.inflated_contains(x, y, radius + 0.01) for b in boxes if b.blocks_rover):
            continue
        if any(math.hypot(x - o.x, y - o.y) < min_gap + radius + o.radius for o in placed):
            continue
        return x, y
    return None


_FASTENERS = [  # label, radius, height (M3 screw ... M12 bolt / washer)
    ("Screw", 0.003, 0.003), ("Screw", 0.004, 0.004), ("Nut", 0.005, 0.004), ("Nut", 0.0065, 0.005),
    ("Bolt", 0.006, 0.006), ("Bolt", 0.008, 0.008), ("Washer", 0.009, 0.002), ("Washer", 0.012, 0.003),
    ("Bolt", 0.010, 0.010),
]


def garage_scenario(seed: int = 0, difficulty: str = "full", bounds=(0.0, 0.0, 6.0, 4.0)) -> Scenario:
    """difficulty: 'open' (no car, few objects), 'full' (car + furniture), 'hard' (more clutter, edge cases)."""
    rng = random.Random(seed)
    with_car = difficulty != "open"
    boxes, vehicles = garage_boxes(bounds, with_car)
    counts = {
        "open": dict(fast=12, cluster=1, plastic=2, large=2, tall=1, big=0, under=0, edge=0),
        "full": dict(fast=18, cluster=2, plastic=3, large=3, tall=2, big=1, under=3, edge=2),
        "hard": dict(fast=26, cluster=3, plastic=5, large=4, tall=3, big=2, under=4, edge=4),
    }[difficulty]
    objs: List[SimObject] = []
    notes: List[str] = []
    start = (0.45, 0.45, 0.0)
    keep_clear = [SimObject(start[0], start[1], 0.25, 0.0, False, "_start")]

    def add(o: Optional[SimObject], tag: str) -> None:
        if o is not None:
            objs.append(o)
            notes.append(tag)

    def place(radius: float, region=None, min_gap: float = 0.10):
        return _free_spot(rng, bounds, boxes, objs + keep_clear, radius, region, min_gap)

    for _ in range(counts["fast"]):
        label, r, h = rng.choice(_FASTENERS)
        p = place(r)
        add(p and SimObject(p[0], p[1], r, h, True, label), "scattered")
    for _ in range(counts["cluster"]):          # 3 fasteners within ~4 cm (a dropped handful)
        p = place(0.03)
        if p:
            for k in range(3):
                label, r, h = rng.choice(_FASTENERS[:6])
                a = 2 * math.pi * k / 3
                add(SimObject(p[0] + 0.02 * math.cos(a), p[1] + 0.02 * math.sin(a), r, h, True, label), "cluster")
    for v in vehicles:                           # under the car body, between the tyres
        ux, uy = 0.24 * v.length_m, 0.34 * v.width_m
        region = (v.center_x_m - ux, v.center_y_m - uy, v.center_x_m + ux, v.center_y_m + uy)
        for _ in range(counts["under"]):
            label, r, h = rng.choice(_FASTENERS)
            p = place(r, region)
            add(p and SimObject(p[0], p[1], r, h, True, label), "under_car")
    for i in range(counts["edge"]):              # hugging a wall (some are genuinely unreachable)
        label, r, h = rng.choice(_FASTENERS)
        d = rng.choice([0.04, 0.10, 0.16])
        side = i % 4
        x0, y0, x1, y1 = bounds
        region = [(x0 + 1, y0 + d, x1 - 1, y0 + d + 0.001), (x0 + 1, y1 - d - 0.001, x1 - 1, y1 - d),
                  (x0 + d, y0 + 0.8, x0 + d + 0.001, y1 - 1.0), (x1 - d - 0.001, y0 + 0.8, x1 - d, y1 - 1.6)][side]
        p = place(0.0, region)
        add(p and SimObject(p[0], p[1], r, h, True, label), f"wall_{d:.2f}")
    for _ in range(counts["plastic"]):           # non-ferrous small: drum misses, arm must take it
        r, h = rng.uniform(0.010, 0.02), rng.uniform(0.016, 0.026)
        p = place(r)
        add(p and SimObject(p[0], p[1], r, h, False, "cap"), "plastic")
    for _ in range(counts["large"]):
        r, h = rng.uniform(0.028, 0.042), rng.uniform(0.035, 0.06)
        p = place(r, min_gap=0.15)
        add(p and SimObject(p[0], p[1], r, h, False, "box"), "large")
    for _ in range(counts["tall"]):
        r, h = rng.uniform(0.028, 0.04), rng.uniform(0.10, 0.22)
        p = place(r, min_gap=0.15)
        add(p and SimObject(p[0], p[1], r, h, False, "bottle"), "tall")
    for _ in range(counts["big"]):               # paint can: too wide for the gripper
        r, h = rng.uniform(0.07, 0.09), rng.uniform(0.10, 0.16)
        p = place(r, min_gap=0.2)
        add(p and SimObject(p[0], p[1], r, h, False, "paint_can"), "too_big")

    occl = []
    for v in vehicles:
        occl.append((v.center_x_m - v.length_m / 2, v.center_y_m - v.width_m / 2,
                     v.center_x_m + v.length_m / 2, v.center_y_m + v.width_m / 2))
    sc = Scenario(f"garage_{difficulty}_{seed}", bounds, start, objs, boxes, vehicles, occl, notes=notes)
    sc.expected = [expected_outcome(o, boxes) for o in objs]
    return sc


def coverage_waypoints(sc: Scenario, spacing_m: float = 0.22, wall_clearance_m: float = 0.07):
    """Boustrophedon exploration path for a scenario: tyres and furniture are holes,
    the car underbody is swept, rows stay clear of the walls.

    spacing 0.22 m: the FPV camera sees a ~0.26 m wide strip and the ToF cannot
    resolve fasteners, so rows must not leave gaps wider than the camera strip.
    The planner itself keeps 0.15 m from the bay edge; wall_clearance adds to that."""
    from dock_server.planning.coverage_planner import TwoLayerCoveragePlanner

    x0, y0, x1, y1 = sc.bounds
    planner = TwoLayerCoveragePlanner(
        bay_bounds_m=(x0 + wall_clearance_m, y0 + wall_clearance_m, x1 - wall_clearance_m, y1 - wall_clearance_m),
        sweep_spacing_m=spacing_m, obstacle_inflation_m=0.22,
    )
    for v in sc.vehicles:
        planner.add_vehicle(v)
    car_parts = {b.name for v in sc.vehicles for b in sc.boxes if b.name.startswith(v.vehicle_id)}
    for b in sc.boxes:
        if b.blocks_rover and b.name not in car_parts and not b.name.startswith("wall"):
            planner.add_static_box(b.xmin, b.ymin, b.xmax, b.ymax)
    wps = planner.plan().waypoints
    return wps + wall_sweep(sc, wall_clearance_m + 0.15)


def wall_sweep(sc: Scenario, offset_m: float = 0.22, tooth_m: float = 0.30, depth_m: float = 0.12):
    """Sawtooth pass along the two long walls. Boustrophedon rows run parallel to them, so the
    camera (forward strip, +/-0.13 m) never looks at the last ~10 cm of floor by the wall; angling
    the rover towards the wall on each tooth brings that strip into view."""
    x0, y0, x1, y1 = sc.bounds
    out = []
    for wall_y, sign in ((y0, 1.0), (y1, -1.0)):
        xs = []
        x = x0 + offset_m
        while x <= x1 - offset_m:
            xs.append(x)
            x += tooth_m
        if sign < 0:
            xs.reverse()
        for k, x in enumerate(xs):
            d = offset_m + (depth_m if k % 2 else 0.0)
            out.append((x, wall_y + sign * d))
    return out
