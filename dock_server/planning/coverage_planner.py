"""Two-layer Polygon-With-Holes (PWH) Boustrophedon Cellular Decomposition (BCD) planner."""

from dataclasses import dataclass, field
import math
from typing import List, Optional, Tuple
from shapely.geometry import LineString, MultiPolygon, Polygon, box
from shapely.ops import unary_union


@dataclass
class VehicleFootprint:
    """Parked vehicle decomposed into 4 hard tire holes and 1 sweepable undercarriage."""
    vehicle_id: str
    center_x_m: float
    center_y_m: float
    length_m: float = 4.4
    width_m: float = 1.8
    heading_rad: float = 0.0

    def tire_polygons(self, inflate_m: float = 0.18) -> List[Polygon]:
        """Return 4 inflated tire contact patches as hard exclusion holes."""
        dx = 0.32 * self.length_m
        dy = 0.42 * self.width_m
        tire_w, tire_l = 0.28, 0.55
        c, s = math.cos(self.heading_rad), math.sin(self.heading_rad)

        tires: List[Polygon] = []
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                lx, ly = sx * dx, sy * dy
                wx = self.center_x_m + lx * c - ly * s
                wy = self.center_y_m + lx * s + ly * c
                tires.append(
                    box(wx - tire_l / 2, wy - tire_w / 2, wx + tire_l / 2, wy + tire_w / 2).buffer(
                        inflate_m
                    )
                )
        return tires

    def undercarriage_polygon(self) -> Polygon:
        """Central chassis belly between axles where longitudinal passes are allowed."""
        ux = 0.24 * self.length_m
        uy = 0.34 * self.width_m
        return box(
            self.center_x_m - ux,
            self.center_y_m - uy,
            self.center_x_m + ux,
            self.center_y_m + uy,
        )


@dataclass
class CoveragePlan:
    bay_bounds: Tuple[float, float, float, float]
    hard_obstacles: List[List[Tuple[float, float]]] = field(default_factory=list)
    undercarriage_zones: List[List[Tuple[float, float]]] = field(default_factory=list)
    waypoints: List[Tuple[float, float]] = field(default_factory=list)


class TwoLayerCoveragePlanner:
    """Generates BCD swaths around O_hard while enforcing longitudinal passes under O_under."""

    def __init__(
        self,
        bay_bounds_m: Tuple[float, float, float, float] = (0.0, 0.0, 6.0, 4.0),
        sweep_spacing_m: float = 0.18,
        obstacle_inflation_m: float = 0.18,
        bumper_hole_size_m: float = 0.25,
    ) -> None:
        self.bay_bounds = bay_bounds_m
        self.sweep_spacing_m = sweep_spacing_m
        self.obstacle_inflation_m = obstacle_inflation_m
        self.bumper_hole_size_m = bumper_hole_size_m

        self.vehicles: List[VehicleFootprint] = []
        self.static_obstacles: List[Polygon] = []
        self.bumper_obstacles: List[Polygon] = []

    def clear_obstacles(self) -> None:
        self.vehicles.clear()
        self.static_obstacles.clear()
        self.bumper_obstacles.clear()

    def add_vehicle(self, vehicle: VehicleFootprint) -> None:
        self.vehicles.append(vehicle)

    def add_static_box(self, xmin: float, ymin: float, xmax: float, ymax: float) -> None:
        self.static_obstacles.append(box(xmin, ymin, xmax, ymax).buffer(self.obstacle_inflation_m))

    def add_bumper_obstacle(self, x_m: float, y_m: float, theta_rad: float) -> None:
        """Punch a 250x250 mm hard-exclusion hole ahead of the rover when top bumper trips."""
        half = self.bumper_hole_size_m / 2.0
        cx = x_m + 0.14 * math.cos(theta_rad)
        cy = y_m + 0.14 * math.sin(theta_rad)
        self.bumper_obstacles.append(box(cx - half, cy - half, cx + half, cy + half))

    def _hard_union(self) -> Optional[Polygon | MultiPolygon]:
        holes: List[Polygon] = []
        holes.extend(self.static_obstacles)
        holes.extend(self.bumper_obstacles)
        for v in self.vehicles:
            holes.extend(v.tire_polygons(self.obstacle_inflation_m))
        if not holes:
            return None
        return unary_union(holes)

    def resolve_zone_label(self, x_m: float, y_m: float) -> str:
        from shapely.geometry import Point

        pt = Point(x_m, y_m)
        for v in self.vehicles:
            if v.undercarriage_polygon().contains(pt):
                return f"{v.vehicle_id}_Under_Chassis"
        return "Bay_Open_Floor"

    def _slice_boustrophedon(
        self, poly: Polygon | MultiPolygon, vertical_slices: bool = False
    ) -> List[Tuple[float, float]]:
        """Generate boustrophedon sweep waypoints across a Polygon/MultiPolygon."""
        if poly.is_empty:
            return []
        minx, miny, maxx, maxy = poly.bounds
        waypoints: List[Tuple[float, float]] = []
        reverse = False

        if not vertical_slices:
            # Horizontal (longitudinal X) passes
            y = miny + self.sweep_spacing_m * 0.5
            while y <= maxy - self.sweep_spacing_m * 0.25:
                line = LineString([(minx - 0.1, y), (maxx + 0.1, y)])
                inter = poly.intersection(line)
                segs = self._extract_segments(inter)
                segs.sort(key=lambda s: s[0][0], reverse=reverse)
                for p0, p1 in segs:
                    if reverse:
                        waypoints.extend([p1, p0])
                    else:
                        waypoints.extend([p0, p1])
                reverse = not reverse
                y += self.sweep_spacing_m
        else:
            x = minx + self.sweep_spacing_m * 0.5
            while x <= maxx - self.sweep_spacing_m * 0.25:
                line = LineString([(x, miny - 0.1), (x, maxy + 0.1)])
                inter = poly.intersection(line)
                segs = self._extract_segments(inter)
                segs.sort(key=lambda s: s[0][1], reverse=reverse)
                for p0, p1 in segs:
                    if reverse:
                        waypoints.extend([p1, p0])
                    else:
                        waypoints.extend([p0, p1])
                reverse = not reverse
                x += self.sweep_spacing_m

        return waypoints

    @staticmethod
    def _extract_segments(geom) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
        segs: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
        if geom.is_empty:
            return segs
        if geom.geom_type == "LineString":
            coords = list(geom.coords)
            if len(coords) >= 2 and geom.length > 0.08:
                segs.append(((float(coords[0][0]), float(coords[0][1])), (float(coords[-1][0]), float(coords[-1][1]))))
        elif geom.geom_type in ("MultiLineString", "GeometryCollection"):
            for g in geom.geoms:
                segs.extend(TwoLayerCoveragePlanner._extract_segments(g))
        return segs

    def plan(self) -> CoveragePlan:
        minx, miny, maxx, maxy = self.bay_bounds
        bay_poly = box(minx + 0.15, miny + 0.15, maxx - 0.15, maxy - 0.15)
        hard = self._hard_union()
        free_space = bay_poly.difference(hard) if hard is not None else bay_poly

        # Separate O_under (longitudinal-only passes) from open floor
        under_polys = [v.undercarriage_polygon() for v in self.vehicles]
        under_union = unary_union(under_polys) if under_polys else None

        waypoints: List[Tuple[float, float]] = []
        if under_union is not None:
            open_floor = free_space.difference(under_union)
            under_free = free_space.intersection(under_union)
            waypoints.extend(self._slice_boustrophedon(open_floor, vertical_slices=False))
            waypoints.extend(self._slice_boustrophedon(under_free, vertical_slices=False))
        else:
            waypoints.extend(self._slice_boustrophedon(free_space, vertical_slices=False))

        hard_coords: List[List[Tuple[float, float]]] = []
        if hard is not None:
            geoms = list(hard.geoms) if hasattr(hard, "geoms") else [hard]
            for g in geoms:
                if g.geom_type == "Polygon":
                    hard_coords.append([(float(x), float(y)) for x, y in g.exterior.coords])

        under_coords: List[List[Tuple[float, float]]] = []
        for up in under_polys:
            under_coords.append([(float(x), float(y)) for x, y in up.exterior.coords])

        return CoveragePlan(
            bay_bounds=self.bay_bounds,
            hard_obstacles=hard_coords,
            undercarriage_zones=under_coords,
            waypoints=waypoints,
        )
