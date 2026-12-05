"""Rotating time-of-flight head: frames -> world-frame points -> floor-object clusters.

Hardware model: a multizone ToF (default VL53L5CX, 4x4 zones at 60 Hz, 45 deg
square field of view) on an N20 gearmotor + AS5600 encoder stage that sweeps
+/-135 deg at 180 deg/s at the front of the chassis, pitched down by `tilt_deg`. Every zone is a beam with its own azimuth
and depression. The depressed rows hit flat floor at known ranges, so anything
standing on the floor pulls those returns in and shows up as a hit with height
z > 0. A frame covers a band of floor from ~0.1 m to ~0.9 m ahead of the head,
not a thin ring. That band is what lets the sweep find short objects while the
rover is moving. A single-zone sensor (VL53L1X) is `zone_grid=1`.

Why the front: the rover is <= 98 mm tall, so a head on the top deck cannot look
down past the deck edge. The chassis blocks the rear quadrant, hence +/-135 deg.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property
import math
from typing import Callable, List, Optional, Tuple

import numpy as np

from dock_server.comms.udp_protocol import ToFFramePacket
from dock_server.perception.tof_occlusion import SelfOcclusion

Pose = Tuple[float, float, float]  # x_m, y_m, theta_rad (world)


@dataclass(frozen=True)
class ToFGeometry:
    mount_x_m: float = 0.150      # head axis, rover frame (front bumper, ahead of the drum)
    mount_y_m: float = 0.0
    mount_height_m: float = 0.070
    tilt_deg: float = 12.0        # optical-axis depression below horizontal
    zone_grid: int = 4            # 4 -> 4x4 zones, 8 -> 8x8, 1 -> single-zone sensor
    fov_deg: float = 45.0         # square field of view of the whole zone array
    flip_rows: bool = False       # set during calibration so row 0 is the top of the view
    flip_cols: bool = False       # ... and col 0 is the left (+y) edge
    sweep_limit_deg: float = 135.0
    body_half_length_m: float = 0.14  # chassis footprint: returns from inside it are self-hits
    body_half_width_m: float = 0.12
    floor_tol_m: float = 0.008    # hits lower than this are floor
    max_hit_z_m: float = 0.14     # hits higher than this are overhead (car underbody, bench top): ignored
    min_range_m: float = 0.03
    max_range_m: float = 2.0
    # Range noise model, 1 sigma: sigma(d) = noise_a_m + noise_b * d.
    # VL53L5CX DS13754 Rev 13, Table 21 (4x4 30 Hz, 201-4000 mm): +/-4 % white, +/-5 % 17 % grey in the dark,
    # +/-7-8 % at 5 klx, quoted at 2.7 sigma including bias -> <= 1.5-3 % sigma. Independent bench data
    # (Caroleo et al., Sensors 2026, 8x8 15 Hz) measured 3-7 mm repeatability at 25-60 cm on grey/dark
    # materials. Default: 2 mm + 1 % (8 mm at the 0.64 m floor ring). Replace with the per-unit fit from
    # `python -m dock_server.tools.calibrate_tof_floor`.
    noise_a_m: float = 0.002
    noise_b: float = 0.010
    # Per-zone range offsets (m), subtracted from every reading. ST quotes no per-zone bias; bench units show
    # 18-30 mm offsets and a ~15 min thermal warm-up drift. Measured on bare floor by the calibration tool.
    zone_offset_m: Tuple[float, ...] = ()
    # Zones that see the rover's own drum/deck at some head angles (from the CAD, see tof_occlusion.py).
    self_occlusion: Optional[SelfOcclusion] = None

    def range_sigma(self, d_m: float) -> float:
        return self.noise_a_m + self.noise_b * d_m

    @property
    def tilt_rad(self) -> float:
        return math.radians(self.tilt_deg)

    @property
    def sweep_span_deg(self) -> float:
        return 2.0 * self.sweep_limit_deg

    @cached_property
    def zone_beams(self) -> Tuple[Tuple[float, float], ...]:
        """(azimuth offset, depression) in radians for every zone index, row-major.

        Each zone is a ray at elevation v / azimuth h in the sensor frame
        (row 0 = top, col 0 = left), and the sensor is pitched down by `tilt_deg`.
        The exact 3-D direction is used, so an off-centre zone dips slightly
        less than tilt + v. This matches Gazebo's gpu_lidar ray layout.
        """
        g = self.zone_grid
        pitch = math.radians(self.fov_deg / g) if g > 1 else 0.0
        ct, st = math.cos(self.tilt_rad), math.sin(self.tilt_rad)
        beams = []
        for idx in range(g * g):
            r, c = divmod(idx, g)
            if self.flip_rows:
                r = g - 1 - r
            if self.flip_cols:
                c = g - 1 - c
            v = ((g - 1) / 2.0 - r) * pitch      # elevation, + up
            h = ((g - 1) / 2.0 - c) * pitch      # azimuth, + left
            x, y, z = math.cos(v) * math.cos(h), math.cos(v) * math.sin(h), math.sin(v)
            xp, zp = x * ct + z * st, -x * st + z * ct   # pitch down by tilt about +y
            beams.append((math.atan2(y, xp), math.atan2(-zp, math.hypot(xp, y))))
        return tuple(beams)

    def physical_zone(self, idx: int) -> int:
        """Data index -> physical zone (row-major, row 0 top, col 0 left), undoing flip_rows/cols."""
        g = self.zone_grid
        r, c = divmod(idx, g)
        if self.flip_rows:
            r = g - 1 - r
        if self.flip_cols:
            c = g - 1 - c
        return r * g + c

    def zone_occluded(self, head_deg: float, idx: int) -> bool:
        return self.self_occlusion is not None and self.self_occlusion.occluded(head_deg, self.physical_zone(idx))

    def body_contains(self, rx: float, ry: float, margin: float = 0.02) -> bool:
        """True if a rover-frame point lies on the rover itself (self-hits from the head)."""
        return abs(rx) <= self.body_half_length_m + margin and abs(ry) <= self.body_half_width_m + margin

    def floor_band_m(self) -> Tuple[float, float]:
        """Horizontal (near, far) distance from the head where beams meet flat floor."""
        dists = [self.mount_height_m / math.tan(d) for _, d in self.zone_beams if d > math.radians(0.5)]
        dists = [d for d in dists if d * 1.0 <= self.max_range_m]
        return (min(dists), max(dists)) if dists else (float("inf"), float("inf"))

    def look_distance_m(self, min_object_height_m: float = 0.015) -> float:
        """Horizontal distance from the head where an object this short registers in every zone of a row.

        A beam with depression d hits an object of height H at distance s as an
        *object* return (floor_tol <= z <= H) when
        (h - H)/tan d <= s <= (h - floor_tol)/tan d. Intersect that window over
        all columns of a row, take the farthest row whose window is non-empty,
        and park objects at its middle for a re-look.
        """
        g = self.zone_grid
        h, H, tol = self.mount_height_m, min_object_height_m, self.floor_tol_m
        best = None
        for r in range(g):
            deps = [d for _, d in self.zone_beams[r * g:(r + 1) * g]]
            if min(deps) <= math.radians(0.5):
                continue
            lo = max((h - H) / math.tan(d) for d in deps)
            hi = min((h - tol) / math.tan(d) for d in deps)
            if hi / math.cos(min(deps)) > self.max_range_m or lo >= hi:
                continue
            mid = 0.5 * (lo + hi)
            if best is None or mid > best:
                best = mid
        return best if best is not None else 0.3

    def verify_distance_m(self, object_height_m: float, max_shadow_m: float = 0.15) -> float:
        """Horizontal head-to-spot distance for the post-grasp check: half a shadow length short of the
        floor ring. A shallow beam aimed at the ring passes over the spot at a height below the object, so
        an object still there cuts that beam short by up to the shadow length (H / tan(depression)). Many
        sigma, even for a 1-2 cm cap; an empty spot returns the bare floor range."""
        ring = self.floor_ring_m()
        deps = [d for _, d in self.zone_beams if d > math.radians(0.5)]
        dep = min(deps) if deps else self.tilt_rad
        shadow = min(max_shadow_m, object_height_m / math.tan(dep))
        return max(0.05, ring - 0.5 * shadow)

    def floor_ring_m(self) -> float:
        """Horizontal distance from the head where the shallowest floor-hitting row meets the floor
        (inner columns). Floor returns there are positive evidence that a spot is empty."""
        g = self.zone_grid
        best = None
        for r in range(g):
            deps = [d for _, d in self.zone_beams[r * g:(r + 1) * g]]
            if min(deps) <= math.radians(0.5):
                continue
            s = min(self.mount_height_m / math.tan(d) for d in deps)
            if s / math.cos(max(deps)) > self.max_range_m:
                continue
            if best is None or s > best:
                best = s
        return best if best is not None else 0.3

    def beam_to_rover(self, head_rad: float, dist_m: float, az_off: float = 0.0, depression: Optional[float] = None
                      ) -> Tuple[float, float, float]:
        """Return (x, y, z) of a beam hit in the rover frame (z above floor)."""
        dep = self.tilt_rad if depression is None else depression
        horiz = dist_m * math.cos(dep)
        a = head_rad + az_off
        return (
            self.mount_x_m + horiz * math.cos(a),
            self.mount_y_m + horiz * math.sin(a),
            self.mount_height_m - dist_m * math.sin(dep),
        )


@dataclass(frozen=True)
class ToFHit:
    t_s: float
    x_m: float   # world
    y_m: float
    z_m: float   # above floor
    is_object: bool
    sx_m: float = 0.0  # sensor (head axis) world position when the frame was taken
    sy_m: float = 0.0
    fx_m: float = math.nan   # where this beam meets flat floor (world), NaN if it never does in range
    fy_m: float = math.nan
    deficit_m: float = math.nan  # expected floor slant range - measured range (> 0: something in the way)
    sigma_m: float = 0.0         # 1-sigma range noise of this reading (sensor model)
    z_sigma_m: float = 0.0       # ... projected on height: sigma * sin(depression)


@dataclass
class ObjectCluster:
    x_m: float
    y_m: float
    height_m: float      # tallest hit seen (a lower bound for things taller than the head)
    extent_m: float      # footprint diameter estimate
    n_hits: int
    t_s: float

    @property
    def size_class(self) -> str:
        return size_class(self.height_m, self.extent_m)


def size_class(height_m: float, extent_m: float) -> str:
    """Coarse physical class from what a ToF sweep can measure."""
    if height_m >= 0.060:
        return "tall"
    if extent_m > 0.060 or height_m >= 0.030:
        return "large"
    return "small"


class ToFScanProcessor:
    """Turns ToF frames plus rover pose into object clusters, one sweep at a time."""

    def __init__(self, geometry: Optional[ToFGeometry] = None, cluster_eps_m: float = 0.045, min_hits: int = 3) -> None:
        # min_hits 3: real VL53L5CX data has ghost returns; two of them landing close together in one
        # sweep must not become an "object" worth driving over to inspect
        self.geom = geometry or ToFGeometry()
        self.cluster_eps_m = cluster_eps_m
        self.min_hits = min_hits
        self.min_density_m = 0.012   # need >= 1 hit per 1.2 cm of cluster spread
        self.hits: List[ToFHit] = []
        # ignore_fn(x, y, z) -> True for returns from known static structure (walls, furniture, tyres)
        self.ignore_fn: Optional[Callable[[float, float, float], bool]] = None
        self._swept_deg = 0.0
        self._last_angle: Optional[float] = None

    # -- ingestion -----------------------------------------------------------
    def add_frame(self, frame: ToFFramePacket, t_s: float, pose: Pose) -> List[ToFHit]:
        """Add one frame taken while the rover was at `pose` (the pose at t_s)."""
        head = frame.angle_rad
        self._track_sweep(head)
        g = self.geom
        beams = g.zone_beams
        if len(frame.zones_mm) != len(beams):
            raise ValueError(f"frame has {len(frame.zones_mm)} zones, geometry expects {len(beams)}")
        px, py, th = pose
        c, s = math.cos(th), math.sin(th)
        sx = px + c * g.mount_x_m - s * g.mount_y_m
        sy = py + s * g.mount_x_m + c * g.mount_y_m
        out = []
        offsets = g.zone_offset_m if len(g.zone_offset_m) == len(beams) else None
        head_deg = math.degrees(head)
        for k, ((az, dep), mm) in enumerate(zip(beams, frame.zones_mm)):
            if mm == 0:
                continue
            if g.zone_occluded(head_deg, k):   # looking at the rover's own drum/deck
                continue
            d = mm * 1e-3 - (offsets[k] if offsets else 0.0)
            if d < g.min_range_m or d > g.max_range_m:
                continue
            rx, ry, z = g.beam_to_rover(head, d, az, dep)
            if z < -0.02:  # below floor: multipath / glare
                continue
            if g.body_contains(rx, ry):  # the head looking back at its own chassis
                continue
            if z > g.max_hit_z_m:        # overhead structure, never a floor object
                continue
            wx, wy = px + c * rx - s * ry, py + s * rx + c * ry
            if self.ignore_fn is not None and self.ignore_fn(wx, wy, z):
                continue
            fx = fy = deficit = math.nan
            if dep > math.radians(0.5):
                d_floor = g.mount_height_m / math.sin(dep)
                if d_floor <= g.max_range_m:
                    frx, fry, _ = g.beam_to_rover(head, d_floor, az, dep)
                    fx, fy = px + c * frx - s * fry, py + s * frx + c * fry
                    deficit = d_floor - d
            sig = g.range_sigma(d)
            z_sig = sig * abs(math.sin(dep))
            # a return is "object" only if it stands clear of the floor by the threshold AND 3 sigma of
            # its own height noise (steep rows see more height noise per mm of range noise)
            is_obj = z >= max(g.floor_tol_m, 3.0 * z_sig)
            hit = ToFHit(t_s, wx, wy, z, is_obj, sx, sy, fx, fy, deficit, sig, z_sig)
            self.hits.append(hit)
            out.append(hit)
        return out

    def _track_sweep(self, angle_rad: float) -> None:
        if self._last_angle is not None:
            d = math.atan2(math.sin(angle_rad - self._last_angle), math.cos(angle_rad - self._last_angle))
            self._swept_deg += abs(math.degrees(d))
        self._last_angle = angle_rad

    @property
    def swept_deg(self) -> float:
        """Head travel since the last `reset()`."""
        return self._swept_deg

    @property
    def sweep_complete(self) -> bool:
        return self._swept_deg >= self.geom.sweep_span_deg

    def reset(self) -> None:
        self.hits.clear()
        self._swept_deg = 0.0

    # -- clustering ----------------------------------------------------------
    def clusters(self) -> List[ObjectCluster]:
        obj = [h for h in self.hits if h.is_object]
        if len(obj) < self.min_hits:
            return []
        pts = np.array([[h.x_m, h.y_m] for h in obj])
        labels = _connected_components(pts, self.cluster_eps_m)
        out: List[ObjectCluster] = []
        for lab in range(labels.max() + 1):
            idx = np.where(labels == lab)[0]
            if len(idx) < self.min_hits:
                continue
            members = [obj[i] for i in idx]
            p = pts[idx]
            # Density: a real object returns hits about as densely as the beams sample it; ghost returns
            # (multipath/crosstalk) and noise tails chain into sparse clusters (3-4 hits over 3-9 cm).
            spread = float(np.max(np.linalg.norm(p - np.median(p, axis=0), axis=1)) * 2.0)
            if len(idx) < math.ceil(spread / self.min_density_m):
                continue
            centroid = np.median(p, axis=0)
            # Robust size: real ToF data carries ghost returns (multipath/crosstalk) and ~1 % range noise,
            # and a single stray hit next to a box must not make it "too wide for the gripper".
            radial = np.linalg.norm(p - centroid, axis=1)
            if len(idx) >= 5:
                extent = float(np.percentile(radial, 80) * 2.0)
            else:
                extent = float(np.max(radial) * 2.0) if len(idx) > 1 else 0.0
            # A ToF only sees the near face. For a round-ish object of radius R the
            # visible half-arc centroid sits 2R/pi in front of the true centre, so
            # push it away from the sensor (keeps views from different sides consistent).
            sensor = np.array([np.mean([m.sx_m for m in members]), np.mean([m.sy_m for m in members])])
            ray = centroid - sensor
            norm = float(np.linalg.norm(ray))
            centre = centroid + (ray / norm) * (2.0 / math.pi) * (extent / 2.0) if norm > 1e-6 else centroid
            out.append(
                ObjectCluster(
                    x_m=float(centre[0]),
                    y_m=float(centre[1]),
                    height_m=float(np.percentile([m.z_m for m in members], 90)) if len(members) >= 5
                    else max(m.z_m for m in members),
                    extent_m=extent,
                    n_hits=len(idx),
                    t_s=max(m.t_s for m in members),
                )
            )
        return out


def _connected_components(pts: np.ndarray, eps: float) -> np.ndarray:
    """Single-linkage labels for 2-D points (union-find over a KD-tree pair list)."""
    from scipy.spatial import cKDTree

    n = len(pts)
    parent = list(range(n))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b in cKDTree(pts).query_pairs(eps):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
    roots: dict = {}
    labels = np.empty(n, dtype=int)
    for i in range(n):
        labels[i] = roots.setdefault(find(i), len(roots))
    return labels
