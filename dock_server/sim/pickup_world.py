"""Physics-light simulator for the pickup mission.

Simulates the rover's kinematics and bumper, the rotating ToF head (tilted beam
ray-cast against floor and cylinders), the FPV fastener detector, the magnetic
drum + bin-drop sensor, and the DUM-E arm acting at a taught location. It
implements the same `RoverIO` interface the mission uses on real hardware.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import random
from typing import Deque, List, Optional, Tuple

from dock_server.comms.udp_protocol import ToFFramePacket
from dock_server.manipulation.dume_client import ArmResult, pick_program
from dock_server.perception.tof_occlusion import SelfOcclusion
from dock_server.perception.tof_scanner import ToFGeometry
from dock_server.planning.geometry import StaticBox, footprint, ray_box, rect_hits_box

import numpy as np

Pose = Tuple[float, float, float]


@dataclass
class SimObject:
    x: float
    y: float
    radius: float
    height: float
    ferrous: bool
    label: str = "object"       # what the FPV detector would call it ("Bolt", ...)
    picked_by: Optional[str] = None
    picked_at: Optional[float] = None

    @property
    def on_floor(self) -> bool:
        return self.picked_by is None


@dataclass
class PickupWorld:
    objects: List[SimObject]
    pose: List[float] = field(default_factory=lambda: [0.4, 0.4, 0.0])
    geom: ToFGeometry = field(default_factory=ToFGeometry)
    dt: float = 1.0 / 120.0
    head_rate_dps: float = 180.0        # sweep speed of the head (back and forth over +/-135 deg)
    tof_rate_hz: float = 60.0           # VL53L5CX 4x4 max rate
    # Simulated VL53L5CX (see ToFGeometry.noise_* for the sources): 1-sigma range noise a + b*d,
    # zones that return no target, short multipath/crosstalk ghosts, and fixed per-zone offsets.
    tof_noise_a_m: float = 0.002
    tof_noise_b: float = 0.010
    tof_dropout: float = 0.03            # datasheet max-range spec is at a 90 % detection rate
    tof_outlier: float = 0.002           # fraction of returns replaced by a short ghost (0.3-0.95 x range)
    tof_zone_bias_m: Tuple[float, ...] = ()   # true per-zone offset added to every reading
    self_occlusion: Optional[SelfOcclusion] = None  # the real rover's drum/deck in the head's view (CAD mask)
    fpv_noise_m: float = 0.005
    fpv_period_steps: int = 5           # 10 Hz
    fpv_fov_forward_m: Tuple[float, float] = (0.12, 0.45)
    fpv_fov_lateral_m: float = 0.13
    drum_lever_arm_m: float = 0.115
    drum_half_width_m: float = 0.07
    drum_capture_depth_m: float = 0.03
    bin_lag_s: dict = field(default_factory=lambda: {1: 0.65, 2: 0.78, 3: 0.92})   # drum -> piezo, per bin
    rover_radius_m: float = 0.15
    arm_taught: dict = field(default_factory=lambda: {"front": (0.24, 0.0), "left": (0.10, 0.18), "right": (0.10, -0.18)})
    arm_grasp_tol_m: float = 0.035
    arm_max_radius_m: float = 0.045     # gripper opening
    pose_error_m: float = 0.0          # 1-sigma of a slowly wandering localisation error (EKF stand-in)
    boxes: List[StaticBox] = field(default_factory=list)          # walls, furniture, tyres, car body
    occlusion_zones: List[Tuple[float, float, float, float]] = field(default_factory=list)  # CCTV-blind areas
    occluded_pose_error_m: float = 0.04  # EKF drift bound while CCTV cannot see the rover (Phase 2 gate: 80 mm)
    odom_drift_per_m: float = 0.03       # dead-reckoning random walk, metres per sqrt(metre) driven
    seed: int = 7

    def __post_init__(self) -> None:
        self.rng = random.Random(self.seed)
        self.t = 0.0
        self.step_idx = 0
        self._cmd = (0.0, 0.0, 0)
        self._head_deg = 0.0
        self._head_dir = 1.0
        self._tof_accum = 0.0
        self._tof_q: List[Tuple[ToFFramePacket, float, Pose]] = []
        self._fpv_q: List[Tuple[str, float, float, float, Pose]] = []
        self._drops: Deque[Tuple[float, int]] = deque()
        self._seq = 0
        self._bumper = False
        self._pose_err = [0.0, 0.0]
        self.bumps = 0
        self.stalls = 0      # control ticks spent blocked without a bumper press
        self._cache_objects()

    @classmethod
    def from_scenario(cls, sc, **kw) -> "PickupWorld":
        return cls(objects=sc.objects, pose=list(sc.rover_pose), boxes=list(sc.boxes),
                   occlusion_zones=list(sc.occlusion_zones), **kw)

    def _cache_objects(self) -> None:
        self._ox = np.array([o.x for o in self.objects], dtype=float)
        self._oy = np.array([o.y for o in self.objects], dtype=float)
        self._or = np.array([o.radius for o in self.objects], dtype=float)
        self._oh = np.array([o.height for o in self.objects], dtype=float)

    def _floor_mask(self) -> np.ndarray:
        return np.array([o.on_floor for o in self.objects], dtype=bool)

    def occluded(self) -> bool:
        x, y = self.pose[0], self.pose[1]
        return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in self.occlusion_zones)

    # -- RoverIO -------------------------------------------------------------
    def now(self) -> float:
        return self.t

    def get_pose(self) -> Pose:
        """The *estimated* pose (what the EKF would report)."""
        return (self.pose[0] + self._pose_err[0], self.pose[1] + self._pose_err[1], self.pose[2])

    def drive(self, v: float, w: float, drum_pwm: int) -> None:
        self._cmd = (max(-0.3, min(0.3, v)), max(-1.8, min(1.8, w)), drum_pwm)

    def bumper(self) -> bool:
        return self._bumper

    def pose_sigma(self) -> float:
        """1-sigma position uncertainty the EKF would report (grows while CCTV is blind)."""
        if self.occlusion_zones and self.occluded():
            return 2 * self.occluded_pose_error_m
        return max(self.pose_error_m, 0.005)

    def poll_tof(self):
        q, self._tof_q = self._tof_q, []
        return q

    def poll_fpv(self):
        q, self._fpv_q = self._fpv_q, []
        return q

    def poll_bin_drops(self) -> List[int]:
        out = []
        while self._drops and self._drops[0][0] <= self.t:
            out.append(self._drops.popleft()[1])
        return out

    def wait(self, seconds: float) -> None:
        """Stand still for `seconds` (used while the arm runs)."""
        self.drive(0.0, 0.0, 0)
        for _ in range(max(1, int(seconds / self.dt))):
            self.step()

    def step(self) -> None:
        if self.occlusion_zones and self.occluded():
            # CCTV blind: dead reckoning drifts with distance driven (wheel slip ~3 %, the DC-EKF
            # gate is 80 mm over 2.5 m), not with time - a parked rover does not drift.
            v, w, _ = self._cmd
            ds = (abs(v) + 0.05 * abs(w)) * self.dt
            q = self.odom_drift_per_m * math.sqrt(ds) * 0.25 if ds > 0 else 0.0
            lim = 2 * self.occluded_pose_error_m
            self._pose_err = [max(-lim, min(lim, e + self.rng.gauss(0, q))) for e in self._pose_err]
        elif self.pose_error_m > 0 or any(self._pose_err):
            # first-order Gauss-Markov error, 5 s correlation (0.5 s right after CCTV re-acquires)
            tau = 5.0 if max(abs(e) for e in self._pose_err) <= 2.5 * max(self.pose_error_m, 1e-3) else 0.5
            a = math.exp(-self.dt / tau)
            q = self.pose_error_m * math.sqrt(1 - a * a)
            self._pose_err = [a * e + self.rng.gauss(0, q) for e in self._pose_err]
        self._move()
        self._tof_sample()
        if self.step_idx % self.fpv_period_steps == 0:
            self._fpv_frame()
        self._drum()
        self.t += self.dt
        self.step_idx += 1

    # -- arm -----------------------------------------------------------------
    def arm_pick(self, location: str, stow: str) -> ArmResult:
        pick_program(location, stow)
        tx, ty = self.arm_taught[location]
        x, y, th = self.pose
        wx = x + math.cos(th) * tx - math.sin(th) * ty
        wy = y + math.sin(th) * tx + math.cos(th) * ty
        for o in self.objects:
            if o.on_floor and math.hypot(o.x - wx, o.y - wy) <= self.arm_grasp_tol_m and o.radius <= self.arm_max_radius_m:
                o.picked_by = "arm"
                o.picked_at = self.t
                break
        # DUM-E v1 has no grasp sensing: a completed program is "ok" either way.
        return ArmResult(True, "done", 8.5)

    # -- internals -------------------------------------------------------------
    def _collides(self, x: float, y: float, th: float, front_only: bool = False) -> bool:
        """front_only: test just the bumper strip (front 5 cm of the footprint, incl. the ToF head)."""
        if front_only:
            from dock_server.planning.geometry import BODY_HALF_W, HEAD_REACH_X, rect_corners
            corners = rect_corners(x, y, th, HEAD_REACH_X, -(HEAD_REACH_X - 0.05), BODY_HALF_W)
        else:
            corners = footprint(x, y, th)
        if any(rect_hits_box(corners, b) for b in self.boxes if b.blocks_rover):
            return True
        # objects taller than the chassis clearance (30 mm) block the body; approximated as boxes
        for o in self.objects:
            if o.on_floor and o.height > 0.03 and abs(o.x - x) < 0.5 and abs(o.y - y) < 0.5:
                if rect_hits_box(corners, StaticBox("o", o.x - o.radius, o.y - o.radius, o.x + o.radius, o.y + o.radius)):
                    return True
        return False

    def _move(self) -> None:
        v, w, _ = self._cmd
        x, y, th = self.pose
        if v == 0.0 and w == 0.0:
            self._bumper = False
            return
        nx = x + v * math.cos(th) * self.dt
        ny = y + v * math.sin(th) * self.dt
        nth = math.atan2(math.sin(th + w * self.dt), math.cos(th + w * self.dt))
        if self._collides(nx, ny, nth):
            # The rover stalls. Only a contact on the front bumper strip presses the switch;
            # a rear or side contact just stops the wheels (seen as a stall by the dock).
            front = self._collides(nx, ny, nth, front_only=True)
            if front and not self._bumper:
                self.bumps += 1
            if not front:
                self.stalls += 1
            self._bumper = front
            return
        self._bumper = False
        self.pose[0], self.pose[1], self.pose[2] = nx, ny, nth

    def _tof_sample(self) -> None:
        g = self.geom
        lim = g.sweep_limit_deg
        self._head_deg += self._head_dir * self.head_rate_dps * self.dt
        if self._head_deg >= lim:
            self._head_deg, self._head_dir = lim, -1.0
        elif self._head_deg <= -lim:
            self._head_deg, self._head_dir = -lim, 1.0
        self._tof_accum += self.dt
        if self._tof_accum + 1e-9 < 1.0 / self.tof_rate_hz:
            return
        self._tof_accum = 0.0
        head = math.radians(self._head_deg)
        x, y, th = self.pose
        mx = x + math.cos(th) * g.mount_x_m - math.sin(th) * g.mount_y_m
        my = y + math.sin(th) * g.mount_x_m + math.cos(th) * g.mount_y_m
        zones = self._cast_frame(mx, my, th + head, self._head_deg)
        self._seq += 1
        pkt = ToFFramePacket(self._seq, int(self.t * 1e6), int(round(self._head_deg * 100)), tuple(zones))
        self._tof_q.append((pkt, self.t, self.get_pose()))

    def _cast_frame(self, mx: float, my: float, heading: float, head_deg: float = 0.0) -> tuple:
        """Ranges in mm for all zone beams of one frame (0 = no target in range). Vectorised over objects."""
        g = self.geom
        h = g.mount_height_m
        beams = g.zone_beams
        az = np.array([heading + a for a, _ in beams])
        dep = np.array([d for _, d in beams])
        tan_d = np.tan(dep)
        ux, uy = np.cos(az), np.sin(az)
        with np.errstate(divide="ignore"):
            s_best = np.where(dep > 1e-6, h / np.where(dep > 1e-6, tan_d, 1.0), np.inf)
        s_best = np.minimum(s_best, g.max_range_m)
        # cylinders standing on the floor
        if len(self.objects):
            near = self._floor_mask() & (np.abs(self._ox - mx) < g.max_range_m) & (np.abs(self._oy - my) < g.max_range_m)
            if near.any():
                ox, oy, r, H = self._ox[near], self._oy[near], self._or[near], self._oh[near]
                dx, dy = ox - mx, oy - my                                     # (N,)
                proj = ux[:, None] * dx + uy[:, None] * dy                    # (B, N)
                perp2 = dx * dx + dy * dy - proj * proj
                inside = (perp2 <= r * r) & (proj > 0)
                half = np.sqrt(np.clip(r * r - perp2, 0, None))
                s_in = np.maximum(0.0, proj - half)
                s_out = proj + half
                z_in = h - s_in * tan_d[:, None]
                side = inside & (z_in >= 0) & (z_in <= H)
                with np.errstate(divide="ignore", invalid="ignore"):
                    s_top = (h - H) / tan_d[:, None]
                top = inside & (z_in > H) & (dep[:, None] > 1e-6) & (s_top <= s_out)
                hit = np.where(side, s_in, np.where(top, s_top, np.inf))
                s_best = np.minimum(s_best, hit.min(axis=1))
        # static boxes: walls, furniture, tyres, car body
        out = []
        for i in range(len(beams)):
            sb = float(s_best[i])
            for b in self.boxes:
                d = ray_box(mx, my, h, float(ux[i]), float(uy[i]), float(tan_d[i]), b, sb)
                if d < sb:
                    sb = d
            occ = None
            if self.self_occlusion is not None:
                occ = self.self_occlusion.occluder_m(head_deg, g.physical_zone(i))
            if occ is None and (not math.isfinite(sb) or sb >= g.max_range_m):
                out.append(0)
                continue
            true = occ if occ is not None else sb / max(1e-6, math.cos(dep[i]))
            r = self.rng.random()
            if r < self.tof_dropout:
                out.append(0)
                continue
            if r < self.tof_dropout + self.tof_outlier:
                true *= self.rng.uniform(0.3, 0.95)
            slant = true + self.rng.gauss(0.0, self.tof_noise_a_m + self.tof_noise_b * true)
            if self.tof_zone_bias_m:
                slant += self.tof_zone_bias_m[i]
            out.append(int(slant * 1000) if g.min_range_m <= slant <= g.max_range_m else 0)
        return tuple(out)

    def _fpv_frame(self) -> None:
        x, y, th = self.pose
        c, s = math.cos(th), math.sin(th)
        for o in self.objects:
            if not (o.on_floor and o.ferrous):
                continue  # the YOLO model only knows fastener classes
            dx, dy = o.x - x, o.y - y
            rx, ry = c * dx + s * dy, -s * dx + c * dy
            near, far = self.fpv_fov_forward_m
            if near <= rx <= far and abs(ry) <= self.fpv_fov_lateral_m:
                self._fpv_q.append((
                    o.label, 0.85,
                    rx + self.rng.gauss(0, self.fpv_noise_m),
                    ry + self.rng.gauss(0, self.fpv_noise_m),
                    self.get_pose(),
                ))

    def _drum(self) -> None:
        if self._cmd[2] <= 0:
            return
        x, y, th = self.pose
        c, s = math.cos(th), math.sin(th)
        dxr, dyr = x + self.drum_lever_arm_m * c, y + self.drum_lever_arm_m * s
        for o in self.objects:
            if not (o.on_floor and o.ferrous and o.height < 0.03):
                continue
            dx, dy = o.x - dxr, o.y - dyr
            lon, lat = c * dx + s * dy, -s * dx + c * dy
            if abs(lon) <= self.drum_capture_depth_m and abs(lat) <= self.drum_half_width_m:
                o.picked_by = "drum"
                o.picked_at = self.t
                bin_id = 1 if o.radius < 0.006 else (2 if o.radius < 0.010 else 3)
                self._drops.append((self.t + self.bin_lag_s[bin_id], bin_id))
                self._drops = deque(sorted(self._drops))


class SimArm:
    """`Manipulator` that acts on the simulated world at the rover's taught location."""

    def __init__(self, world: PickupWorld) -> None:
        self.world = world
        self.calls: List[Tuple[str, str]] = []

    def pick_and_stow(self, location: str, stow: str = "right") -> ArmResult:
        self.calls.append((location, stow))
        return self.world.arm_pick(location, stow)

    def estop(self) -> None:
        pass

    def close(self) -> None:
        pass


def demo_world(seed: int = 7) -> PickupWorld:
    """A 3 x 2.5 m patch of garage floor with a mix of fasteners and other clutter."""
    objs = [
        SimObject(1.20, 0.55, 0.008, 0.008, True, "Bolt"),      # drum
        SimObject(1.75, 1.05, 0.006, 0.006, True, "Nut"),       # drum
        SimObject(0.85, 1.40, 0.012, 0.004, True, "Washer"),    # drum
        SimObject(2.30, 0.70, 0.030, 0.090, False, "bottle"),   # tall, arm
        SimObject(1.40, 1.90, 0.035, 0.040, False, "box"),      # large, arm
        SimObject(2.40, 1.70, 0.015, 0.020, False, "cap"),      # small non-ferrous: drum fails -> arm
    ]
    return PickupWorld(objects=objs, pose=[0.4, 0.4, 0.0], seed=seed)


def random_zone_bias(n_zones: int, sigma_m: float = 0.015, mean_m: float = 0.02, seed: int = 0) -> Tuple[float, ...]:
    """Per-zone offsets like a real unit's: a common offset (bench units: ~18-30 mm) plus zone scatter."""
    rng = random.Random(seed)
    return tuple(mean_m + rng.gauss(0.0, sigma_m) for _ in range(n_zones))


def calibrate_world_tof(world: "PickupWorld", seconds: float = 12.0):
    """Run the floor calibration the way an operator would: park the same rover (same sensor, same
    per-zone offsets) on a bare patch, sweep for `seconds`, fit offsets + noise model.
    Returns a ToFGeometry with the calibration applied."""
    from dataclasses import replace

    from dock_server.perception.tof_calibration import calibrate_floor

    bare = PickupWorld(objects=[], pose=[5.0, 5.0, 0.0], geom=world.geom, seed=world.seed + 1000,
                       tof_noise_a_m=world.tof_noise_a_m, tof_noise_b=world.tof_noise_b,
                       tof_dropout=world.tof_dropout, tof_outlier=world.tof_outlier,
                       tof_zone_bias_m=world.tof_zone_bias_m, self_occlusion=world.self_occlusion)
    frames = []
    bare.drive(0.0, 0.0, 0)
    for _ in range(int(seconds / bare.dt)):
        bare.step()
        frames += [pkt for pkt, _, _ in bare.poll_tof()]
    cal = calibrate_floor(frames, world.geom)
    return replace(world.geom, zone_offset_m=cal.zone_offset_m, noise_a_m=cal.noise_a_m, noise_b=cal.noise_b), cal
