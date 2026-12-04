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
from dock_server.perception.tof_scanner import ToFGeometry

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
    tof_noise_m: float = 0.003
    fpv_noise_m: float = 0.005
    fpv_period_steps: int = 5           # 10 Hz
    fpv_fov_forward_m: Tuple[float, float] = (0.12, 0.45)
    fpv_fov_lateral_m: float = 0.13
    drum_lever_arm_m: float = 0.115
    drum_half_width_m: float = 0.07
    drum_capture_depth_m: float = 0.03
    bin_lag_s: float = 0.78
    rover_radius_m: float = 0.15
    arm_taught: dict = field(default_factory=lambda: {"front": (0.20, 0.0), "left": (0.10, 0.18), "right": (0.10, -0.18)})
    arm_grasp_tol_m: float = 0.035
    arm_max_radius_m: float = 0.045     # gripper opening
    pose_error_m: float = 0.0          # 1-sigma of a slowly wandering localisation error (EKF stand-in)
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
        if self.pose_error_m > 0:
            # first-order Gauss-Markov error, 5 s correlation time
            a = math.exp(-self.dt / 5.0)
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
                break
        # DUM-E v1 has no grasp sensing: a completed program is "ok" either way.
        return ArmResult(True, "done", 8.5)

    # -- internals -------------------------------------------------------------
    def _move(self) -> None:
        v, w, _ = self._cmd
        x, y, th = self.pose
        nx = x + v * math.cos(th) * self.dt
        ny = y + v * math.sin(th) * self.dt
        blocked = any(
            o.on_floor and o.height > 0.05 and math.hypot(o.x - nx, o.y - ny) < self.rover_radius_m + o.radius
            for o in self.objects
        )
        self._bumper = blocked and v > 0
        if not blocked or v < 0:
            self.pose[0], self.pose[1] = nx, ny
        self.pose[2] = math.atan2(math.sin(th + w * self.dt), math.cos(th + w * self.dt))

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
        zones = []
        for az_off, dep in g.zone_beams:
            zones.append(self._cast(mx, my, th + head + az_off, dep))
        self._seq += 1
        pkt = ToFFramePacket(self._seq, int(self.t * 1e6), int(round(self._head_deg * 100)), tuple(zones))
        self._tof_q.append((pkt, self.t, self.get_pose()))

    def _cast(self, mx: float, my: float, az: float, dep: float) -> int:
        """Range in mm along one zone beam (0 = no target in range)."""
        g = self.geom
        h = g.mount_height_m
        ux, uy = math.cos(az), math.sin(az)
        tan_d = math.tan(dep)
        s_best = h / tan_d if dep > 1e-6 else float("inf")  # horizontal distance to the floor
        for o in self.objects:
            if not o.on_floor:
                continue
            dx, dy = o.x - mx, o.y - my
            proj = dx * ux + dy * uy
            perp2 = dx * dx + dy * dy - proj * proj
            if perp2 > o.radius ** 2 or proj <= 0:
                continue
            half = math.sqrt(o.radius ** 2 - perp2)
            s_in, s_out = max(0.0, proj - half), proj + half
            if s_in >= s_best:
                continue
            z_in = h - s_in * tan_d
            if 0.0 <= z_in <= o.height:
                s_hit = s_in
            elif z_in > o.height and dep > 1e-6:
                s_top = (h - o.height) / tan_d
                if s_top > s_out:
                    continue
                s_hit = s_top
            else:
                continue
            s_best = min(s_best, s_hit)
        if not math.isfinite(s_best):
            return 0
        slant = s_best / max(1e-6, math.cos(dep)) + self.rng.gauss(0.0, self.tof_noise_m)
        return int(slant * 1000) if g.min_range_m <= slant <= g.max_range_m else 0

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
                bin_id = 1 if o.radius < 0.006 else (2 if o.radius < 0.010 else 3)
                self._drops.append((self.t + self.bin_lag_s, bin_id))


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
