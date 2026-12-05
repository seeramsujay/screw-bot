"""Gazebo Sim 8 (Harmonic) backend for the pickup mission: `RoverIO` over gz-transport.

The mission code is identical on the real rover, the Python simulator and
Gazebo. This class:

* runs Gazebo **in lockstep**: the world is paused, and every control tick asks
  for exactly `period / physics_step` physics steps. Runs are repeatable, and a
  slow machine just runs slower than real time instead of dropping data;
* drives the base (`/model/screw_bot/cmd_vel`) and sweeps the ToF head joint
  back and forth over +/-`sweep_limit_deg`, like the firmware does;
* turns the 4x4 `gpu_lidar` scans into `ToFFramePacket`s stamped with the head
  angle and rover pose at the scan's sim time;
* reports the chassis contact sensor as the bumper;
* emulates the parts Gazebo has no physics for. The **magnetic drum** removes
  ferrous objects that pass under it and emits a bin-drop event after the
  transit lag. The **FPV fastener detector** reports ferrous objects inside the
  camera's floor footprint (ground truth + noise, like a trained YOLO model);
* `GzArm` removes the object parked at DUM-E's taught location, after
  (optionally) running the real RGC/1 program on a DUM-E executor.

Pose: Gazebo's ground-truth rover pose plus an optional slowly wandering error,
standing in for the dock's EKF + CCTV estimate.
"""

from __future__ import annotations

from bisect import bisect_left
from collections import deque
import math
import os
from pathlib import Path
import random
import subprocess
import threading
import time
from typing import Deque, Dict, List, Optional, Sequence, Tuple

from dock_server.comms.udp_protocol import ToFFramePacket
from dock_server.manipulation.dume_client import ArmResult, pick_program

Pose = Tuple[float, float, float]
ROVER = "screw_bot"
REPO = Path(__file__).resolve().parents[2]
MODELS = REPO / "sim_gz" / "models"


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _interp(hist: Sequence[Tuple[float, Tuple[float, ...]]], t: float) -> Optional[Tuple[float, ...]]:
    """Linear interpolation in a time-sorted history (angles wrap-safe for the last element)."""
    if not hist:
        return None
    times = [h[0] for h in hist]
    i = bisect_left(times, t)
    if i <= 0:
        return hist[0][1]
    if i >= len(hist):
        return hist[-1][1]
    (t0, a), (t1, b) = hist[i - 1], hist[i]
    w = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
    out = [ai + w * (bi - ai) for ai, bi in zip(a[:-1], b[:-1])]
    da = math.atan2(math.sin(b[-1] - a[-1]), math.cos(b[-1] - a[-1]))
    out.append(a[-1] + w * da)
    return tuple(out)


def zones_from_scan(ranges: Sequence[float], grid: int, range_min: float, range_max: float) -> Tuple[int, ...]:
    """gpu_lidar order (bottom row first, right to left) -> zone order (top row first, left to right), mm."""
    if len(ranges) != grid * grid:
        raise ValueError(f"expected {grid * grid} rays, got {len(ranges)}")
    out = []
    for r in reversed(ranges):
        out.append(int(r * 1000) if math.isfinite(r) and range_min <= r <= range_max else 0)
    return tuple(out)


class GzProcess:
    """Starts `gz sim` paused on a world (headless by default) and stops it on exit."""

    def __init__(self, world_sdf: Path, gui: bool = False, verbose: int = 1, log: Optional[Path] = None) -> None:
        self.world_sdf = Path(world_sdf)
        self.gui = gui
        self.verbose = verbose
        self.log = log
        self.proc: Optional[subprocess.Popen] = None

    def __enter__(self) -> "GzProcess":
        env = dict(os.environ)
        env["GZ_SIM_RESOURCE_PATH"] = str(MODELS) + os.pathsep + env.get("GZ_SIM_RESOURCE_PATH", "")
        cmd = ["gz", "sim", "-v", str(self.verbose)]
        if not self.gui:
            cmd += ["-s", "--headless-rendering"]
        cmd.append(str(self.world_sdf))   # no -r: start paused, the bridge steps it
        out = open(self.log, "w") if self.log else subprocess.DEVNULL
        self.proc = subprocess.Popen(cmd, env=env, stdout=out, stderr=subprocess.STDOUT)
        return self

    def __exit__(self, *exc) -> bool:
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        return False


class GzRoverIO:
    def __init__(
        self,
        scenario: dict,
        control_hz: float = 50.0,
        physics_step_s: float = 0.004,
        head_rate_dps: float = 180.0,
        sweep_limit_deg: float = 135.0,
        zone_grid: int = 4,
        tof_range: Tuple[float, float] = (0.03, 2.0),
        drum_lever_arm_m: float = 0.115,
        drum_half_width_m: float = 0.07,
        drum_capture_depth_m: float = 0.03,
        drum_max_height_m: float = 0.03,
        bin_lag_s: Optional[Dict[int, float]] = None,
        fpv_fov_forward_m: Tuple[float, float] = (0.12, 0.45),
        fpv_fov_lateral_m: float = 0.13,
        fpv_noise_m: float = 0.005,
        fpv_hz: float = 10.0,
        pose_error_m: float = 0.0,
        tof_noise_a_m: float = 0.002,
        tof_noise_b: float = 0.010,
        tof_dropout: float = 0.03,
        tof_outlier: float = 0.002,
        tof_zone_bias_m: Tuple[float, ...] = (),
        seed: int = 7,
    ) -> None:
        from gz.msgs10.clock_pb2 import Clock
        from gz.msgs10.contacts_pb2 import Contacts
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.laserscan_pb2 import LaserScan
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.twist_pb2 import Twist
        from gz.transport13 import Node

        self._Twist, self._Double = Twist, Double
        self.world = scenario["world"]
        self.objects: Dict[str, dict] = {o["name"]: dict(o) for o in scenario["objects"]}
        self.period = 1.0 / control_hz
        self.physics_step_s = physics_step_s
        self.steps_per_tick = max(1, round(self.period / physics_step_s))
        self.head_rate = math.radians(head_rate_dps)
        self.sweep_limit = math.radians(sweep_limit_deg)
        self.zone_grid = zone_grid
        self.tof_range = tof_range
        self.drum = (drum_lever_arm_m, drum_half_width_m, drum_capture_depth_m, drum_max_height_m)
        self.bin_lag_s = bin_lag_s or {1: 0.65, 2: 0.78, 3: 0.92}
        self.fpv_fov_forward_m = fpv_fov_forward_m
        self.fpv_fov_lateral_m = fpv_fov_lateral_m
        self.fpv_noise_m = fpv_noise_m
        self.fpv_period = 1.0 / fpv_hz
        self.pose_error_m = pose_error_m
        self.rng = random.Random(seed)
        # VL53L5CX model applied here (the SDF gpu_lidar noise is near zero): same as the Python sim
        self.tof_noise = (tof_noise_a_m, tof_noise_b, tof_dropout, tof_outlier, tuple(tof_zone_bias_m))

        self._lock = threading.Lock()
        self._sim_t = 0.0
        self._true_pose: Optional[Pose] = None
        self._obj_xy: Dict[str, Tuple[float, float]] = {}
        self._removed: set[str] = set()
        self._head_hist: Deque[Tuple[float, Tuple[float]]] = deque(maxlen=400)
        self._pose_hist: Deque[Tuple[float, Tuple[float, float, float]]] = deque(maxlen=400)
        self._tof_q: List[Tuple[ToFFramePacket, float, Pose]] = []
        self._fpv_q: List[Tuple[str, float, float, float, Pose]] = []
        self._drops: Deque[Tuple[float, int]] = deque()
        self._bumper_until = -1.0
        self._cmd = (0.0, 0.0, 0)
        self._head_dir = 1.0
        self._pose_err = [0.0, 0.0]
        self._next_fpv = 0.0
        self._tof_seq = 0
        self.picked: Dict[str, str] = {}   # object name -> "drum" | "arm"
        self.picked_at: Dict[str, float] = {}
        self.bumps = 0
        self._bump_active = False
        self.occlusion_zones = [tuple(z) for z in scenario.get("occlusion_zones", [])]
        self.occluded_pose_error_m = 0.04

        self.node = Node()
        w = self.world
        subs = [
            (Clock, f"/world/{w}/clock", self._on_clock),
            (Pose_V, f"/world/{w}/pose/info", self._on_poses),
            (Model, f"/world/{w}/model/{ROVER}/joint_state", self._on_joints),
            (LaserScan, f"/{ROVER}/tof", self._on_scan),
            (Contacts, f"/world/{w}/model/{ROVER}/link/chassis/sensor/bumper/contact", self._on_contacts),
        ]
        for typ, topic, cb in subs:
            if not self.node.subscribe(typ, topic, cb):
                raise RuntimeError(f"cannot subscribe to {topic}")
        self._pub_cmd = self.node.advertise(f"/model/{ROVER}/cmd_vel", Twist)
        self._pub_head = self.node.advertise(f"/model/{ROVER}/joint/head_yaw/cmd_vel", Double)

    # -- start-up -------------------------------------------------------------------
    def wait_ready(self, timeout_s: float = 60.0) -> None:
        """Wait for the world to answer, then step until pose and lidar data flow."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self._control(multi_step=1):
                break
            time.sleep(0.25)
        else:
            raise TimeoutError(f"Gazebo world {self.world!r} did not come up")
        while time.monotonic() < deadline:
            self._control(multi_step=self.steps_per_tick)
            time.sleep(0.05)
            with self._lock:
                ready = self._true_pose is not None and self._tof_seq > 0 and self._head_hist
            if ready:
                self.poll_tof()
                return
        raise TimeoutError("no pose / ToF data from Gazebo (is the Sensors system rendering?)")

    # -- RoverIO -------------------------------------------------------------------------
    def now(self) -> float:
        with self._lock:
            return self._sim_t

    def get_pose(self) -> Pose:
        with self._lock:
            x, y, th = self._true_pose
        return (x + self._pose_err[0], y + self._pose_err[1], th)

    def drive(self, v: float, w: float, drum_pwm: int) -> None:
        self._cmd = (max(-0.3, min(0.3, v)), max(-1.8, min(1.8, w)), int(drum_pwm))

    def bumper(self) -> bool:
        with self._lock:
            return self._sim_t <= self._bumper_until

    def pose_sigma(self) -> float:
        with self._lock:
            x, y = self._true_pose[0], self._true_pose[1]
        if any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in self.occlusion_zones):
            return 2 * self.occluded_pose_error_m
        return max(self.pose_error_m, 0.005)

    def poll_tof(self):
        with self._lock:
            q, self._tof_q = self._tof_q, []
        return q

    def poll_fpv(self):
        q, self._fpv_q = self._fpv_q, []
        return q

    def poll_bin_drops(self) -> List[int]:
        out = []
        t = self.now()
        while self._drops and self._drops[0][0] <= t:
            out.append(self._drops.popleft()[1])
        return out

    def wait(self, seconds: float) -> None:
        self.drive(0.0, 0.0, 0)
        for _ in range(max(1, int(round(seconds / self.period)))):
            self.step()

    def step(self) -> None:
        v, w, _ = self._cmd
        tw = self._Twist()
        tw.linear.x, tw.angular.z = v, w
        self._pub_cmd.publish(tw)
        self._sweep_head()

        target = self.now() + self.steps_per_tick * self.physics_step_s - 1e-6
        if not self._control(multi_step=self.steps_per_tick):
            raise RuntimeError("Gazebo world control request failed")
        deadline = time.monotonic() + 5.0
        while self.now() < target and time.monotonic() < deadline:
            time.sleep(0.0005)

        self._update_pose_error()
        self._drum()
        self._fpv()

    # -- arm effect ------------------------------------------------------------------------
    def remove_object_near_rover(self, rover_xy: Tuple[float, float], tol_m: float, max_radius_m: float, how: str) -> Optional[str]:
        with self._lock:
            x, y, th = self._true_pose
            objs = dict(self._obj_xy)
        tx, ty = rover_xy
        wx, wy = x + math.cos(th) * tx - math.sin(th) * ty, y + math.sin(th) * tx + math.cos(th) * ty
        for name, (ox, oy) in objs.items():
            o = self.objects[name]
            if math.hypot(ox - wx, oy - wy) <= tol_m and o["radius"] <= max_radius_m:
                self._remove(name, how)
                return name
        return None

    # -- internals -------------------------------------------------------------------------------
    def _control(self, multi_step: int) -> bool:
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.world_control_pb2 import WorldControl

        req = WorldControl()
        req.pause = True
        req.multi_step = multi_step
        ok, rep = self.node.request(f"/world/{self.world}/control", req, WorldControl, Boolean, 3000)
        return bool(ok and rep.data)

    def _remove(self, name: str, how: str) -> None:
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.entity_pb2 import Entity

        req = Entity()
        req.name = name
        req.type = Entity.MODEL
        self.node.request(f"/world/{self.world}/remove", req, Entity, Boolean, 3000)
        with self._lock:
            self._removed.add(name)
            self._obj_xy.pop(name, None)
        self.picked[name] = how
        self.picked_at[name] = self.now()

    def _sweep_head(self) -> None:
        with self._lock:
            ang = self._head_hist[-1][1][0] if self._head_hist else 0.0
        if ang >= self.sweep_limit:
            self._head_dir = -1.0
        elif ang <= -self.sweep_limit:
            self._head_dir = 1.0
        msg = self._Double()
        msg.data = self._head_dir * self.head_rate
        self._pub_head.publish(msg)

    def _update_pose_error(self) -> None:
        """Same model as the Python simulator: drift while CCTV is blind (under the car),
        quick correction after re-acquisition, slow wander otherwise."""
        with self._lock:
            x, y = self._true_pose[0], self._true_pose[1]
        if any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in self.occlusion_zones):
            v, w, _ = self._cmd
            ds = (abs(v) + 0.05 * abs(w)) * self.period      # drift with distance driven, not time
            q = 0.03 * math.sqrt(ds) * 0.25 if ds > 0 else 0.0
            lim = 2 * self.occluded_pose_error_m
            self._pose_err = [max(-lim, min(lim, e + self.rng.gauss(0, q))) for e in self._pose_err]
            return
        if self.pose_error_m <= 0 and not any(self._pose_err):
            return
        tau = 5.0 if max(abs(e) for e in self._pose_err) <= 2.5 * max(self.pose_error_m, 1e-3) else 0.5
        a = math.exp(-self.period / tau)
        q = self.pose_error_m * math.sqrt(1 - a * a)
        self._pose_err = [a * e + self.rng.gauss(0, q) for e in self._pose_err]

    def _drum(self) -> None:
        if self._cmd[2] <= 0:
            return
        lever, half_w, depth, max_h = self.drum
        with self._lock:
            x, y, th = self._true_pose
            objs = dict(self._obj_xy)
        c, s = math.cos(th), math.sin(th)
        dx0, dy0 = x + lever * c, y + lever * s
        for name, (ox, oy) in objs.items():
            o = self.objects[name]
            if not o["ferrous"] or o["height"] >= max_h:
                continue
            dx, dy = ox - dx0, oy - dy0
            lon, lat = c * dx + s * dy, -s * dx + c * dy
            if abs(lon) <= depth and abs(lat) <= half_w:
                self._remove(name, "drum")
                bin_id = 1 if o["radius"] < 0.006 else (2 if o["radius"] < 0.010 else 3)
                self._drops.append((self.now() + self.bin_lag_s[bin_id], bin_id))
                self._drops = deque(sorted(self._drops))

    def _fpv(self) -> None:
        t = self.now()
        if t < self._next_fpv:
            return
        self._next_fpv = t + self.fpv_period
        with self._lock:
            x, y, th = self._true_pose
            objs = dict(self._obj_xy)
        est = self.get_pose()
        c, s = math.cos(th), math.sin(th)
        near, far = self.fpv_fov_forward_m
        for name, (ox, oy) in objs.items():
            o = self.objects[name]
            if not o["ferrous"]:
                continue  # the detector only knows fastener classes
            dx, dy = ox - x, oy - y
            rx, ry = c * dx + s * dy, -s * dx + c * dy
            if near <= rx <= far and abs(ry) <= self.fpv_fov_lateral_m:
                self._fpv_q.append((o["label"], 0.85, rx + self.rng.gauss(0, self.fpv_noise_m),
                                    ry + self.rng.gauss(0, self.fpv_noise_m), est))

    # -- gz callbacks (transport threads) ----------------------------------------------------------
    def _on_clock(self, msg) -> None:
        with self._lock:
            self._sim_t = msg.sim.sec + msg.sim.nsec * 1e-9

    def _on_poses(self, msg) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self._lock:
            for p in msg.pose:
                if p.name == ROVER:
                    self._true_pose = (p.position.x, p.position.y, _yaw(p.orientation))
                    if not self._pose_hist or t > self._pose_hist[-1][0]:
                        self._pose_hist.append((t, self._true_pose))
                elif p.name in self.objects and p.name not in self._removed:
                    self._obj_xy[p.name] = (p.position.x, p.position.y)

    def _on_joints(self, msg) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for j in msg.joint:
            if j.name == "head_yaw":
                with self._lock:
                    if not self._head_hist or t > self._head_hist[-1][0]:
                        self._head_hist.append((t, (j.axis1.position,)))

    def _on_scan(self, msg) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self._lock:
            head = _interp(list(self._head_hist), t)
            pose = _interp(list(self._pose_hist), t)
            if head is None or pose is None:
                return
            err = tuple(self._pose_err)
        zones = self._sensor_model(zones_from_scan(list(msg.ranges), self.zone_grid, *self.tof_range))
        est = (pose[0] + err[0], pose[1] + err[1], pose[2])
        with self._lock:
            self._tof_seq += 1
            pkt = ToFFramePacket(self._tof_seq, int(t * 1e6), int(round(math.degrees(head[0]) * 100)), zones)
            self._tof_q.append((pkt, t, est))

    def _sensor_model(self, zones: Tuple[int, ...]) -> Tuple[int, ...]:
        """Range noise a + b*d, no-target dropouts, short multipath/crosstalk ghosts, per-zone offsets."""
        a, b, drop, ghost, bias = self.tof_noise
        lo, hi = self.tof_range
        out = []
        for k, mm in enumerate(zones):
            if mm == 0:
                out.append(0)
                continue
            d = mm * 1e-3
            r = self.rng.random()
            if r < drop:
                out.append(0)
                continue
            if r < drop + ghost:
                d *= self.rng.uniform(0.3, 0.95)
            d += self.rng.gauss(0.0, a + b * d) + (bias[k] if bias else 0.0)
            out.append(int(d * 1000) if lo <= d <= hi else 0)
        return tuple(out)

    def _on_contacts(self, msg) -> None:
        hit = any("ground_plane" not in (c.collision1.name + c.collision2.name) for c in msg.contact)
        with self._lock:
            if hit:
                if self._sim_t > self._bumper_until + 0.3:
                    self.bumps += 1      # a new contact, not the same press continuing
                self._bumper_until = self._sim_t + 0.1


class GzArm:
    """`Manipulator` for Gazebo: optionally runs the real RGC/1 program on a DUM-E
    executor (e.g. `robot/server.py --sim` driving DUM-E's own Gazebo arm), then
    removes the object parked on the taught location from the rover's world."""

    def __init__(self, io: GzRoverIO, taught_xy: Dict[str, Tuple[float, float]], executor_url: Optional[str] = None,
                 grasp_tol_m: float = 0.035, max_radius_m: float = 0.045, pick_time_s: float = 8.5) -> None:
        self.io = io
        self.taught_xy = taught_xy
        self.grasp_tol_m = grasp_tol_m
        self.max_radius_m = max_radius_m
        self.pick_time_s = pick_time_s
        self.client = None
        if executor_url:
            from dock_server.manipulation.dume_client import DumeArmClient
            self.client = DumeArmClient(executor_url)
        self.calls: List[Tuple[str, str]] = []

    def pick_and_stow(self, location: str, stow: str = "right") -> ArmResult:
        pick_program(location, stow)
        self.calls.append((location, stow))
        duration = self.pick_time_s
        if self.client is not None:
            res = self.client.pick_and_stow(location, stow)
            if not res.ok:
                return res
            duration = 0.0   # the executor already took real time; don't double it in sim time
        self.io.remove_object_near_rover(self.taught_xy[location], self.grasp_tol_m, self.max_radius_m, "arm")
        # DUM-E v1 has no grasp sensor: a completed program is "ok" either way; the mission verifies.
        return ArmResult(True, "done", duration)

    def estop(self) -> None:
        if self.client is not None:
            self.client.estop()

    def close(self) -> None:
        if self.client is not None:
            self.client.close()
