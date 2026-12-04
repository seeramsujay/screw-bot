"""Object pickup mission: find objects with the rotating ToF + FPV, map them in the
Semantic Mapping Engine, and pick each one with the drum or with the DUM-E arm.

    SCAN ─► SELECT ─► APPROACH ─► REFINE ─► ALIGN ─┬─► PASS ─► WAIT_DROP ──► SELECT   (drum)
      ▲        │                                    └─► FINAL ─► ARM ─► VERIFY ─► SELECT (arm)
      └─ EXPLORE ◄┘ (no target: follow the coverage path, drum on, rescan every few metres)

Policy ("as required"): small objects go to the magnetic drum first. A drum pass
with no bin-drop pulse marks the object non-ferrous and escalates it to the arm.
Large or tall objects go straight to the arm. Without an arm, they stay in the map
as obstacles. The arm only moves while the base is stopped.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Callable, Dict, List, Optional, Protocol, Sequence, Tuple

from dock_server.comms.udp_protocol import ToFFramePacket
from dock_server.estimation.dc_ekf import wrap_angle
from dock_server.manipulation.dume_client import Manipulator
from dock_server.perception.tof_scanner import ToFScanProcessor
from dock_server.planning.path_follower import PathFollower
from dock_server.semantic.world_model import METHOD_ARM, METHOD_DRUM, FloorSemanticMap, PickTarget

Pose = Tuple[float, float, float]


class RoverIO(Protocol):
    """What the mission needs from the rover (real UDP link or simulator)."""

    def now(self) -> float: ...
    def get_pose(self) -> Pose: ...
    def drive(self, v: float, w: float, drum_pwm: int) -> None: ...
    def step(self) -> None: ...                       # advance one control period
    def wait(self, seconds: float) -> None: ...       # stand still (arm running)
    def bumper(self) -> bool: ...
    def poll_tof(self) -> List[Tuple[ToFFramePacket, float, Pose]]: ...
    def poll_fpv(self) -> List[Tuple[str, float, float, float, Pose]]: ...  # label, conf, rover-frame x, y, pose
    def poll_bin_drops(self) -> List[int]: ...


@dataclass
class PickupConfig:
    drum_lever_arm_m: float = 0.115
    drum_pwm: int = 200
    sweep_drum_pwm: int = 200          # drum while exploring (opportunistic pickup)
    standoff_m: float = 0.15           # minimum extra distance short of the pick pose for the re-measure stop
    pass_overshoot_m: float = 0.05
    pass_speed_ms: float = 0.10
    approach_speed_ms: float = 0.20
    final_speed_ms: float = 0.08
    pos_tol_m: float = 0.015
    heading_tol_rad: float = 0.03
    max_transit_lag_s: float = 0.92
    arm_location: str = "front"        # DUM-E taught location the rover parks the object on
    arm_stow: str = "right"            # taught location of the on-board tray
    arm_taught_xy: Dict[str, Tuple[float, float]] = field(
        default_factory=lambda: {"front": (0.20, 0.0), "left": (0.10, 0.18), "right": (0.10, -0.18)}
    )
    tray_ignore_radius_m: float = 0.08
    fpv_look_m: float = 0.28           # forward distance (rover frame) mid-way in the FPV camera's view
    rescan_every_m: float = 0.8
    explore_speed_ms: float = 0.12     # slow enough for the ToF ring to land hits on short objects
    body_radius_m: float = 0.15
    state_timeout_s: float = 40.0
    initial_sweeps: int = 2

    @classmethod
    def from_rover_params(cls, rover_cfg: Dict[str, Any]) -> "PickupConfig":
        cfg = cls(drum_lever_arm_m=float(rover_cfg["dimensions_m"]["drum_lever_arm_m"]))
        cfg.max_transit_lag_s = max(float(v) for v in rover_cfg.get("transit_lag_s", {1: 0.92}).values())
        for k, v in rover_cfg.get("pickup", {}).items():
            if hasattr(cfg, k):
                setattr(cfg, k, type(getattr(cfg, k))(v))
        arm = rover_cfg.get("arm", {})
        if "taught_locations_m" in arm:
            cfg.arm_taught_xy = {k: (float(v["x"]), float(v["y"])) for k, v in arm["taught_locations_m"].items()}
        cfg.arm_location = arm.get("pick_location", cfg.arm_location)
        cfg.arm_stow = arm.get("stow_location", cfg.arm_stow)
        return cfg


class PickupMission:
    def __init__(
        self,
        io: RoverIO,
        world: FloorSemanticMap,
        tof: ToFScanProcessor,
        arm: Optional[Manipulator] = None,
        cfg: Optional[PickupConfig] = None,
        explore_waypoints: Sequence[Tuple[float, float]] = (),
        on_event: Optional[Callable[[Dict[str, Any]], None]] = None,
    ) -> None:
        self.io = io
        self.world = world
        self.tof = tof
        self.arm = arm
        self.cfg = cfg or PickupConfig()
        self.on_event = on_event
        self.explorer = PathFollower(cruise_speed_ms=0.22, waypoint_tol_m=0.10)
        self.explorer.set_waypoints(list(explore_waypoints))
        self.events: List[Dict[str, Any]] = []

        self.state = "SCAN"
        self._t_state = io.now()
        self._scan_until = self.cfg.initial_sweeps
        self._sweeps = 0
        self._rev_stationary = True
        self._moving = False
        self._drops: List[int] = []
        self._target: Optional[PickTarget] = None
        self._goal: Optional[Pose] = None
        self._u: Tuple[float, float] = (1.0, 0.0)
        self._verify_n_obs = 0
        self._refine_n_obs = 0
        self._bump_obstacles: List[Tuple[float, float, float]] = []
        self._verify_sweeps = 0
        self._dist_since_scan = 0.0
        self._last_xy: Optional[Tuple[float, float]] = None
        self.tof.reset()

    # -- public ---------------------------------------------------------------
    @property
    def done(self) -> bool:
        return self.state in ("DONE", "ABORTED")

    def run(self, max_time_s: float = 900.0) -> Dict[str, Any]:
        t0 = self.io.now()
        while not self.done and self.io.now() - t0 < max_time_s:
            self.tick()
            self.io.step()
        if not self.done:
            self._set_state("ABORTED", reason="mission time limit")
        self.io.drive(0.0, 0.0, 0)
        return self.report()

    def report(self) -> Dict[str, Any]:
        return {
            "state": self.state,
            "objects": self.world.summary(),
            "events": list(self.events),
            "elapsed_s": round(self.io.now(), 2),
        }

    def abort(self, reason: str = "operator") -> None:
        self.io.drive(0.0, 0.0, 0)
        if self.arm is not None:
            self.arm.estop()
        self._set_state("ABORTED", reason=reason)

    # -- control loop -----------------------------------------------------------
    def tick(self) -> None:
        pose = self.io.get_pose()
        self._ingest(pose)
        if self._last_xy is not None:
            self._dist_since_scan += math.hypot(pose[0] - self._last_xy[0], pose[1] - self._last_xy[1])
        self._last_xy = (pose[0], pose[1])

        if self.io.bumper() and self.state in ("APPROACH", "PASS", "FINAL", "EXPLORE"):
            self._emit("bumper", state=self.state)
            # Remember the contact as an obstacle so EXPLORE detours around it.
            c, s = math.cos(pose[2]), math.sin(pose[2])
            self._bump_obstacles.append((pose[0] + c * (self.cfg.body_radius_m + 0.05),
                                         pose[1] + s * (self.cfg.body_radius_m + 0.05), 0.06))
            if self.state != "EXPLORE" and self._target is not None:
                self.world.mark_attempt_failed(self._target.object_id, self._target.method)
            self._drive(-0.10, 0.0, 0)
            self._set_state("BACKOFF")
            return

        if self.state not in ("SCAN", "REFINE", "VERIFY", "VERIFY_BACKUP", "ARM", "DONE", "ABORTED") and \
                self.io.now() - self._t_state > self.cfg.state_timeout_s:
            self._emit("timeout", state=self.state)
            if self._target is not None:
                self.world.mark_attempt_failed(self._target.object_id, self._target.method)
            self._set_state("SELECT")

        getattr(self, f"_st_{self.state.lower()}")(pose)

    # -- sensing -------------------------------------------------------------------
    def _ingest(self, pose: Pose) -> None:
        now = self.io.now()
        for pkt, t_s, p in self.io.poll_tof():
            self.tof.add_frame(pkt, t_s, p)
        if self.tof.sweep_complete:
            self._close_revolution(pose, now)

        dets = []
        for label, conf, rx, ry, p in self.io.poll_fpv():
            c, s = math.cos(p[2]), math.sin(p[2])
            dets.append((label, conf, p[0] + c * rx - s * ry, p[1] + s * rx + c * ry))
        if dets:
            self.world.update_from_fpv(dets, now)

        for bin_id in self.io.poll_bin_drops():
            if self.state in ("PASS", "WAIT_DROP"):
                self._drops.append(bin_id)
            else:
                self._credit_opportunistic_drop(pose, bin_id)

    def _close_revolution(self, pose: Pose, now: float) -> None:
        clusters = []
        c, s = math.cos(pose[2]), math.sin(pose[2])
        tx, ty = self.cfg.arm_taught_xy.get(self.cfg.arm_stow, (1e9, 1e9))
        for cl in self.tof.clusters():
            dx, dy = cl.x_m - pose[0], cl.y_m - pose[1]
            rx, ry = c * dx + s * dy, -s * dx + c * dy
            if math.hypot(rx - tx, ry - ty) <= self.cfg.tray_ignore_radius_m:
                continue  # our own stow tray / its contents
            clusters.append(cl)
        self.world.update_from_sweep(clusters, lambda x, y: self._in_view(pose, x, y), now,
                                     stationary=self._rev_stationary)
        self.tof.reset()
        self._sweeps += 1
        self._rev_stationary = not self._moving

    def _credit_opportunistic_drop(self, pose: Pose, bin_id: int) -> None:
        """A fastener hit the bins while exploring: credit the nearest small object the drum passed."""
        best, best_d = None, 0.15
        for obj in self.world.remaining():
            if obj.attributes.get("size_class") != "small":
                continue
            # The drum touched it ~lag seconds ago, i.e. somewhere behind the current drum position.
            d = _point_to_segment(
                (obj.pose.position.x, obj.pose.position.y),
                (pose[0] + self.cfg.drum_lever_arm_m * math.cos(pose[2]), pose[1] + self.cfg.drum_lever_arm_m * math.sin(pose[2])),
                (pose[0] - 0.25 * math.cos(pose[2]), pose[1] - 0.25 * math.sin(pose[2])),
            )
            if d < best_d:
                best, best_d = obj, d
        if best is not None:
            self.world.mark_picked(best.id, METHOD_DRUM)
            self._emit("picked", object_id=best.id, method=METHOD_DRUM, bin_id=bin_id, opportunistic=True)
        else:
            self._emit("bin_drop_unmapped", bin_id=bin_id)

    # -- states -------------------------------------------------------------------------
    def _st_scan(self, pose: Pose) -> None:
        self._drive(0.0, 0.0, 0)
        if self._sweeps >= self._scan_until:
            self._dist_since_scan = 0.0
            self._set_state("SELECT")

    def _st_select(self, pose: Pose) -> None:
        self._drive(0.0, 0.0, 0)
        tgt = self.world.next_target((pose[0], pose[1]), self.arm is not None, include_unconfirmed=True)
        if tgt is not None:
            self._target = tgt
            self._refine_n_obs = self._n_obs(tgt.object_id)
            self._plan_from(pose, tgt.x_m, tgt.y_m, standoff=True)
            self._emit("target", **tgt.__dict__)
            self._set_state("APPROACH")
            return
        self._target = None
        if not self.explorer.is_complete:
            self._set_state("EXPLORE")
        else:
            self._set_state("DONE")

    def _st_explore(self, pose: Pose) -> None:
        if self.world.next_target((pose[0], pose[1]), self.arm is not None, include_unconfirmed=True) is not None:
            self._set_state("SELECT")
            return
        self._skip_blocked_waypoints()
        self._detour_if_blocked(pose)
        if self._dist_since_scan >= self.cfg.rescan_every_m:
            self._begin_scan(1)
            return
        v, w = self.explorer.compute_command(*pose)
        if self.explorer.is_complete:
            self._begin_scan(1)
            return
        self._drive(min(v, self.cfg.explore_speed_ms), w, self.cfg.sweep_drum_pwm)

    def _all_obstacles(self) -> List[Tuple[float, float, float]]:
        return self.world.obstacles() + self._bump_obstacles

    def _detour_if_blocked(self, pose: Pose) -> None:
        """If the leg to the next waypoint crosses an obstacle, insert a waypoint beside it."""
        if self.explorer.is_complete:
            return
        wx, wy = self.explorer.waypoints[self.explorer.current_idx]
        for ox, oy, r in self._all_obstacles():
            clear = r + self.cfg.body_radius_m + 0.04
            if _point_to_segment((ox, oy), (pose[0], pose[1]), (wx, wy)) >= clear:
                continue
            if math.hypot(ox - pose[0], oy - pose[1]) < clear:
                continue  # already beside it (backing off); let the next tick re-plan
            vx, vy = wx - pose[0], wy - pose[1]
            L = math.hypot(vx, vy) or 1.0
            nx, ny = -vy / L, vx / L
            # pass on the side the rover is already offset to
            side = 1.0 if (pose[0] - ox) * nx + (pose[1] - oy) * ny >= 0 else -1.0
            d = clear + 0.06
            for sgn in (side, -side):
                px, py = ox + sgn * nx * d, oy + sgn * ny * d
                if all(math.hypot(px - qx, py - qy) >= qr + self.cfg.body_radius_m
                       for qx, qy, qr in self._all_obstacles()):
                    self.explorer.waypoints.insert(self.explorer.current_idx, (px, py))
                    self._emit("detour", around=(round(ox, 2), round(oy, 2)), via=(round(px, 2), round(py, 2)))
                    return
            self.explorer.current_idx += 1   # boxed in: give up on this waypoint
            return

    def _skip_blocked_waypoints(self) -> None:
        obstacles = self._all_obstacles()
        while not self.explorer.is_complete:
            wx, wy = self.explorer.waypoints[self.explorer.current_idx]
            if any(math.hypot(wx - ox, wy - oy) < r + self.cfg.body_radius_m + 0.05 for ox, oy, r in obstacles):
                self.explorer.current_idx += 1
            else:
                break

    def _n_obs(self, object_id: int) -> int:
        obj = self.world.map.get_object(object_id)
        return int(obj.attributes.get("n_obs", 0)) if obj else 0

    def _st_approach(self, pose: Pose) -> None:
        if self._goto(pose, self._goal, self.cfg.approach_speed_ms, tol=0.04):
            self._drive(0.0, 0.0, 0)
            self._begin_refine()

    def _st_refine(self, pose: Pose) -> None:
        """Stand still for one ToF revolution (FPV keeps streaming) and re-measure the target."""
        self._drive(0.0, 0.0, 0)
        if self._sweeps < self._scan_until:
            return
        obj = self.world.map.get_object(self._target.object_id)
        if obj is None or obj.attributes.get("status") != "pending":
            self._emit("target_gone", object_id=self._target.object_id)
            self._set_state("SELECT")
            return
        if not self._target.confirmed:
            if self._n_obs(obj.id) <= self._refine_n_obs:
                self.world.mark_inspect_miss(obj.id)
                self._emit("inspect_miss", object_id=obj.id)
                self._set_state("SELECT")
                return
            self._emit("confirmed", object_id=obj.id, size_class=obj.attributes["size_class"])
        method = self.world.choose_method(obj, self.arm is not None)
        if method is None:
            self._emit("no_method", object_id=obj.id, size_class=obj.attributes["size_class"])
            self.world.mark_attempt_failed(obj.id, METHOD_ARM)
            self._set_state("SELECT")
            return
        self._target = PickTarget(obj.id, obj.pose.position.x, obj.pose.position.y,
                                  obj.attributes["size_class"], obj.attributes["label"], method,
                                  int(obj.attributes.get("attempts", 0)), True)
        self._plan_from(pose, self._target.x_m, self._target.y_m, standoff=False)
        self._set_state("ALIGN")

    def _st_align(self, pose: Pose) -> None:
        err = wrap_angle(self._goal[2] - pose[2])
        if abs(err) <= self.cfg.heading_tol_rad:
            self._drive(0.0, 0.0, 0)
            self._drops.clear()
            self._set_state("PASS" if self._target.method == METHOD_DRUM else "FINAL")
            return
        self._drive(0.0, _sat(2.0 * err, 0.25, 1.2), 0)

    def _st_pass(self, pose: Pose) -> None:
        if self._drops or self._goto(pose, self._goal, self.cfg.pass_speed_ms, tol=0.02, drum=self.cfg.drum_pwm):
            self._drive(0.0, 0.0, self.cfg.drum_pwm)
            self._set_state("WAIT_DROP")

    def _st_wait_drop(self, pose: Pose) -> None:
        self._drive(0.0, 0.0, self.cfg.drum_pwm)
        tid = self._target.object_id
        if self._drops:
            self.world.mark_picked(tid, METHOD_DRUM)
            self._emit("picked", object_id=tid, method=METHOD_DRUM, bin_id=self._drops[0])
            self._drops.clear()
            self._set_state("SELECT")
        elif self.io.now() - self._t_state > self.cfg.max_transit_lag_s + 0.5:
            self.world.mark_attempt_failed(tid, METHOD_DRUM)
            self._emit("pick_failed", object_id=tid, method=METHOD_DRUM, reason="no bin-drop pulse; escalating")
            self._set_state("SELECT")

    def _st_final(self, pose: Pose) -> None:
        if self._goto(pose, self._goal, self.cfg.final_speed_ms, tol=self.cfg.pos_tol_m):
            err = wrap_angle(self._goal[2] - pose[2])
            if abs(err) > self.cfg.heading_tol_rad:
                self._drive(0.0, _sat(2.0 * err, 0.2, 0.6), 0)
                return
            self._drive(0.0, 0.0, 0)
            self._set_state("ARM")

    def _st_arm(self, pose: Pose) -> None:
        self._drive(0.0, 0.0, 0)        # never move the arm on a moving base
        tid = self._target.object_id
        res = self.arm.pick_and_stow(self.cfg.arm_location, self.cfg.arm_stow)
        self.io.wait(res.duration_s)
        if not res.ok:
            self.world.mark_attempt_failed(tid, METHOD_ARM)
            self._emit("pick_failed", object_id=tid, method=METHOD_ARM, reason=res.message)
            self._set_state("SELECT")
            return
        self._verify_n_obs = -1
        # Back up so the pick spot sits on the ToF floor ring, where even a short object shows.
        tx = self.cfg.arm_taught_xy[self.cfg.arm_location][0]
        self._backup_left = max(0.0, self._look_m(tid) - tx)
        self._backup_from = (pose[0], pose[1])
        self._set_state("VERIFY_BACKUP")

    def _st_verify_backup(self, pose: Pose) -> None:
        moved = math.hypot(pose[0] - self._backup_from[0], pose[1] - self._backup_from[1])
        if moved < self._backup_left and self.io.now() - self._t_state < 8.0:
            self._drive(-0.08, 0.0, 0)
            return
        self._begin_scan(1, state="VERIFY")
        self.io.poll_fpv()   # drop frames queued before/during the grasp

    def _st_verify(self, pose: Pose) -> None:
        """Arm has no grasp sensor: the pick counts only if ToF/FPV no longer see the object."""
        self._drive(0.0, 0.0, 0)
        if self._verify_n_obs < 0:   # first tick: count only sightings from here on
            self._verify_n_obs = self._n_obs(self._target.object_id)
        if self._sweeps < self._scan_until:
            return
        tid = self._target.object_id
        obj = self.world.map.get_object(tid)
        still_there = obj is not None and int(obj.attributes.get("n_obs", 0)) > self._verify_n_obs
        if still_there:
            self.world.mark_attempt_failed(tid, METHOD_ARM)
            self._emit("pick_failed", object_id=tid, method=METHOD_ARM, reason="object still seen after grasp")
        else:
            if obj is None:  # ghost-expired during verify; re-add nothing, just log
                self._emit("picked", object_id=tid, method=METHOD_ARM)
            else:
                self.world.mark_picked(tid, METHOD_ARM)
                self._emit("picked", object_id=tid, method=METHOD_ARM)
        self._set_state("SELECT")

    def _st_backoff(self, pose: Pose) -> None:
        if self.io.now() - self._t_state < 1.0:
            self._drive(-0.10, 0.0, 0)
        else:
            self._drive(0.0, 0.0, 0)
            self._set_state("SELECT")

    def _st_done(self, pose: Pose) -> None:
        self._drive(0.0, 0.0, 0)

    _st_aborted = _st_done

    # -- helpers ----------------------------------------------------------------------
    def _plan_from(self, pose: Pose, tx: float, ty: float, standoff: bool) -> None:
        """Goal pose on the ray rover->target that puts the target under the drum or at the arm's taught spot."""
        dx, dy = tx - pose[0], ty - pose[1]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            ux, uy = math.cos(pose[2]), math.sin(pose[2])
        else:
            ux, uy = dx / d, dy / d
        self._u = (ux, uy)
        psi = math.atan2(uy, ux)
        if self._target.method == METHOD_DRUM:
            reach = self.cfg.drum_lever_arm_m - self.cfg.pass_overshoot_m
        else:
            reach = self.cfg.arm_taught_xy[self.cfg.arm_location][0]
        if standoff:
            # Park where the sensor that found the target can see it again for REFINE.
            reach = max(reach + self.cfg.standoff_m, self._look_m(self._target.object_id))
        # Never plan a goal behind us: if already closer than reach, back up along the ray.
        self._goal = (tx - reach * ux, ty - reach * uy, psi)

    def _goto(self, pose: Pose, goal: Pose, vmax: float, tol: float, drum: int = 0) -> bool:
        gx, gy, _ = goal
        dx, dy = gx - pose[0], gy - pose[1]
        dist = math.hypot(dx, dy)
        if dist <= tol:
            return True
        bearing = math.atan2(dy, dx)
        err = wrap_angle(bearing - pose[2])
        if abs(err) > math.pi / 2:
            # goal is behind (overshoot or too close): reverse straight back
            along = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
            self._drive(max(-vmax, min(-0.04, 1.2 * along)), 0.0, drum)
            return False
        if abs(err) > 0.5:
            self._drive(0.0, _sat(2.0 * err, 0.25, 1.2), drum)
            return False
        self._drive(min(vmax, max(0.04, 1.2 * dist)), 2.0 * err, drum)
        return False

    def _look_m(self, object_id: int) -> float:
        """Forward distance (rover frame) at which the object's own sensor re-observes it."""
        obj = self.world.map.get_object(object_id)
        if obj is not None and obj.attributes.get("source") == "fpv":
            return self.cfg.fpv_look_m
        return self._ring_center_m()

    def _ring_center_m(self) -> float:
        """Forward distance (rover frame) at which the ToF floor band sees short objects best."""
        g = self.tof.geom
        return g.mount_x_m + g.look_distance_m()

    def _in_view(self, pose: Pose, x: float, y: float) -> bool:
        """True if a large object at (x, y) cannot hide from a stationary sweep."""
        g = self.tof.geom
        c, s = math.cos(pose[2]), math.sin(pose[2])
        hx, hy = pose[0] + c * g.mount_x_m - s * g.mount_y_m, pose[1] + s * g.mount_x_m + c * g.mount_y_m
        dx, dy = x - hx, y - hy
        bearing = abs(wrap_angle(math.atan2(dy, dx) - pose[2]))
        return 0.12 <= math.hypot(dx, dy) <= 0.8 and bearing <= math.radians(g.sweep_limit_deg - 25.0)

    def _drive(self, v: float, w: float, drum: int) -> None:
        self._moving = abs(v) > 1e-4 or abs(w) > 1e-4
        if self._moving:
            self._rev_stationary = False
        self.io.drive(v, w, drum)

    def _begin_scan(self, sweeps: int, state: str = "SCAN") -> None:
        self._drive(0.0, 0.0, 0)
        self.tof.reset()
        self._rev_stationary = True
        self._scan_until = self._sweeps + sweeps
        self._set_state(state)

    def _begin_refine(self) -> None:
        self._begin_scan(1, state="REFINE")

    def _set_state(self, state: str, **info: Any) -> None:
        if state != self.state:
            self._emit("state", frm=self.state, to=state, **info)
        self.state = state
        self._t_state = self.io.now()

    def _emit(self, kind: str, **info: Any) -> None:
        ev = {"t": round(self.io.now(), 2), "event": kind, **info}
        self.events.append(ev)
        if self.on_event:
            self.on_event(ev)


def _sat(x: float, lo: float, hi: float) -> float:
    """Clamp |x| into [lo, hi] keeping its sign (minimum turn rate beats motor deadband)."""
    m = min(hi, max(lo, abs(x)))
    return math.copysign(m, x)


def _point_to_segment(p: Tuple[float, float], a: Tuple[float, float], b: Tuple[float, float]) -> float:
    ax, ay = a
    bx, by = b
    px, py = p
    vx, vy = bx - ax, by - ay
    L2 = vx * vx + vy * vy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))
