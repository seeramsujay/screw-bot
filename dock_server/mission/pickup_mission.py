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

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np
from typing import Any, Callable, Dict, List, Optional, Protocol, Sequence, Tuple

from dock_server.comms.udp_protocol import ToFFramePacket
from dock_server.estimation.dc_ekf import wrap_angle
from dock_server.manipulation.dume_client import Manipulator
from dock_server.mission.verification import (EMPTY, STILL, SpotEvidence, VerifyParams, beam_llr,
                                              candidate_offsets, decide, object_range)
from dock_server.perception.tof_scanner import ToFScanProcessor
from dock_server.planning.geometry import StaticBox, footprint, rect_hits_box
from dock_server.planning.grid_planner import GridPlanner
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
    transit_lag_s: Dict[int, float] = field(default_factory=lambda: {1: 0.65, 2: 0.78, 3: 0.92})
    drum_credit_radius_m: float = 0.06   # bin pulse credited to the target only if the drum was this close to it at pickup time
    arm_location: str = "front"        # DUM-E taught location the rover parks the object on
    arm_stow: str = "right"            # taught location of the on-board tray
    arm_taught_xy: Dict[str, Tuple[float, float]] = field(
        default_factory=lambda: {"front": (0.24, 0.0), "left": (0.10, 0.18), "right": (0.10, -0.18)}
    )
    tray_ignore_radius_m: float = 0.08
    fpv_look_m: float = 0.28           # forward distance (rover frame) mid-way in the FPV camera's view
    rescan_every_m: float = 0.8
    explore_speed_ms: float = 0.12     # slow enough for the ToF ring to land hits on short objects
    body_radius_m: float = 0.15
    plan_inflate_m: float = 0.21       # grid planner: rover centre keeps this far from structure (front corner radius)
    narrow_inflate_m: float = 0.14     # fallback for narrow gaps: half body width + 2 cm (no turning in there)
    static_hit_margin_m: float = 0.03  # ToF returns this close to known structure are the structure
    approach_headings: int = 24
    gap_fill_passes: int = 2           # after the coverage path, revisit floor the camera never saw
    gap_min_cells: int = 6             # ... patches of at least this many 5 cm cells
    gap_wall_clearance_m: float = 0.12 # floor closer than this to structure is the wall sweep's / out of reach
    gap_max_targets: int = 60
    verify: VerifyParams = field(default_factory=VerifyParams)   # post-grasp statistics (see verification.py)
    max_sigma_new_tof_m: float = 0.09  # don't create ToF objects while the pose is more uncertain than this
    fpv_fov_forward_m: Tuple[float, float] = (0.12, 0.45)
    fpv_fov_lateral_m: float = 0.13
    state_timeout_s: float = 40.0
    initial_sweeps: int = 2

    @classmethod
    def from_rover_params(cls, rover_cfg: Dict[str, Any]) -> "PickupConfig":
        cfg = cls(drum_lever_arm_m=float(rover_cfg["dimensions_m"]["drum_lever_arm_m"]))
        cfg.max_transit_lag_s = max(float(v) for v in rover_cfg.get("transit_lag_s", {1: 0.92}).values())
        if "transit_lag_s" in rover_cfg:
            cfg.transit_lag_s = {int(k): float(v) for k, v in rover_cfg["transit_lag_s"].items()}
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
        bounds: Optional[Tuple[float, float, float, float]] = None,
        static_boxes: Sequence[StaticBox] = (),
    ) -> None:
        """bounds: the bay (its edges are walls for the planner); static_boxes: known structure
        (walls, furniture, tyres, car body). Without bounds the planner gets a generous
        area around the start and the coverage path."""
        self.io = io
        self.world = world
        self.tof = tof
        self.arm = arm
        self.cfg = cfg or PickupConfig()
        self.on_event = on_event
        self.explorer = PathFollower(cruise_speed_ms=0.22, waypoint_tol_m=0.10)
        self.explorer.set_waypoints(list(explore_waypoints))
        self.events: List[Dict[str, Any]] = []

        self.static_boxes = list(static_boxes)
        if bounds is None:
            p0 = io.get_pose()
            xs = [p0[0]] + [w[0] for w in explore_waypoints]
            ys = [p0[1]] + [w[1] for w in explore_waypoints]
            bounds = (min(xs) - 2.0, min(ys) - 2.0, max(xs) + 2.0, max(ys) + 2.0)
        self.bounds = bounds
        self.planner = GridPlanner(bounds, self.static_boxes, inflate_m=self.cfg.plan_inflate_m)
        self._path: List[Tuple[float, float]] = []
        self._explore_key = None
        # floor cells the FPV camera has looked at (fasteners are only visible to it)
        self._seen = np.zeros_like(self.planner.static)
        self._gap_passes = 0
        # gap filling only inside the area the coverage path was meant to cover (+ camera reach)
        self._gap_region = np.zeros_like(self._seen)
        if explore_waypoints:
            gp = self.planner
            xs = [w[0] for w in explore_waypoints]
            ys = [w[1] for w in explore_waypoints]
            reach = self.cfg.fpv_fov_forward_m[1]
            self._gap_region = (gp._X >= min(xs) - reach) & (gp._X <= max(xs) + reach) & \
                               (gp._Y >= min(ys) - reach) & (gp._Y <= max(ys) + reach)
        self._mask_margin = self.cfg.static_hit_margin_m
        if self.static_boxes:
            boxes = self.static_boxes

            def _static(x: float, y: float, z: float) -> bool:
                m = self._mask_margin   # grows with pose uncertainty (structure smears by the pose error)
                return any(b.xmin - m <= x <= b.xmax + m and b.ymin - m <= y <= b.ymax + m
                           and b.zmin - 0.03 <= z <= b.zmax + 0.03 for b in boxes)
            self.tof.ignore_fn = _static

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
        self._refine_n_obs = 0
        self._refine_replans = 0
        self._stall_ref = None
        self._last_tick_t: Optional[float] = None
        self._verify_xy = (0.0, 0.0)
        self._verify_extent = 0.0
        self._verify_height = 0.0
        self._verify_cands = [(0.0, 0.0)]
        self._refine_ev: Optional[SpotEvidence] = None
        self._refine_rounds = 0
        self._verify_ev = SpotEvidence()
        self._verify_rounds = 0
        self._escape_from = None
        self._escape_try = 0
        self._escape_plan: Optional[Tuple[float, float]] = None
        self._escape_until = 0.0
        self._escape_round = 1
        self._escape_last: Optional[Tuple[float, float]] = None
        self._leg_plans: Dict[Tuple[float, float], int] = {}
        self._detour_pts: set = set()
        self._backoff_from = (0.0, 0.0)
        self._detour_obs_n = -1
        self._wp_stalls: Dict[Tuple[float, float], int] = {}
        self._pose_hist = deque(maxlen=400)
        self._bump_log: List[Tuple[float, float, float]] = []
        p0 = io.get_pose()
        self._progress_ref = (io.now(), p0[0], p0[1])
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
    def _sigma(self) -> float:
        fn = getattr(self.io, "pose_sigma", None)
        return float(fn()) if fn else 0.01

    def tick(self) -> None:
        pose = self.io.get_pose()
        self._mask_margin = self.cfg.static_hit_margin_m + 1.5 * self._sigma()
        self._ingest(pose)
        self._mark_seen(pose)
        if self._last_xy is not None:
            self._dist_since_scan += math.hypot(pose[0] - self._last_xy[0], pose[1] - self._last_xy[1])
        self._last_xy = (pose[0], pose[1])

        if self.io.bumper() and self.state in ("APPROACH", "PASS", "FINAL", "EXPLORE"):
            self._emit("bumper", state=self.state)
            now = self.io.now()
            self._bump_log = [(t, x, y) for t, x, y in self._bump_log if now - t < 60.0] + [(now, pose[0], pose[1])]
            repeats = sum(1 for _, x, y in self._bump_log if math.hypot(x - pose[0], y - pose[1]) < 0.3)
            if repeats >= 4:
                # the same spot keeps stopping us: give up on whatever leads there
                self._bump_log.clear()
                if self.state == "EXPLORE" and not self.explorer.is_complete:
                    wp = self.explorer.waypoints[self.explorer.current_idx]
                    self._emit("waypoint_skipped", waypoint=(round(wp[0], 2), round(wp[1], 2)), reason="repeated bumps")
                    self.explorer.current_idx += 1
                elif self._target is not None:
                    self.world.mark_unreachable(self._target.object_id, "repeated bumps on approach")
            # Remember the contact as an obstacle so EXPLORE detours around it.
            c, s = math.cos(pose[2]), math.sin(pose[2])
            bx, by = pose[0] + c * (self.cfg.body_radius_m + 0.05), pose[1] + s * (self.cfg.body_radius_m + 0.05)
            if not any(math.hypot(bx - ox, by - oy) < 0.06 for ox, oy, _ in self._bump_obstacles):
                self._bump_obstacles.append((bx, by, 0.06))
            self._explore_key = None   # obstacles changed: re-plan the current leg
            self._backoff_from = (pose[0], pose[1])
            if self.state != "EXPLORE" and self._target is not None:
                self.world.mark_attempt_failed(self._target.object_id, self._target.method)
            self._drive(-0.10, 0.0, 0)
            self._set_state("BACKOFF")
            return

        if self._trapped(pose):
            return

        if self._stalled(pose) and self.state not in ("ESCAPE", "DONE", "ABORTED"):
            self._emit("stall", state=self.state)
            if self.state == "EXPLORE" and not self.explorer.is_complete:
                wp = self.explorer.waypoints[self.explorer.current_idx]
                self._wp_stalls[wp] = self._wp_stalls.get(wp, 0) + 1
                if self._wp_stalls[wp] >= 3:
                    self._emit("waypoint_skipped", waypoint=(round(wp[0], 2), round(wp[1], 2)), reason="repeated stalls")
                    self.explorer.current_idx += 1
            if self.state != "EXPLORE" and self._target is not None:
                self.world.mark_attempt_failed(self._target.object_id, self._target.method)
            self._escape_from = (pose, self.state)
            self._escape_try = 0
            self._escape_round = 1
            self._escape_last = None
            self._escape_plan = None
            self._set_state("ESCAPE")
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
        if self.state == "REFINE" and self._target is not None and self._refine_ev is not None:
            o = self.world.map.get_object(self._target.object_id)
            if o is not None:
                self._refine_ev.fpv_seen += sum(1 for d in dets if math.hypot(d[2] - o.pose.position.x,
                                                                                d[3] - o.pose.position.y) < 0.10)
        if self.state == "VERIFY" and self._target is not None:
            tx, ty = self._verify_xy
            ev = self._verify_ev
            ev.fpv_seen += sum(1 for d in dets if math.hypot(d[2] - tx, d[3] - ty) < 0.10)
            if self._in_fpv_view(pose, tx, ty):
                ev.fpv_view_s += self.io.now() - self._last_tick_t if self._last_tick_t else 0.0
        self._last_tick_t = now
        if dets:
            self.world.update_from_fpv(dets, now)

        self._pose_hist.append((now, pose))
        for bin_id in self.io.poll_bin_drops():
            # Back-project to the moment of pickup with the bin's transit lag (provenance model) and
            # check where the drum was then: the drum is 14 cm wide and also takes whatever lies beside
            # the target, so a pulse during a pass is not automatically the target.
            p_pick = self._pose_at(now - self.cfg.transit_lag_s.get(bin_id, self.cfg.max_transit_lag_s))
            if self.state in ("PASS", "WAIT_DROP") and self._target is not None and \
                    self._drum_was_over(p_pick, self._target.x_m, self._target.y_m):
                self._drops.append(bin_id)
            else:
                self._credit_opportunistic_drop(p_pick, bin_id)

    def _close_revolution(self, pose: Pose, now: float) -> None:
        if self.state == "VERIFY" and self._target is not None:
            self._collect_verify_evidence()
        elif self.state == "REFINE" and self._target is not None and self._refine_ev is not None:
            obj = self.world.map.get_object(self._target.object_id)
            if obj is not None:
                self._collect_spot_evidence(self._refine_ev, (obj.pose.position.x, obj.pose.position.y),
                                            float(obj.attributes.get("extent_m", 0.0)),
                                            float(obj.attributes.get("height_m", 0.0)),
                                            candidate_offsets(self.cfg.verify))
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
                                     stationary=self._rev_stationary,
                                     allow_new=self._sigma() <= self.cfg.max_sigma_new_tof_m,
                                     # the object being picked is judged by VERIFY, not by ghost expiry
                                     protect=[self._target.object_id] if self._target is not None else [])
        self.tof.reset()
        self._sweeps += 1
        self._rev_stationary = not self._moving

    def _pose_at(self, t: float) -> Pose:
        hist = self._pose_hist
        if not hist:
            return self.io.get_pose()
        best = min(hist, key=lambda tp: abs(tp[0] - t))
        return best[1]

    def _drum_was_over(self, pose: Pose, x: float, y: float) -> bool:
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = x - pose[0], y - pose[1]
        lon = c * dx + s * dy - self.cfg.drum_lever_arm_m
        lat = -s * dx + c * dy
        r = self.cfg.drum_credit_radius_m + self._sigma()
        return abs(lon) <= r and abs(lat) <= 0.07 + self._sigma()

    def _credit_opportunistic_drop(self, pose: Pose, bin_id: int) -> None:
        """A fastener hit the bins and it was not the current target: credit the mapped small object
        the drum was over at pickup time (`pose` is already back-projected by the transit lag)."""
        best, best_d = None, 1e9
        c, s = math.cos(pose[2]), math.sin(pose[2])
        travel = 0.06
        for obj in self.world.remaining():
            if obj.attributes.get("size_class") != "small":
                continue
            # The drum touched it ~lag seconds ago: it must lie in the drum swath, between the
            # drum's position then and now.
            dx = obj.pose.position.x - pose[0]
            dy = obj.pose.position.y - pose[1]
            lon = c * dx + s * dy - self.cfg.drum_lever_arm_m
            lat = -s * dx + c * dy
            if -travel <= lon <= 0.03 and abs(lat) <= 0.08 + self._sigma():
                d = abs(lat) + abs(lon) * 0.2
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
            plan = self._choose_approach(pose, tgt.x_m, tgt.y_m, tgt.method, tgt.object_id)
            if plan is None:
                self._no_approach(tgt.object_id, tgt.method, tgt.x_m, tgt.y_m)
                return
            self._goal, self._path = plan
            self._refine_replans = 0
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
        self._plan_explore_leg(pose)
        if self._dist_since_scan >= self.cfg.rescan_every_m:
            self._begin_scan(1)
            return
        v, w = self.explorer.compute_command(*pose)
        if self.explorer.is_complete:
            if self._gap_passes < self.cfg.gap_fill_passes and self._plan_gap_fill(pose):
                return
            self._begin_scan(1)
            return
        self._drive(min(v, self.cfg.explore_speed_ms), w, self.cfg.sweep_drum_pwm)

    def _all_obstacles(self) -> List[Tuple[float, float, float]]:
        return self._dynamic_obstacles(None)

    def _plan_explore_leg(self, pose: Pose) -> None:
        """If the leg to the next coverage waypoint is blocked, splice in an A* path around it."""
        if self.explorer.is_complete:
            return
        obstacles = self._all_obstacles()
        key = (self.explorer.current_idx, len(obstacles), len(self.explorer.waypoints))
        if key == self._explore_key:
            return
        self._explore_key = key
        self.planner.set_dynamic(obstacles)
        wp = self.explorer.waypoints[self.explorer.current_idx]
        if wp in self._detour_pts and len(obstacles) == self._detour_obs_n:
            return    # following a planned detour and nothing new appeared: re-planning on arrival slop just churns
        if self.planner.free((pose[0], pose[1])) and self.planner.segment_free((pose[0], pose[1]), wp):
            return
        path = self._plan_path((pose[0], pose[1]), wp) if self._leg_plans.get(wp, 0) < 3 else None
        if path is None and not self.planner.free((pose[0], pose[1])):
            # The problem is where we stand (inside a margin, e.g. pressed against a wall after an
            # avoidance move), not the waypoint: step out to the nearest free spot first.
            out = self.planner.nearest_free((pose[0], pose[1]), 0.6)
            if out is not None and out not in self._detour_pts:
                self.explorer.waypoints.insert(self.explorer.current_idx, out)
                self._detour_pts.add(out)
                self._detour_obs_n = len(obstacles)
                self._emit("step_out", to=(round(out[0], 2), round(out[1], 2)))
                return
        if path is None:
            self._leg_plans[wp] = self._leg_plans.get(wp, 0) + 1   # only failed plans count towards giving up
            if self._leg_plans[wp] < 3:
                self._explore_key = None
                return
            self._emit("waypoint_skipped", waypoint=(round(wp[0], 2), round(wp[1], 2)))
            self.explorer.current_idx += 1
            return
        self.explorer.waypoints[self.explorer.current_idx:self.explorer.current_idx] = path[:-1]
        self._detour_pts.update(path[:-1])
        self._detour_obs_n = len(obstacles)
        self._explore_key = (self.explorer.current_idx, len(obstacles), len(self.explorer.waypoints))
        if len(path) > 1:
            self._emit("detour", to=(round(wp[0], 2), round(wp[1], 2)), via=len(path) - 1)

    def _mark_seen(self, pose: Pose) -> None:
        """Mark the 5 cm cells inside the FPV camera's floor footprint as looked at."""
        gp = self.planner
        near, far = self.cfg.fpv_fov_forward_m
        lat = self.cfg.fpv_fov_lateral_m
        r = far + 0.05
        i0 = max(0, int((pose[0] - r - gp.x0) / gp.res))
        i1 = min(gp.nx, int((pose[0] + r - gp.x0) / gp.res) + 2)
        j0 = max(0, int((pose[1] - r - gp.y0) / gp.res))
        j1 = min(gp.ny, int((pose[1] + r - gp.y0) / gp.res) + 2)
        if i0 >= i1 or j0 >= j1:
            return
        X = gp._X[i0:i1, j0:j1] - pose[0]
        Y = gp._Y[i0:i1, j0:j1] - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        fx, fy = c * X + s * Y, -s * X + c * Y
        self._seen[i0:i1, j0:j1] |= (fx >= near) & (fx <= far) & (np.abs(fy) <= lat)

    def _plan_gap_fill(self, pose: Pose) -> bool:
        """Coverage feedback: find floor patches the camera never saw (whatever the cause: a skipped
        waypoint, a detour, an avoidance move) and append viewing poses for them to the path."""
        from scipy import ndimage

        self._gap_passes += 1
        gp = self.planner
        gp.set_dynamic(self._all_obstacles())
        floor = (gp._dist_static > self.cfg.gap_wall_clearance_m) & self._gap_region
        unseen = floor & ~self._seen
        labels, n = ndimage.label(unseen)
        if n == 0:
            return False
        boxes = self._blocking_boxes(None)
        look = 0.5 * sum(self.cfg.fpv_fov_forward_m)
        targets = []
        sizes = np.asarray(ndimage.sum(unseen, labels, range(1, n + 1)))
        for lab, size in zip(range(1, n + 1), sizes):
            if size < self.cfg.gap_min_cells:
                continue
            ii, jj = np.nonzero(labels == lab)
            # one viewing pose per 25 cm block of the patch, spread over all of it
            blk = max(1, int(round(0.25 / gp.res)))
            blocks: Dict[Tuple[int, int], Tuple[int, int]] = {}
            for i, j in zip(ii.tolist(), jj.tolist()):
                key = (i // blk, j // blk)
                ci, cj = key[0] * blk + blk // 2, key[1] * blk + blk // 2
                if key not in blocks or (i - ci) ** 2 + (j - cj) ** 2 < (blocks[key][0] - ci) ** 2 + (blocks[key][1] - cj) ** 2:
                    blocks[key] = (i, j)
            for i, j in blocks.values():
                cx, cy = gp.point((int(i), int(j)))
                for k in range(16):
                    psi = 2 * math.pi * k / 16
                    vx, vy = cx - look * math.cos(psi), cy - look * math.sin(psi)
                    if gp.free((vx, vy), margin=0.04) and self._pose_free(vx, vy, psi, boxes, margin=0.04):
                        targets.append((vx, vy, psi, cx, cy))
                        break
                else:
                    self._seen[labels == lab] = True        # no pose can see this patch: stop asking
                    break
        if not targets:
            return False
        targets = targets[: self.cfg.gap_max_targets]
        order, cur = [], (pose[0], pose[1])
        while targets:
            k = min(range(len(targets)), key=lambda t: math.hypot(targets[t][0] - cur[0], targets[t][1] - cur[1]))
            vx, vy, psi, cx, cy = targets.pop(k)
            # stand-off, then the patch itself: the rover turns to face it (camera) and rolls over it (drum)
            order.append((vx, vy))
            order.append((cx, cy))
            cur = (cx, cy)
        self.explorer.waypoints.extend(order)
        self._emit("gap_fill", patches=int((sizes >= self.cfg.gap_min_cells).sum()), waypoints=len(order),
                   unseen_m2=round(float(unseen.sum()) * gp.res * gp.res, 2))
        return True

    def _skip_blocked_waypoints(self) -> None:
        """Coverage waypoints inside a safety margin are moved to the nearest free spot
        (dropping them would make the rover cut a whole row short); hopeless ones are skipped."""
        self.planner.set_dynamic(self._all_obstacles())
        while not self.explorer.is_complete:
            i = self.explorer.current_idx
            wp = self.explorer.waypoints[i]
            if self.planner.free(wp):
                break
            moved = self.planner.nearest_free(wp, 0.35)
            if moved is not None:
                self.explorer.waypoints[i] = moved
                if wp in self._detour_pts:
                    self._detour_pts.add(moved)
                break
            self.explorer.current_idx += 1

    def _n_obs(self, object_id: int) -> int:
        obj = self.world.map.get_object(object_id)
        return int(obj.attributes.get("n_obs", 0)) if obj else 0

    def _st_approach(self, pose: Pose) -> None:
        while self._path and len(self._path) > 1 and math.hypot(self._path[0][0] - pose[0], self._path[0][1] - pose[1]) < 0.08:
            self._path.pop(0)
        if self._path and len(self._path) > 1:
            px, py = self._path[0]
            self._goto(pose, (px, py, 0.0), self.cfg.approach_speed_ms, tol=0.08)
            return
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
        if method == METHOD_ARM and self._refine_ev is not None:
            # Grasp only what the sensors positively show is there: the same likelihood test that
            # verifies a pick afterwards must say STILL now. A phantom (noise/ghost cluster) fails here
            # instead of being "picked" and claimed.
            verdict, info = decide(self._refine_ev, self.cfg.verify)
            if verdict != STILL:
                if self._refine_rounds < 2:
                    self._refine_rounds += 1
                    self._scan_until = self._sweeps + 1
                    self.tof.reset()
                    return
                self.world.mark_inspect_miss(obj.id)
                self.world.mark_inspect_miss(obj.id)          # not there twice over: drop the sighting
                self._emit("not_confirmed_for_grasp", object_id=obj.id, evidence=info)
                self._set_state("SELECT")
                return
        self._target = PickTarget(obj.id, obj.pose.position.x, obj.pose.position.y,
                                  obj.attributes["size_class"], obj.attributes["label"], method,
                                  int(obj.attributes.get("attempts", 0)), True)
        tx, ty = self._target.x_m, self._target.y_m
        plan = self._choose_approach(pose, tx, ty, method, obj.id)
        if plan is None:
            self._no_approach(obj.id, method, tx, ty)
            self._set_state("SELECT")
            return
        look, path = plan
        if math.hypot(look[0] - pose[0], look[1] - pose[1]) <= 0.08:
            psi = look[2]
            reach = self._reach(method)
            self._goal = (tx - reach * math.cos(psi), ty - reach * math.sin(psi), psi)
            self._set_state("ALIGN")
            return
        # refined position or a method change needs a different look spot
        self._refine_replans += 1
        if self._refine_replans > 2:
            self.world.mark_attempt_failed(obj.id, method)
            self._emit("pick_failed", object_id=obj.id, method=method, reason="approach kept moving after refine")
            self._set_state("SELECT")
            return
        self._goal, self._path = plan
        self._set_state("APPROACH")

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
        # Back up so the pick spot sits on the ToF floor ring, where even a short object shows.
        tx = self.cfg.arm_taught_xy[self.cfg.arm_location][0]
        self._backup_left = max(0.0, self._verify_m(tid) - tx)
        self._backup_from = (pose[0], pose[1])
        self._set_state("VERIFY_BACKUP")

    def _st_verify_backup(self, pose: Pose) -> None:
        moved = math.hypot(pose[0] - self._backup_from[0], pose[1] - self._backup_from[1])
        if moved < self._backup_left and self.io.now() - self._t_state < 8.0:
            self._drive(-0.08, 0.0, 0)
            return
        self._begin_scan(1, state="VERIFY")
        self.io.poll_fpv()   # drop frames queued before/during the grasp
        obj = self.world.map.get_object(self._target.object_id)
        self._verify_xy = (self._target.x_m, self._target.y_m)
        self._verify_extent = float(obj.attributes.get("extent_m", 0.0)) if obj else 0.0
        self._verify_height = float(obj.attributes.get("height_m", 0.0)) if obj else 0.0
        self._verify_cands = candidate_offsets(self.cfg.verify)
        self._verify_ev = self._new_spot_evidence(obj)
        self._verify_rounds = 1

    def _collect_verify_evidence(self) -> None:
        self._collect_spot_evidence(self._verify_ev, self._verify_xy, self._verify_extent, self._verify_height,
                                    self._verify_cands)

    def _new_spot_evidence(self, obj) -> SpotEvidence:
        h = float(obj.attributes.get("height_m", 0.0)) if obj else 0.0
        fastener = obj is not None and obj.attributes.get("label") in ("Bolt", "Screw", "Nut", "Washer")
        thin = obj is None or obj.attributes.get("source") == "fpv" or h < self.cfg.verify.thin_height_m
        return SpotEvidence(n_candidates=len(candidate_offsets(self.cfg.verify)), fpv_can_see=fastener,
                            tof_usable=not thin)

    def _collect_spot_evidence(self, ev: SpotEvidence, xy, extent: float, obj_height: float, cands) -> None:
        """Gather this sweep's returns around a spot (see verification.py for the decision)."""
        tx, ty = xy
        vp = self.cfg.verify
        r_obj = 0.06 + extent / 2 + 1.5 * self._sigma()   # a missed object may sit off the mapped spot
        radius = min(0.05, max(vp.min_radius_m, extent / 2))
        height = min(0.10, max(vp.min_height_m, obj_height))
        mount_h = self.tof.geom.mount_height_m
        for h in self.tof.hits:
            if math.hypot(h.x_m - tx, h.y_m - ty) < r_obj and h.z_m > max(vp.proud_min_m, vp.proud_k * h.z_sigma_m):
                ev.proud += 1
                continue
            if math.isnan(h.fx_m) or h.sigma_m <= 0:
                continue
            # the hit carries the beam's floor intercept and its deficit: floor range, measured range
            s_f = math.hypot(h.fx_m - h.sx_m, h.fy_m - h.sy_m)
            if s_f < 1e-6:
                continue
            d_floor = math.hypot(s_f, mount_h)
            measured = d_floor - h.deficit_m
            for k, (ox, oy) in enumerate(cands):
                d_obj = object_range(h.sx_m, h.sy_m, h.fx_m, h.fy_m, d_floor, mount_h, tx + ox, ty + oy, radius, height)
                if d_obj is None:
                    continue
                llr = beam_llr(measured, d_floor, d_obj, h.sigma_m, vp)
                if llr is not None:
                    ev.llr[k] += llr
                    ev.beams[k] += 1

    def _st_verify(self, pose: Pose) -> None:
        """DUM-E has no grasp sensor. A pick counts only with *positive* evidence that the spot is now
        empty; the decision is statistical over all beams aimed at it (real ToF noise is ~8 mm here).
        Undecided after a sweep: sweep again, up to `verify.max_sweeps`, then fail the attempt."""
        self._drive(0.0, 0.0, 0)
        if self._sweeps < self._scan_until:
            return
        tid = self._target.object_id
        verdict, info = decide(self._verify_ev, self.cfg.verify)
        if verdict not in (STILL, EMPTY) and self._verify_rounds < self.cfg.verify.max_sweeps:
            self._verify_rounds += 1
            self._scan_until = self._sweeps + 1
            self.tof.reset()
            return
        info["sweeps"] = self._verify_rounds
        obj = self.world.map.get_object(tid)
        if verdict != EMPTY:
            if obj is not None:
                self.world.mark_attempt_failed(tid, METHOD_ARM)
            reason = "object still seen after grasp" if verdict == STILL else "could not verify the spot is empty"
            self._emit("pick_failed", object_id=tid, method=METHOD_ARM, reason=reason, evidence=info)
        else:
            if obj is not None:
                self.world.mark_picked(tid, METHOD_ARM)
            self._emit("picked", object_id=tid, method=METHOD_ARM, evidence=info)
        self._set_state("SELECT")

    def _in_fpv_view(self, pose: Pose, x: float, y: float) -> bool:
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = x - pose[0], y - pose[1]
        rx, ry = c * dx + s * dy, -s * dx + c * dy
        near, far = self.cfg.fpv_fov_forward_m
        return near + 0.02 <= rx <= far - 0.02 and abs(ry) <= self.cfg.fpv_fov_lateral_m - 0.02

    def _st_backoff(self, pose: Pose) -> None:
        """Reverse out of the contact until the planner's safety margin is clear (max 0.3 m / 4 s)."""
        moved = math.hypot(pose[0] - self._backoff_from[0], pose[1] - self._backoff_from[1])
        self.planner.set_dynamic(self._all_obstacles())
        done = (moved >= 0.08 and self.planner.free((pose[0], pose[1]))) or moved >= 0.30 \
            or self.io.now() - self._t_state > 4.0
        if not done:
            if self._clear_behind(pose, 0.10):
                self._drive(-0.10, 0.0, 0)
            else:
                self._drive(0.0, 0.6, 0)   # something mapped behind us: turn away instead of reversing into it
        else:
            self._drive(0.0, 0.0, 0)
            self._set_state("SELECT")

    _ESCAPE_MOVES = ((-0.08, 0.0), (0.08, 0.0), (0.0, 0.8), (0.0, -0.8), (-0.06, 0.6), (-0.06, -0.6))

    def _st_escape(self, pose: Pose) -> None:
        """Stalled or wedged. Simulate short manoeuvres against the known structure + mapped obstacles and
        execute the collision-free one that gains the most clearance *and* progress away from where we
        got stuck (no undoing the previous move). Done when there is room to plan out or the rover has
        moved 15 cm. If that fails, give up on the current target, mark a no-go zone and try again with
        longer moves; abort only if the rover cannot move at all."""
        start, prev_state = self._escape_from
        clear = self.planner.clearance((pose[0], pose[1]))
        moved = math.hypot(pose[0] - start[0], pose[1] - start[1])
        if self._escape_plan is None or self.io.now() >= self._escape_until:
            if self._escape_try > 0 and (clear >= self.cfg.narrow_inflate_m - 1e-6 or moved >= 0.15):
                self._drive(0.0, 0.0, 0)
                self._emit("escaped", moves=self._escape_try)
                self._stall_ref = None
                self._escape_plan = None
                self._set_state("SELECT")
                return
            if self._escape_try >= 8 * self._escape_round:
                if self._escape_round >= 3:
                    if moved > 0.04:
                        self._emit("escaped", moves=self._escape_try, partial=True)
                        self._escape_plan = None
                        self._set_state("SELECT")
                    else:
                        self._emit("stuck", pose=[round(v, 2) for v in pose])
                        self.abort("stuck: no escape move frees the rover")
                    return
                # escalate: whatever we were going for is not worth it; avoid this spot; longer moves
                self._escape_round += 1
                if self._target is not None:
                    self.world.mark_unreachable(self._target.object_id, "rover wedged on approach")
                    self._target = None
                self._bump_obstacles.append((start[0], start[1], 0.15))
                self._explore_key = None
                self._emit("escape_escalated", round=self._escape_round)
            horizon = 1.0 * self._escape_round
            self._escape_plan = self._best_escape(pose, start, horizon)
            self._escape_until = self.io.now() + horizon
            self._escape_try += 1
        v, w = self._escape_plan
        self.io.drive(v, w, 0)    # bypass _drive: escape moves must not reset the stall detector

    def _best_escape(self, pose: Pose, start: Optional[Pose] = None, horizon: float = 1.0) -> Tuple[float, float]:
        boxes = self._blocking_boxes(None)
        gp = self.planner
        start = start or pose
        last = self._escape_last
        best, best_score = None, -1e9
        steps = max(1, int(round(horizon / 0.1)))
        for v in (-0.08, 0.08, -0.04, 0.04, 0.0):
            for w in (0.0, 0.5, -0.5, 1.0, -1.0):
                if v == 0.0 and w == 0.0:
                    continue
                x, y, th = pose
                ok = True
                for _ in range(steps):
                    x += v * math.cos(th) * 0.1
                    y += v * math.sin(th) * 0.1
                    th += w * 0.1
                    if not self._pose_free(x, y, th, boxes, margin=0.0):
                        ok = False
                        break
                if not ok:
                    continue
                progress = math.hypot(x - start[0], y - start[1])
                score = gp.clearance((x, y)) + 0.5 * progress
                if last is not None and v * last[0] < 0 and abs(w - last[1]) < 1e-9:
                    score -= 0.2          # don't undo the previous escape move
                if score > best_score:
                    best, best_score = (v, w), score
        if best is None:   # nothing is collision-free in the model: fall back to the fixed sequence
            best = self._ESCAPE_MOVES[min(self._escape_try, len(self._ESCAPE_MOVES) - 1) % len(self._ESCAPE_MOVES)]
        self._escape_last = best
        return best

    def _trapped(self, pose: Pose) -> bool:
        """Progress watchdog: < 0.5 m of travel in 120 s while exploring/recovering means some local
        loop (stall -> escape -> re-plan into the same corner). Mark the spot a no-go zone for the
        planner, drop the waypoints inside it, and move on."""
        now = self.io.now()
        # slow but productive stationary work is not a trap; neither is a pick just made
        if self.state in ("ARM", "VERIFY", "VERIFY_BACKUP", "PASS", "WAIT_DROP", "FINAL", "ALIGN", "REFINE",
                          "DONE", "ABORTED") or (self.events and self.events[-1]["event"] == "picked"):
            self._progress_ref = (now, pose[0], pose[1])
            return False
        t0, x0, y0 = self._progress_ref
        if math.hypot(pose[0] - x0, pose[1] - y0) > 0.5:
            self._progress_ref = (now, pose[0], pose[1])
            return False
        if now - t0 < 120.0:
            return False
        self._progress_ref = (now, pose[0], pose[1])
        self._bump_obstacles.append((x0, y0, 0.30))
        before = len(self.explorer.waypoints)
        keep = self.explorer.waypoints[: self.explorer.current_idx] + [
            w for w in self.explorer.waypoints[self.explorer.current_idx:] if math.hypot(w[0] - x0, w[1] - y0) > 0.45]
        self.explorer.waypoints = keep
        self._explore_key = None
        if self._target is not None:
            self.world.mark_unreachable(self._target.object_id, "rover trapped on approach")
        self._emit("trapped", at=(round(x0, 2), round(y0, 2)), dropped_waypoints=before - len(keep))
        self._set_state("SELECT")
        return True

    def _stalled(self, pose: Pose) -> bool:
        """Commanded motion for > 1.5 s without the pose changing (wheels blocked)."""
        moving_cmd = self._moving
        now = self.io.now()
        if not moving_cmd:
            self._stall_ref = None
            return False
        if self._stall_ref is None:
            self._stall_ref = (now, pose)
            return False
        t0, p0 = self._stall_ref
        if math.hypot(pose[0] - p0[0], pose[1] - p0[1]) > 0.01 or abs(wrap_angle(pose[2] - p0[2])) > 0.05:
            self._stall_ref = (now, pose)
            return False
        if now - t0 > 1.5:
            self._stall_ref = None
            return True
        return False

    def _clear_behind(self, pose: Pose, dist: float) -> bool:
        """Footprint free after moving `dist` straight back (negative: forward)."""
        boxes = self._blocking_boxes(None)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return self._pose_free(pose[0] - dist * c, pose[1] - dist * s, pose[2], boxes, margin=0.0)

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

    def _no_approach(self, object_id: int, method: str, x: float, y: float) -> None:
        """No collision-free pose for this tool. The drum's pose is the tightest (the head sits
        right over the object), so fall back to the arm before giving up."""
        if method == METHOD_DRUM and self.arm is not None:
            self.world.mark_drum_unreachable(object_id)
            self._emit("drum_unreachable", object_id=object_id, x_m=round(x, 3), y_m=round(y, 3))
            return
        self.world.mark_unreachable(object_id, f"no collision-free approach for the {method}")
        self._emit("unreachable", object_id=object_id, method=method, x_m=round(x, 3), y_m=round(y, 3))

    def _plan_path(self, start, goal):
        """Rotation-safe clearance first; if that closes a gap the rover can drive straight through
        (e.g. between a tool chest and a bench leg), fall back to the straight-driving clearance."""
        path = self.planner.plan(start, goal)
        if path is None:
            path = self.planner.plan(start, goal, inflate=self.cfg.narrow_inflate_m)
        return path

    def _reach(self, method: str) -> float:
        if method == METHOD_DRUM:
            return self.cfg.drum_lever_arm_m - self.cfg.pass_overshoot_m
        return self.cfg.arm_taught_xy[self.cfg.arm_location][0]

    def _dynamic_obstacles(self, exclude_id: Optional[int] = None) -> List[Tuple[float, float, float]]:
        """Mapped large objects + bumper contacts. Contacts right next to the excluded target were
        caused by that target, so they do not block reaching it."""
        obs = self.world.obstacles(exclude_id)
        tgt = self.world.map.get_object(exclude_id) if exclude_id is not None else None
        for bx, by, br in self._bump_obstacles:
            if tgt is not None and math.hypot(bx - tgt.pose.position.x, by - tgt.pose.position.y) < 0.15 + br:
                continue
            obs.append((bx, by, br))
        return obs

    def _blocking_boxes(self, exclude_id: Optional[int]) -> List[StaticBox]:
        out = [b for b in self.static_boxes if b.blocks_rover]
        for ox, oy, r in self._dynamic_obstacles(exclude_id):
            out.append(StaticBox("mapped", ox - r, oy - r, ox + r, oy + r))
        return out

    def _pose_free(self, x: float, y: float, th: float, boxes: Sequence[StaticBox], margin: float = 0.015) -> bool:
        x0, y0, x1, y1 = self.bounds
        corners = footprint(x, y, th)
        if any(not (x0 <= cx <= x1 and y0 <= cy <= y1) for cx, cy in corners):
            return False
        return not any(rect_hits_box(corners, b, margin) for b in boxes)

    def _pass_clear(self, pose: Pose, goal: Pose, exclude_id: Optional[int]) -> bool:
        boxes = self._blocking_boxes(exclude_id)
        th = goal[2]
        sx, sy = pose[0], pose[1]
        n = max(2, int(math.hypot(goal[0] - sx, goal[1] - sy) / 0.04))
        return all(self._pose_free(sx + (goal[0] - sx) * k / n, sy + (goal[1] - sy) * k / n, th, boxes)
                   for k in range(n + 1))

    def _choose_approach(self, pose: Pose, tx: float, ty: float, method: str, object_id: int):
        """Pick a heading whose look-pose, straight pick pass and transit path are all collision free.

        Returns (goal pose for the look stop, transit path) or None if the target cannot be reached.
        Headings closest to the direct line from the rover are tried first."""
        boxes = self._blocking_boxes(object_id)
        self.planner.set_dynamic(self._dynamic_obstacles(object_id))
        reach_pick = self._reach(method)
        reach_look = max(reach_pick + self.cfg.standoff_m, self._look_m(object_id))
        direct = math.atan2(ty - pose[1], tx - pose[0])
        n = self.cfg.approach_headings
        cands = sorted((2 * math.pi * k / n for k in range(n)), key=lambda a: abs(wrap_angle(a - direct)))
        for psi in cands:
            ux, uy = math.cos(psi), math.sin(psi)
            look = (tx - reach_look * ux, ty - reach_look * uy)
            pick = (tx - reach_pick * ux, ty - reach_pick * uy)
            if not self._pose_free(look[0], look[1], psi, boxes) or not self._pose_free(pick[0], pick[1], psi, boxes):
                continue
            if not self._pass_clear((look[0], look[1], psi), (pick[0], pick[1], psi), object_id):
                continue
            if not self.planner.free(look):
                continue
            path = self._plan_path((pose[0], pose[1]), look)
            if path is None:
                continue
            return (look[0], look[1], psi), path
        return None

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

    def _verify_m(self, object_id: int) -> float:
        """Forward distance for the post-grasp check: FPV objects mid-view of the camera; ToF objects
        on the floor ring, where an empty spot returns floor hits (positive evidence)."""
        obj = self.world.map.get_object(object_id)
        if obj is not None and obj.attributes.get("source") == "fpv":
            return self.cfg.fpv_look_m
        g = self.tof.geom
        h = float(obj.attributes.get("height_m", 0.0)) if obj is not None else 0.0
        return g.mount_x_m + g.verify_distance_m(max(self.cfg.verify.min_height_m, min(0.10, h)))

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
        # Turning on the spot swings the front corners (head + bumper) through a 0.21 m radius.
        # In a tight spot (under the bench, beside a tyre) check the swept footprint against known
        # structure first; if the turn would hit it, back straight out instead.
        if abs(w) > 0.2 and abs(v) < 0.05 and self.static_boxes:
            pose = self.io.get_pose()
            if self.planner.clearance((pose[0], pose[1])) < self.cfg.plan_inflate_m + 0.02:
                boxes = [b for b in self.static_boxes if b.blocks_rover]
                turn_ok = all(self._pose_free(pose[0], pose[1], pose[2] + math.copysign(a, w), boxes, margin=0.005)
                              for a in (0.15, 0.3, 0.45))
                if not turn_ok:
                    if self._clear_behind(pose, 0.06):
                        v, w = -0.06, 0.0
                    elif self._clear_behind(pose, -0.06):   # wall behind (e.g. under the bench): creep forward
                        v, w = 0.06, 0.0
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
        obj = self.world.map.get_object(self._target.object_id) if self._target is not None else None
        self._refine_ev = self._new_spot_evidence(obj) if obj is not None else None
        self._refine_rounds = 1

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
