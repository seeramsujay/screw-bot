"""Pure-pursuit path follower with Smith-predictor FPV visual servoing."""

import math
from typing import List, Optional, Tuple

from dock_server.estimation.dc_ekf import wrap_angle


class PathFollower:
    """Tracks planned BCD waypoints and applies delay-compensated FPV yaw nudges."""

    def __init__(
        self,
        cruise_speed_ms: float = 0.25,
        lookahead_m: float = 0.25,
        waypoint_tol_m: float = 0.10,
        max_omega_rads: float = 1.8,
        vis_delay_s: float = 0.135,
        servo_kp: float = 0.8,
    ) -> None:
        self.cruise_speed_ms = cruise_speed_ms
        self.lookahead_m = lookahead_m
        self.waypoint_tol_m = waypoint_tol_m
        self.max_omega_rads = max_omega_rads
        self.vis_delay_s = vis_delay_s
        self.servo_kp = servo_kp

        self.waypoints: List[Tuple[float, float]] = []
        self.current_idx: int = 0

    def set_waypoints(self, waypoints: List[Tuple[float, float]]) -> None:
        self.waypoints = list(waypoints)
        self.current_idx = 0

    @property
    def is_complete(self) -> bool:
        return self.current_idx >= len(self.waypoints)

    def compute_command(
        self,
        x_m: float,
        y_m: float,
        theta_rad: float,
        fpv_target_rel_xy: Optional[Tuple[float, float]] = None,
        human_paused: bool = False,
    ) -> Tuple[float, float]:
        """Return (linear_v_ms, angular_w_rads)."""
        if human_paused or self.is_complete:
            return 0.0, 0.0

        while self.current_idx < len(self.waypoints):
            tx, ty = self.waypoints[self.current_idx]
            if math.hypot(tx - x_m, ty - y_m) <= self.waypoint_tol_m:
                self.current_idx += 1
            else:
                break

        if self.is_complete:
            return 0.0, 0.0

        tx, ty = self.waypoints[self.current_idx]
        dist = math.hypot(tx - x_m, ty - y_m)
        desired_heading = math.atan2(ty - y_m, tx - x_m)
        heading_err = wrap_angle(desired_heading - theta_rad)

        # Rotate in place for sharp turns (> 40 deg)
        if abs(heading_err) > 0.70:
            v_cmd = 0.0
            w_cmd = max(-self.max_omega_rads, min(self.max_omega_rads, 2.0 * heading_err))
            return v_cmd, w_cmd

        v_cmd = min(self.cruise_speed_ms, max(0.10, dist))
        w_cmd = 1.8 * heading_err

        # Smith-predictor delay-compensated visual servoing nudge
        if fpv_target_rel_xy is not None:
            x_f, y_f = fpv_target_rel_xy
            x_f_pred = max(0.05, x_f - v_cmd * self.vis_delay_s)
            servo_w = self.servo_kp * math.atan2(y_f, x_f_pred)
            w_cmd += max(-0.45, min(0.45, servo_w))

        w_cmd = max(-self.max_omega_rads, min(self.max_omega_rads, w_cmd))
        return v_cmd, w_cmd
