"""4-State Ring-Buffer Delay-Compensated Extended Kalman Filter (DC-EKF)."""

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional, Tuple
import numpy as np


def wrap_angle(angle: float) -> float:
    """Wrap angle to (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


@dataclass
class EKFHistoryEntry:
    t_s: float
    x: np.ndarray        # (4,) [x, y, theta, b_g]
    P: np.ndarray        # (4, 4)
    ds_m: float          # mean encoder displacement since prev step
    omega_z: float       # raw IMU Z angular rate (rad/s)
    dt_s: float          # step delta time
    occluded: bool       # whether rover was under vehicle / occluded


class DelayCompensatedEKF:
    """4-state [x, y, theta, b_g] EKF with 5s ring buffer and Mahalanobis gating."""

    def __init__(
        self,
        initial_state: Optional[np.ndarray] = None,
        buffer_maxlen: int = 500,
        q_s_per_m: float = 0.0025,
        q_theta_rad2: float = 0.0004,
        q_bias_rad2_s: float = 1e-7,
        r_cam_xy_m2: float = 0.0004,
        r_cam_theta_rad2: float = 0.0025,
        reacq_inflate_factor: float = 3.0,
        reacq_inflate_frames: int = 3,
        chi2_3dof: float = 11.345,
        chi2_2dof: float = 9.210,
        tag_area_tol: float = 0.25,
    ) -> None:
        self.x = (
            np.array(initial_state, dtype=float).reshape(4)
            if initial_state is not None
            else np.zeros(4, dtype=float)
        )
        self.P = np.diag([0.01, 0.01, 0.02, 1e-4])

        self.q_s_per_m = q_s_per_m
        self.q_theta_rad2 = q_theta_rad2
        self.q_bias_rad2_s = q_bias_rad2_s
        self.r_cam_xy_m2 = r_cam_xy_m2
        self.r_cam_theta_rad2 = r_cam_theta_rad2
        self.reacq_inflate_factor = reacq_inflate_factor
        self.reacq_inflate_frames = reacq_inflate_frames
        self.chi2_3dof = chi2_3dof
        self.chi2_2dof = chi2_2dof
        self.tag_area_tol = tag_area_tol

        self.buffer: Deque[EKFHistoryEntry] = deque(maxlen=buffer_maxlen)
        self.occluded: bool = False
        self._reacq_countdown: int = 0
        self.last_cctv_t_s: Optional[float] = None
        self.rejected_updates: int = 0
        self.accepted_updates: int = 0

    @staticmethod
    def _propagate_state(
        x: np.ndarray,
        P: np.ndarray,
        ds_m: float,
        omega_z: float,
        dt_s: float,
        q_s_per_m: float,
        q_theta_rad2: float,
        q_bias_rad2_s: float,
        occluded: bool,
        impact_spike: bool = False,
    ) -> Tuple[np.ndarray, np.ndarray]:
        theta = x[2]
        b_g = x[3]
        omega_corr = omega_z - b_g
        theta_mid = theta + 0.5 * omega_corr * dt_s

        x_next = np.array([
            x[0] + ds_m * math.cos(theta_mid),
            x[1] + ds_m * math.sin(theta_mid),
            wrap_angle(theta + omega_corr * dt_s),
            b_g,
        ], dtype=float)

        F = np.eye(4, dtype=float)
        F[0, 2] = -ds_m * math.sin(theta_mid)
        F[0, 3] = -0.5 * ds_m * dt_s * math.sin(theta_mid)
        F[1, 2] = ds_m * math.cos(theta_mid)
        F[1, 3] = 0.5 * ds_m * dt_s * math.cos(theta_mid)
        F[2, 3] = -dt_s

        # Longitudinal noise scales with |ds|; inflate on concrete expansion-joint impact
        q_s = max(1e-6, q_s_per_m * abs(ds_m)) * (4.0 if impact_spike else 1.0)
        c, s = math.cos(theta_mid), math.sin(theta_mid)
        # Rotate longitudinal variance into (x, y) plus small lateral slip
        q_lat = 0.15 * q_s
        q_xx = q_s * c * c + q_lat * s * s
        q_yy = q_s * s * s + q_lat * c * c
        q_xy = (q_s - q_lat) * c * s

        Q = np.zeros((4, 4), dtype=float)
        Q[0, 0] = q_xx
        Q[0, 1] = q_xy
        Q[1, 0] = q_xy
        Q[1, 1] = q_yy
        Q[2, 2] = q_theta_rad2 * dt_s
        Q[3, 3] = 0.0 if occluded else q_bias_rad2_s * dt_s

        P_next = F @ P @ F.T + Q
        return x_next, P_next

    def predict(
        self,
        t_s: float,
        ds_m: float,
        omega_z_rads: float,
        dt_s: float,
        occluded: Optional[bool] = None,
        impact_spike: bool = False,
    ) -> np.ndarray:
        """Advance EKF by one odometry + IMU step and append to ring buffer."""
        if occluded is not None:
            if occluded and not self.occluded:
                self._reacq_countdown = self.reacq_inflate_frames
            self.occluded = occluded

        self.x, self.P = self._propagate_state(
            self.x,
            self.P,
            ds_m,
            omega_z_rads,
            dt_s,
            self.q_s_per_m,
            self.q_theta_rad2,
            self.q_bias_rad2_s,
            self.occluded,
            impact_spike=impact_spike,
        )
        self.buffer.append(
            EKFHistoryEntry(
                t_s=t_s,
                x=self.x.copy(),
                P=self.P.copy(),
                ds_m=ds_m,
                omega_z=omega_z_rads,
                dt_s=dt_s,
                occluded=self.occluded,
            )
        )
        return self.x.copy()

    def update_cctv(
        self,
        t_cap_s: float,
        z_meas: np.ndarray,
        has_theta: bool = True,
        area_ratio: float = 1.0,
        in_car_mask: bool = False,
        force_accept: bool = False,
    ) -> bool:
        """Apply delayed CCTV measurement at capture timestamp and re-propagate."""
        if in_car_mask or abs(area_ratio - 1.0) > self.tag_area_tol:
            self.rejected_updates += 1
            return False

        # Find buffer entry closest to t_cap_s
        if not self.buffer:
            idx = None
            x_j = self.x.copy()
            P_j = self.P.copy()
        else:
            buf_list = list(self.buffer)
            idx = min(range(len(buf_list)), key=lambda i: abs(buf_list[i].t_s - t_cap_s))
            x_j = buf_list[idx].x.copy()
            P_j = buf_list[idx].P.copy()

        inflate = self.reacq_inflate_factor if self._reacq_countdown > 0 else 1.0

        if has_theta:
            H = np.zeros((3, 4), dtype=float)
            H[0, 0] = 1.0
            H[1, 1] = 1.0
            H[2, 2] = 1.0
            R = np.diag([
                self.r_cam_xy_m2 * inflate,
                self.r_cam_xy_m2 * inflate,
                self.r_cam_theta_rad2 * inflate,
            ])
            y = np.array([
                z_meas[0] - x_j[0],
                z_meas[1] - x_j[1],
                wrap_angle(z_meas[2] - x_j[2]),
            ], dtype=float)
            chi2_thresh = self.chi2_3dof
        else:
            H = np.zeros((2, 4), dtype=float)
            H[0, 0] = 1.0
            H[1, 1] = 1.0
            R = np.diag([
                self.r_cam_xy_m2 * inflate,
                self.r_cam_xy_m2 * inflate,
            ])
            y = np.array([z_meas[0] - x_j[0], z_meas[1] - x_j[1]], dtype=float)
            chi2_thresh = self.chi2_2dof

        S = H @ P_j @ H.T + R
        S_inv = np.linalg.inv(S)
        d2 = float(y.T @ S_inv @ y)

        if not force_accept and d2 > chi2_thresh:
            self.rejected_updates += 1
            return False

        K = P_j @ H.T @ S_inv
        x_upd = x_j + K @ y
        x_upd[2] = wrap_angle(x_upd[2])
        I_KH = np.eye(4) - K @ H
        P_upd = I_KH @ P_j @ I_KH.T + K @ R @ K.T

        if self._reacq_countdown > 0:
            self._reacq_countdown -= 1
        self.occluded = False
        self.last_cctv_t_s = t_cap_s
        self.accepted_updates += 1

        if idx is None:
            self.x = x_upd
            self.P = P_upd
            return True

        # Replace index idx and re-propagate forward to t_now
        buf_list[idx].x = x_upd.copy()
        buf_list[idx].P = P_upd.copy()
        x_curr, P_curr = x_upd, P_upd
        for k in range(idx + 1, len(buf_list)):
            entry = buf_list[k]
            x_curr, P_curr = self._propagate_state(
                x_curr,
                P_curr,
                entry.ds_m,
                entry.omega_z,
                entry.dt_s,
                self.q_s_per_m,
                self.q_theta_rad2,
                self.q_bias_rad2_s,
                entry.occluded,
            )
            entry.x = x_curr.copy()
            entry.P = P_curr.copy()

        self.buffer = deque(buf_list, maxlen=self.buffer.maxlen)
        self.x = x_curr
        self.P = P_curr
        return True

    def interpolate_pose(self, t_query_s: float) -> Tuple[float, float, float, float]:
        """Linearly interpolate (x, y, theta, sigma_xy) from ring buffer at t_query_s."""
        if not self.buffer:
            sigma = math.sqrt(max(0.0, self.P[0, 0] + self.P[1, 1]))
            return float(self.x[0]), float(self.x[1]), float(self.x[2]), sigma

        buf_list = list(self.buffer)
        if t_query_s <= buf_list[0].t_s:
            e = buf_list[0]
            sigma = math.sqrt(max(0.0, e.P[0, 0] + e.P[1, 1]))
            return float(e.x[0]), float(e.x[1]), float(e.x[2]), sigma
        if t_query_s >= buf_list[-1].t_s:
            e = buf_list[-1]
            sigma = math.sqrt(max(0.0, e.P[0, 0] + e.P[1, 1]))
            return float(e.x[0]), float(e.x[1]), float(e.x[2]), sigma

        for i in range(len(buf_list) - 1):
            a, b = buf_list[i], buf_list[i + 1]
            if a.t_s <= t_query_s <= b.t_s:
                span = b.t_s - a.t_s
                alpha = (t_query_s - a.t_s) / span if span > 1e-9 else 0.0
                x = float(a.x[0] + alpha * (b.x[0] - a.x[0]))
                y = float(a.x[1] + alpha * (b.x[1] - a.x[1]))
                dtheta = wrap_angle(float(b.x[2] - a.x[2]))
                theta = wrap_angle(float(a.x[2]) + alpha * dtheta)
                sig_a = math.sqrt(max(0.0, a.P[0, 0] + a.P[1, 1]))
                sig_b = math.sqrt(max(0.0, b.P[0, 0] + b.P[1, 1]))
                sigma = sig_a + alpha * (sig_b - sig_a)
                return x, y, theta, sigma

        sigma = math.sqrt(max(0.0, self.P[0, 0] + self.P[1, 1]))
        return float(self.x[0]), float(self.x[1]), float(self.x[2]), sigma

    @property
    def sigma_xy_m(self) -> float:
        return math.sqrt(max(0.0, self.P[0, 0] + self.P[1, 1]))
