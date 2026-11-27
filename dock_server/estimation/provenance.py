"""Spatial provenance engine: transit-lag back-projection, FPV cross-matching, and SQLite."""

from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
import math
from pathlib import Path
import sqlite3
from typing import Callable, Deque, Dict, List, Optional

from dock_server.comms.udp_protocol import BIN_ID_TO_NAME
from dock_server.estimation.dc_ekf import DelayCompensatedEKF


@dataclass
class FPVFloorDetection:
    t_s: float
    x_m: float
    y_m: float
    visual_class: str
    confidence: float
    snapshot_path: Optional[str] = None


@dataclass
class FastenerEventRecord:
    fastener_id: str
    session_id: str
    size_bin: str
    visual_class: str
    pickup_x_m: float
    pickup_y_m: float
    rover_theta_rad: float
    sigma_xy_m: float
    zone_label: str
    pickup_timestamp_utc: str
    snapshot_path: Optional[str] = None


class ProvenanceEngine:
    """Links bin-drop interrupts to exact pickup coordinates via lag back-projection."""

    def __init__(
        self,
        db_path: str | Path = "provenance.db",
        drum_lever_arm_m: float = 0.115,
        transit_lag_s: Optional[Dict[int, float]] = None,
        fpv_match_radius_m: float = 0.075,
        fpv_match_window_s: float = 0.4,
    ) -> None:
        self.db_path = str(db_path)
        self.drum_lever_arm_m = drum_lever_arm_m
        self.transit_lag_s = transit_lag_s or {1: 0.65, 2: 0.78, 3: 0.92}
        self.fpv_match_radius_m = fpv_match_radius_m
        self.fpv_match_window_s = fpv_match_window_s

        self.fpv_buffer: Deque[FPVFloorDetection] = deque(maxlen=300)
        self._recent_drop_times: Deque[float] = deque(maxlen=200)
        self._seq_counter: int = 0

        self._conn = sqlite3.connect(self.db_path, check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        self._init_schema()

    def _init_schema(self) -> None:
        self._conn.execute(
            """
            CREATE TABLE IF NOT EXISTS fastener_events (
                fastener_id TEXT PRIMARY KEY,
                session_id TEXT NOT NULL,
                size_bin TEXT NOT NULL,
                visual_class TEXT NOT NULL,
                pickup_x_m REAL NOT NULL,
                pickup_y_m REAL NOT NULL,
                rover_theta_rad REAL NOT NULL,
                sigma_xy_m REAL NOT NULL,
                zone_label TEXT NOT NULL,
                pickup_timestamp_utc TEXT NOT NULL,
                snapshot_path TEXT
            )
            """
        )
        self._conn.commit()

    def add_fpv_detection(self, det: FPVFloorDetection) -> None:
        self.fpv_buffer.append(det)

    def _match_fpv_detection(
        self, x_m: float, y_m: float, t_pickup_s: float
    ) -> Optional[FPVFloorDetection]:
        best: Optional[FPVFloorDetection] = None
        best_dist = float("inf")
        for det in self.fpv_buffer:
            if abs(det.t_s - t_pickup_s) > self.fpv_match_window_s:
                continue
            dist = math.hypot(det.x_m - x_m, det.y_m - y_m)
            if dist <= self.fpv_match_radius_m and dist < best_dist:
                best = det
                best_dist = dist
        return best

    def record_bin_drop(
        self,
        bin_id: int,
        t_drop_s: float,
        ekf: DelayCompensatedEKF,
        session_id: str = "default",
        zone_resolver: Optional[Callable[[float, float], str]] = None,
        wall_epoch_offset_s: float = 0.0,
    ) -> FastenerEventRecord:
        """Back-project a BIN_DROP event across dt_mech and persist to SQLite."""
        dt_mech = self.transit_lag_s.get(bin_id, 0.75)
        t_pickup_s = t_drop_s - dt_mech

        x_p, y_p, theta_p, sigma_xy = ekf.interpolate_pose(t_pickup_s)
        x_fastener = x_p + self.drum_lever_arm_m * math.cos(theta_p)
        y_fastener = y_p + self.drum_lever_arm_m * math.sin(theta_p)

        matched = self._match_fpv_detection(x_fastener, y_fastener, t_pickup_s)
        visual_class = matched.visual_class if matched else "Unclassified_Ferrous"
        snapshot_path = matched.snapshot_path if matched else None

        zone_label = zone_resolver(x_fastener, y_fastener) if zone_resolver else "Bay_Open_Floor"
        size_bin = BIN_ID_TO_NAME.get(bin_id, "Unknown_Bin")

        utc_dt = datetime.fromtimestamp(wall_epoch_offset_s + t_pickup_s, tz=timezone.utc)
        self._seq_counter += 1
        fastener_id = f"F-{utc_dt.strftime('%Y%m%d')}-{self._seq_counter:04d}"

        record = FastenerEventRecord(
            fastener_id=fastener_id,
            session_id=session_id,
            size_bin=size_bin,
            visual_class=visual_class,
            pickup_x_m=round(x_fastener, 4),
            pickup_y_m=round(y_fastener, 4),
            rover_theta_rad=round(theta_p, 4),
            sigma_xy_m=round(sigma_xy, 4),
            zone_label=zone_label,
            pickup_timestamp_utc=utc_dt.isoformat(),
            snapshot_path=snapshot_path,
        )

        self._conn.execute(
            """
            INSERT INTO fastener_events (
                fastener_id, session_id, size_bin, visual_class,
                pickup_x_m, pickup_y_m, rover_theta_rad, sigma_xy_m,
                zone_label, pickup_timestamp_utc, snapshot_path
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                record.fastener_id,
                record.session_id,
                record.size_bin,
                record.visual_class,
                record.pickup_x_m,
                record.pickup_y_m,
                record.rover_theta_rad,
                record.sigma_xy_m,
                record.zone_label,
                record.pickup_timestamp_utc,
                record.snapshot_path,
            ),
        )
        self._conn.commit()
        self._recent_drop_times.append(t_drop_s)
        return record

    def check_coalesced_drop_alert(self, now_s: float, window_s: float = 5.0) -> bool:
        """Return True if FPV detections exceed recorded drops by > 2 in 5s."""
        fpv_count = sum(1 for d in self.fpv_buffer if now_s - d.t_s <= window_s)
        drop_count = sum(1 for t in self._recent_drop_times if now_s - t <= window_s)
        return (fpv_count - drop_count) > 2

    def query_events(
        self, session_id: Optional[str] = None, size_bin: Optional[str] = None
    ) -> List[Dict]:
        query = "SELECT * FROM fastener_events WHERE 1=1"
        params: List[str] = []
        if session_id:
            query += " AND session_id = ?"
            params.append(session_id)
        if size_bin:
            query += " AND size_bin = ?"
            params.append(size_bin)
        query += " ORDER BY pickup_timestamp_utc DESC"
        rows = self._conn.execute(query, params).fetchall()
        return [dict(row) for row in rows]

    def close(self) -> None:
        self._conn.close()
