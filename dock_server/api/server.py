"""FastAPI REST + WebSocket server and built-in end-to-end simulation runner."""

import asyncio
import math
from pathlib import Path
import random
import time
from typing import Any, Dict, List, Optional, Tuple
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from dock_server.config_loader import load_all_configs
from dock_server.estimation.dc_ekf import DelayCompensatedEKF
from dock_server.estimation.provenance import FPVFloorDetection, ProvenanceEngine
from dock_server.planning.coverage_planner import TwoLayerCoveragePlanner, VehicleFootprint
from dock_server.planning.path_follower import PathFollower


REPO_ROOT = Path(__file__).resolve().parents[2]
WEB_UI_DIR = REPO_ROOT / "web_ui"


class DockRuntime:
    """Holds live EKF, planner, path follower, and provenance DB state."""

    def __init__(self, db_path: str | Path = "provenance.db") -> None:
        self.configs = load_all_configs()
        rover_cfg = self.configs["rover"]
        ekf_cfg = rover_cfg["ekf"]
        homog_cfg = self.configs["homography"]

        self.ekf = DelayCompensatedEKF(
            initial_state=[0.35, 0.35, 0.0, 0.0],
            q_s_per_m=ekf_cfg["q_s_per_m"],
            q_theta_rad2=ekf_cfg["q_theta_rad2"],
            q_bias_rad2_s=ekf_cfg["q_bias_rad2_s"],
            r_cam_xy_m2=ekf_cfg["r_cam_xy_m2"],
            r_cam_theta_rad2=ekf_cfg["r_cam_theta_rad2"],
            reacq_inflate_factor=ekf_cfg["reacq_inflate_factor"],
            reacq_inflate_frames=ekf_cfg["reacq_inflate_frames"],
            chi2_3dof=ekf_cfg["mahalanobis_chi2_3dof"],
            chi2_2dof=ekf_cfg["mahalanobis_chi2_2dof"],
            tag_area_tol=ekf_cfg["tag_area_tol"],
        )
        self.provenance = ProvenanceEngine(
            db_path=db_path,
            drum_lever_arm_m=rover_cfg["dimensions_m"]["drum_lever_arm_m"],
            transit_lag_s={int(k): float(v) for k, v in rover_cfg["transit_lag_s"].items()},
        )
        bounds = homog_cfg["bay_bounds_m"]
        plan_cfg = rover_cfg["planning"]
        self.planner = TwoLayerCoveragePlanner(
            bay_bounds_m=(bounds["min_x"], bounds["min_y"], bounds["max_x"], bounds["max_y"]),
            sweep_spacing_m=plan_cfg["sweep_spacing_m"],
            obstacle_inflation_m=plan_cfg["obstacle_inflation_m"],
            bumper_hole_size_m=plan_cfg["bumper_hole_size_m"],
        )
        # Seed default parked sedan in Bay 1 for visualization/demo
        self.planner.add_vehicle(VehicleFootprint("Bay_1_Sedan", center_x_m=3.1, center_y_m=2.0))
        self.current_plan = self.planner.plan()

        self.follower = PathFollower(cruise_speed_ms=plan_cfg["cruise_speed_ms"])
        self.follower.set_waypoints(self.current_plan.waypoints)

        self.mission_state: str = "IDLE"  # IDLE | RUNNING | PAUSED | COMPLETE
        self.human_paused: bool = False
        self.trail: List[Tuple[float, float]] = [(float(self.ekf.x[0]), float(self.ekf.x[1]))]
        self.ws_clients: List[WebSocket] = []

    def state_payload(self) -> Dict[str, Any]:
        return {
            "mission_state": self.mission_state,
            "human_paused": self.human_paused,
            "pose": {
                "x_m": round(float(self.ekf.x[0]), 4),
                "y_m": round(float(self.ekf.x[1]), 4),
                "theta_rad": round(float(self.ekf.x[2]), 4),
                "sigma_xy_m": round(float(self.ekf.sigma_xy_m), 4),
                "occluded": self.ekf.occluded,
            },
            "waypoint_progress": {
                "current": self.follower.current_idx,
                "total": len(self.follower.waypoints),
            },
            "trail": self.trail[-400:],
        }


def create_app(db_path: str | Path = "provenance.db") -> FastAPI:
    app = FastAPI(title="Screw-Bot Dock Server", version="0.1.0")
    runtime = DockRuntime(db_path=db_path)
    app.state.runtime = runtime

    class MissionCmd(BaseModel):
        action: str

    @app.get("/api/health")
    def health() -> Dict[str, str]:
        return {"status": "ok", "rover_id": runtime.configs["rover"]["rover_id"]}

    @app.get("/api/state")
    def get_state() -> Dict[str, Any]:
        return runtime.state_payload()

    @app.get("/api/plan")
    def get_plan() -> Dict[str, Any]:
        p = runtime.current_plan
        return {
            "bay_bounds": p.bay_bounds,
            "hard_obstacles": p.hard_obstacles,
            "undercarriage_zones": p.undercarriage_zones,
            "waypoints": p.waypoints,
        }

    @app.get("/api/events")
    def get_events(session_id: Optional[str] = None, size_bin: Optional[str] = None) -> Dict[str, Any]:
        events = runtime.provenance.query_events(session_id=session_id, size_bin=size_bin)
        return {"count": len(events), "events": events}

    @app.post("/api/mission")
    async def mission_control(cmd: MissionCmd) -> Dict[str, Any]:
        act = cmd.action.lower()
        if act == "start":
            runtime.mission_state = "RUNNING"
            runtime.human_paused = False
        elif act == "pause":
            runtime.mission_state = "PAUSED"
        elif act == "stop":
            runtime.mission_state = "IDLE"
        elif act == "replan":
            runtime.current_plan = runtime.planner.plan()
            runtime.follower.set_waypoints(runtime.current_plan.waypoints)
        await _broadcast(runtime, {"type": "state", "data": runtime.state_payload()})
        return runtime.state_payload()

    @app.post("/api/sim/demo_run")
    async def run_demo_simulation(steps: int = 120) -> Dict[str, Any]:
        """Run a fast simulated sweep with under-car occlusion and fastener pickups."""
        runtime.mission_state = "RUNNING"
        rng = random.Random(42)
        t_now = time.time()
        dt = 0.1
        new_events = []

        for step in range(steps):
            if runtime.follower.is_complete:
                runtime.mission_state = "COMPLETE"
                break
            x, y, th = float(runtime.ekf.x[0]), float(runtime.ekf.x[1]), float(runtime.ekf.x[2])
            v, w = runtime.follower.compute_command(x, y, th)
            ds = v * dt
            under_car = "Under_Chassis" in runtime.planner.resolve_zone_label(x, y)
            t_sim = t_now + step * dt
            runtime.ekf.predict(t_sim, ds, w, dt, occluded=under_car)
            if not under_car and step % 2 == 0:
                import numpy as np
                runtime.ekf.update_cctv(t_sim, np.array([runtime.ekf.x[0], runtime.ekf.x[1], runtime.ekf.x[2]]))
            runtime.trail.append((round(float(runtime.ekf.x[0]), 3), round(float(runtime.ekf.x[1]), 3)))

            if step > 10 and step % 18 == 0:
                bid = rng.choice([1, 2, 3])
                vcls = rng.choice(["Bolt", "Screw", "Nut", "Washer"])
                fx = float(runtime.ekf.x[0]) + 0.115 * math.cos(float(runtime.ekf.x[2]))
                fy = float(runtime.ekf.x[1]) + 0.115 * math.sin(float(runtime.ekf.x[2]))
                runtime.provenance.add_fpv_detection(FPVFloorDetection(t_sim - 0.75, fx, fy, vcls, 0.91))
                rec = runtime.provenance.record_bin_drop(
                    bin_id=bid,
                    t_drop_s=t_sim,
                    ekf=runtime.ekf,
                    session_id="demo-sim",
                    zone_resolver=runtime.planner.resolve_zone_label,
                )
                new_events.append(rec.__dict__)

        await _broadcast(runtime, {"type": "state", "data": runtime.state_payload()})
        return {"simulated_steps": steps, "logged_events": len(new_events), "state": runtime.state_payload()}

    @app.post("/api/pickup/sim_run")
    async def pickup_sim_run(seed: int = 0, arm: bool = True, max_time_s: float = 1800.0) -> Dict[str, Any]:
        """Run the ToF + semantic-map + drum/DUM-E pickup mission in the simulator."""
        from dock_server.mission.run_pickup import run_sim

        report, mission = await asyncio.get_running_loop().run_in_executor(
            None, lambda: run_sim(arm, seed, max_time_s, False)
        )
        runtime.semantic_map = mission.world.map
        return report

    @app.get("/api/semantic/objects")
    def semantic_objects() -> Dict[str, Any]:
        """Floor objects from the last pickup mission (Semantic Mapping Engine format)."""
        sm = getattr(runtime, "semantic_map", None)
        if sm is None:
            return {"count": 0, "objects": []}
        objs = [o.to_dict() for o in sm.objects.values()]
        return {"count": len(objs), "objects": objs}

    @app.websocket("/ws/live")
    async def ws_live(websocket: WebSocket) -> None:
        await websocket.accept()
        runtime.ws_clients.append(websocket)
        try:
            await websocket.send_json({"type": "state", "data": runtime.state_payload()})
            while True:
                await asyncio.sleep(1.0)
                await websocket.send_json({"type": "state", "data": runtime.state_payload()})
        except WebSocketDisconnect:
            if websocket in runtime.ws_clients:
                runtime.ws_clients.remove(websocket)

    if WEB_UI_DIR.exists():
        @app.get("/")
        def serve_index() -> FileResponse:
            return FileResponse(WEB_UI_DIR / "index.html")

        app.mount("/static", StaticFiles(directory=str(WEB_UI_DIR)), name="static")

    return app


async def _broadcast(runtime: DockRuntime, message: Dict[str, Any]) -> None:
    dead = []
    for ws in runtime.ws_clients:
        try:
            await ws.send_json(message)
        except Exception:
            dead.append(ws)
    for ws in dead:
        runtime.ws_clients.remove(ws)


app = create_app()
