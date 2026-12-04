"""Gazebo Sim 8 backend. Unit tests run everywhere; the mission test needs `gz` + gz python bindings
(run it with `sim_gz/docker/run.sh --test`)."""

import importlib.util
import math
import shutil
import xml.etree.ElementTree as ET

import pytest

from dock_server.perception.tof_scanner import ToFGeometry
from dock_server.sim.gz_rover_io import _interp, zones_from_scan
from dock_server.sim.pickup_world import demo_world
from sim_gz.build_world import WORLD_NAME, scenario_dict, world_sdf

HAVE_GZ = shutil.which("gz") is not None and importlib.util.find_spec("gz") is not None


def test_zone_order_matches_gpu_lidar_layout():
    # gpu_lidar: bottom row first, right to left. Zones: top row first, left to right.
    ranges = [float(i) / 10 for i in range(16)]      # 0.0 .. 1.5 m
    ranges[15] = math.inf                             # top-left ray: no return
    z = zones_from_scan(ranges, 4, 0.03, 2.0)
    assert z[0] == 0                                  # top-left
    assert z[3] == 1200                               # top-right  = lidar row 3, rightmost (index 12)
    assert z[12] == 300                               # bottom-left = lidar row 0, leftmost (index 3)
    assert z[15] == 0                                 # bottom-right = index 0 = 0.0 m < range_min


def test_geometry_matches_gazebo_floor_ranges():
    """Floor slant ranges Gazebo reported for the 4x4 head at rest (sim_gz probe, 3 mm noise)."""
    gz_rows_bottom_up = [
        [0.147, 0.141, 0.139, 0.150],
        [0.239, 0.220, 0.227, 0.236],
        [0.667, 0.643, 0.647, 0.669],
    ]
    g = ToFGeometry()
    for gz_row, zone_row in zip(gz_rows_bottom_up, (3, 2, 1)):
        model = [g.mount_height_m / math.sin(d) for _, d in g.zone_beams[zone_row * 4:zone_row * 4 + 4]]
        # gz lists right->left; zones are left->right
        for m, gzr in zip(model, reversed(gz_row)):
            assert abs(m - gzr) < 0.03 * gzr + 0.012


def test_interp_wraps_angles():
    hist = [(0.0, (0.0, 0.0, math.pi - 0.1)), (1.0, (1.0, 2.0, -math.pi + 0.1))]
    x, y, th = _interp(hist, 0.5)
    assert (x, y) == (0.5, 1.0)
    assert abs(abs(th) - math.pi) < 1e-9


def test_world_sdf_is_valid_and_complete():
    w = demo_world(0)
    sdf = world_sdf(w.objects, tuple(w.pose), (0.2, 0.2, 2.8, 2.3))
    root = ET.fromstring(sdf)
    world = root.find("world")
    assert world.get("name") == WORLD_NAME
    names = {m.get("name") for m in world.findall("model")}
    scen = scenario_dict(w.objects, tuple(w.pose), (0.2, 0.2, 2.8, 2.3))
    assert {o["name"] for o in scen["objects"]} <= names
    assert world.find("include/uri").text == "model://screw_bot"
    plugins = {p.get("name") for p in world.findall("plugin")}
    for needed in ("Physics", "UserCommands", "SceneBroadcaster", "Contact", "Sensors"):
        assert f"gz::sim::systems::{needed}" in plugins


def test_rover_model_sdf_parses():
    from pathlib import Path

    root = ET.parse(Path(__file__).resolve().parents[1] / "sim_gz/models/screw_bot/model.sdf").getroot()
    model = root.find("model")
    sensor = model.find("link[@name='tof_sensor']/sensor")
    assert sensor.get("type") == "gpu_lidar"
    assert sensor.find("lidar/scan/horizontal/samples").text == "4"
    assert float(sensor.find("update_rate").text) == 60
    assert {j.get("name") for j in model.findall("joint")} >= {"head_yaw", "left_wheel_joint", "right_wheel_joint"}


@pytest.mark.skipif(not HAVE_GZ, reason="needs Gazebo Sim 8 + python3-gz-transport13 (sim_gz/docker/run.sh --test)")
def test_gazebo_mission_end_to_end(tmp_path):
    from dock_server.mission.run_pickup import run_gz

    # 0.22 m coverage rows + gap filling: the demo patch takes ~13 min of sim time
    report, mission = run_gz(arm=True, arm_url=None, seed=0, max_time_s=1500, verbose=False, gui=False,
                             log=str(tmp_path / "gz.log"))
    picked = {g["label"]: g["picked_by"] for g in report["ground_truth"]}
    assert report["state"] == "DONE", report["events"][-10:]
    assert picked["Bolt"] == picked["Nut"] == picked["Washer"] == "drum"
    assert sum(v is not None for v in picked.values()) >= 5, picked
