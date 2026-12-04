# Screw-Bot: Autonomous Garage Fastener-Sweeping Rover

An ultra-low-profile (`<= 98 mm` height) autonomous garage floor-sweeping rover built around a **Thin-Client Expendable Rover + Protected Off-Board Compute Dock** architecture.

## Core Capabilities

- **Expendable Thin-Client Rover (`<= 98 mm` height, `< 7,000 INR` BOM):** Differential-drive PETG chassis, 70 mm OD rotating Halbach NdFeB magnetic pickup drum, 15 deg PTFE-lined stepped-slot 3-bin gravity sorter (`Small M3-M4`, `Medium M5-M6`, `Large M8-M12+`), differential piezoelectric bin-drop sensors, ESP32-S3-CAM, wheel encoders, and 6-axis IMU.
- **Off-Board Ceiling CCTV Localization & Occlusion DC-EKF:** Uses existing 1080p ceiling CCTV with ChArUco undistortion, planar floor homography, and tag-height parallax correction (`Z_tag = 0.095 m`). Bridges 1.5-2.5 m under-vehicle blind spots via a 4-state Ring-Buffer Delay-Compensated Extended Kalman Filter (`[x, y, theta, b_g]`).
- **Low-Latency Onboard FPV & Visual Servoing:** 512 B chunked UDP MJPEG stream (`WIFI_PS_NONE`) fed to an async OpenVINO YOLO11n/26n detector with Smith-predictor delay-compensated yaw alignment.
- **Two-Layer PWH Coverage Planning:** Separates vehicle tire footprints (`O_hard`) from sweepable undercarriage space (`O_under`) and plans longitudinal under-car boustrophedon passes.
- **Spatial Provenance Engine:** Microsecond LAN clock sync + per-bin mechanical transit-lag back-projection (`t_pickup = t_drop - dt_mech[bin_id]`) + SQLite persistence + interactive Leaflet.js floor dashboard.

## Object Pickup (Rotating ToF + Semantic Mapping Engine + DUM-E)

The rover finds objects on the floor, records them in a [Semantic Mapping Engine](https://github.com/seeramsujay/Semantic-Mapping-Engine) map, and picks each one up with whichever tool fits:

- **Find:** a rotating multizone ToF head (VL53L5CX 4×4 @ 60 Hz, ±135° at 180°/s, front bumper, 12° down) finds anything about 12 mm and taller. The FPV camera + YOLO finds fasteners that are too small for the ToF.
- **Map:** every sighting becomes a `SemanticObject` (position, size class, label, pick status) in a `SemanticMap`, merged across sweeps, with ghost expiry and JSON/SQLite persistence.
- **Pick:** small objects get a magnetic drum pass, confirmed by the piezo bin-drop pulse. If the drum misses, the object is marked non-ferrous and handed to the **DUM-E arm** (`dum-eevee`, RGC/1 over `ws://…:8765`). Large or tall objects go straight to the arm. The arm pick is verified by a ToF re-sweep and retried up to 3 times. With no arm connected, big objects stay mapped as obstacles and are driven around.

```bash
# simulator (simulated arm); prints what was picked and how, writes the semantic map
python -m dock_server.mission.run_pickup --sim -v
python -m dock_server.mission.run_pickup --sim --no-arm

# Gazebo Sim 8 (Harmonic): same mission, physics + rendered ToF; Docker, no local Gazebo needed
sim_gz/docker/run.sh                 # add --gui to watch, --no-arm for drum only

# real rover + real DUM-E executor (start robot/server.py on the arm's Pi first)
python -m dock_server.mission.run_pickup --rover --arm ws://dume.local:8765
```

**Testing in a full garage.** `dock_server/sim/scenarios.py` builds a 6 × 4 m bay with walls, a parked sedan (tyres block the rover, the body clears it, and CCTV is blind underneath), a workbench, a tool chest, a shelf, and 20–57 objects. Every object carries the outcome a correct robot should reach, worked out from geometry. `python -m dock_server.sim.evaluate --difficulty open,full,hard --seeds 0-7 --jobs 16` scores recall, tool choice, false pick claims, map ghosts and collisions against that ground truth. Add `--backend gz` to run the same scenarios in Gazebo. Results and known gaps are in [`docs/08_pickup_test_report.md`](docs/08_pickup_test_report.md).

Gazebo details (what is physics vs. emulated, topics, native install) are in [`sim_gz/README.md`](sim_gz/README.md). The FastAPI server exposes the same flow at `POST /api/pickup/sim_run` and `GET /api/semantic/objects`. For wiring, calibration and limitations, see [`hardware/schematics/tof_head_and_arm.md`](hardware/schematics/tof_head_and_arm.md).

## Repository Layout

```text
screw-bot/
├── docs/                          # Engineering specs, BOM, math, roadmap, calibration
│   ├── 00_initial_prompt.md
│   ├── 01_concept_and_thesis.md
│   ├── 02_architecture_and_math.md
│   ├── 03_bom_and_hardware.md
│   ├── 04_implementation_plan.md
│   ├── 05_roadmap_and_gates.md
│   ├── 06_calibration_and_testing.md
│   └── 07_deep_research_design.md
├── hardware/
│   ├── cad/                       # Parametric OpenSCAD / CAD definitions & dimensions
│   └── schematics/                # Differential piezo clamp + 74HC123 + power specs
├── firmware/
│   └── esp32_rover/               # PlatformIO C++/FreeRTOS firmware for ESP32-S3-CAM
├── dock_server/                   # Python Dock PC stack (vision, DC-EKF, planning, FastAPI)
├── web_ui/                        # Leaflet.js metric floor map & provenance dashboard
└── tests/                         # Automated unit & end-to-end simulation tests
```

## Quick Start (Dock Server + Simulation)

```bash
cd dock_server
pip install -r requirements.txt   # also installs ../../Semantic-Mapping-Engine core (editable)
uvicorn dock_server.api.server:app --host 0.0.0.0 --port 8000 --reload
```

Or run the test suite from the repo root:

```bash
pytest -v
```
