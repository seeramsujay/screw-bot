# Screw-Bot: Autonomous Garage Fastener-Sweeping Rover

An ultra-low-profile (`<= 98 mm` height) autonomous garage floor-sweeping rover built around a **Thin-Client Expendable Rover + Protected Off-Board Compute Dock** architecture.

## Core Capabilities

- **Expendable Thin-Client Rover (`<= 98 mm` height, `< 7,000 INR` BOM):** Differential-drive PETG chassis, 70 mm OD rotating Halbach NdFeB magnetic pickup drum, 15 deg PTFE-lined stepped-slot 3-bin gravity sorter (`Small M3-M4`, `Medium M5-M6`, `Large M8-M12+`), differential piezoelectric bin-drop sensors, ESP32-S3-CAM, wheel encoders, and 6-axis IMU.
- **Off-Board Ceiling CCTV Localization & Occlusion DC-EKF:** Uses existing 1080p ceiling CCTV with ChArUco undistortion, planar floor homography, and tag-height parallax correction (`Z_tag = 0.095 m`). Bridges 1.5-2.5 m under-vehicle blind spots via a 4-state Ring-Buffer Delay-Compensated Extended Kalman Filter (`[x, y, theta, b_g]`).
- **Low-Latency Onboard FPV & Visual Servoing:** 512 B chunked UDP MJPEG stream (`WIFI_PS_NONE`) fed to an async OpenVINO YOLO11n/26n detector with Smith-predictor delay-compensated yaw alignment.
- **Two-Layer PWH Coverage Planning:** Separates vehicle tire footprints (`O_hard`) from sweepable undercarriage space (`O_under`) and plans longitudinal under-car boustrophedon passes.
- **Spatial Provenance Engine:** Microsecond LAN clock sync + per-bin mechanical transit-lag back-projection (`t_pickup = t_drop - dt_mech[bin_id]`) + SQLite persistence + interactive Leaflet.js floor dashboard.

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
pip install -r requirements.txt
uvicorn dock_server.api.server:app --host 0.0.0.0 --port 8000 --reload
```

Or run the test suite from the repo root:

```bash
pytest -v
```
