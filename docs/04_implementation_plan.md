# Detailed Engineering Implementation Plan

## 1. Repository Structure
Initialize the project workspace with the following clean modular layout:

```text
garage-fastener-rover/
├── docs/
│   ├── idea.md
│   ├── architecture.md
│   ├── bom.md
│   ├── implementation_plan.md
│   ├── roadmap.md
│   └── calibration_and_testing.md
├── hardware/
│   ├── cad/                      # FreeCAD / Fusion 360 & STL files (<98 mm chassis, Halbach rotor, 15-deg chute)
│   └── schematics/               # KiCad schematic for Piezo Clamp + 74HC123 One-Shot + Power Distribution
├── firmware/
│   └── esp32_rover/
│       ├── platformio.ini        # Arduino-ESP32 / ESP-IDF configuration
│       └── src/
│           ├── main.cpp          # FreeRTOS task orchestration & 500 ms safety watchdog
│           ├── motor_odometry.cpp# Quadrature encoder ISR + differential PID controller
│           ├── imu_driver.cpp    # 100 Hz MPU6050/ICM-42688 Z-gyro & Z-accel reader
│           ├── piezo_bins.cpp    # Differential bin interrupt latching + 64-slot ACK retry queue
│           ├── udp_comms.cpp     # Telemetry TX, Cmd RX, and 5s microsecond clock sync
│           └── udp_camera.cpp    # OV2640/OV3660 512B chunked UDP MJPEG streamer (WIFI_PS_NONE)
├── dock_server/
│   ├── requirements.txt          # fastapi, uvicorn, opencv-contrib-python, pupil-apriltags, ultralytics, openvino
│   ├── config/
│   │   ├── camera_intrinsics.yaml
│   │   ├── floor_homography.yaml
│   │   └── rover_params.yaml     # Wheelbase, drum lever-arm d_drum, per-bin dt_mech
│   ├── vision/
│   │   ├── cctv_tracker.py       # Undistort, tag detection, parallax correction, empty-bay car segmentation
│   │   └── fpv_detector.py       # Async UDP MJPEG reassembler + OpenVINO YOLO11n/26n worker
│   ├── estimation/
│   │   ├── dc_ekf.py             # 4-state Ring-Buffer Delay-Compensated EKF + Mahalanobis gating
│   │   └── provenance.py         # Transit-lag back-projection + FPV cross-matching + SQLite writer
│   ├── planning/
│   │   ├── coverage_planner.py   # Two-layer PWH builder + Fields2Cover BCD + longitudinal under-car constraint
│   │   └── path_follower.py      # Pure-pursuit / Stanley controller + Smith-predictor FPV visual servoing
│   ├── api/
│   │   └── server.py             # FastAPI REST endpoints + live WebSocket telemetry & map pin broadcaster
│   └── tools/
│       ├── calibrate_cctv.py     # ChArUco intrinsic + laser-point homography calibration CLI
│       └── calibrate_lag.py      # Empirical per-bin mechanical transit delay (dt_mech) tuner
└── web_ui/
    ├── index.html                # Responsive garage floor dashboard
    ├── app.js                    # Leaflet.js non-geographical metric floor map, heatmap & clickable bin pins
    └── styles.css
```

---

## 2. Workstream 1: Mechanical CAD & Magnetic Assembly
1. **Chassis & Clearance Envelope:**
   * Design a two-piece 3D-printed PETG chassis with overall dimensions $280\text{ mm (L)} \times 240\text{ mm (W)} \times 95\text{ mm (H)}$ (leaving $3\text{ mm}$ below the $98\text{ mm}$ structural cap and $10\text{ mm}$ below the $105\text{ mm}$ under-car clearance limit).
   * Maintain $6.0\text{ mm}$ ground clearance beneath the $8.0\text{ mm}$ structural floor pan; chamfer the front lower skid lip at $30^\circ$ so the rover rides smoothly over $5\text{ mm}$ concrete expansion joints.
2. **Halbach Magnetic Drum Assembly:**
   * Print an internal stationary stator core holding 16 N42 NdFeB blocks ($18 \times 10 \times 10\text{ mm}$) arranged in a $180^\circ\text{–}200^\circ$ arc with alternating radial/tangential magnetization ($\lambda = 36\text{ mm}$). Index the upper-rear magnetic cutoff to the 1–2 o'clock position.
   * Slide a $70\text{ mm}$ OD thin-walled aluminum or 304 stainless steel tube over the stator on sealed 6802 ball bearings, driven via a spur gear by a 6V 80 RPM micro gearmotor.
   * Wrap the exterior shell in a replaceable $0.2\text{ mm}$ PTFE sleeve secured with flush seam tape, and add three $2\text{ mm}$ tall axial plastic cleats to prevent heavy M10/M12 bolts from rolling backward at the top exit lip.
   * Mount a spring-loaded UHMWPE doctor blade just past the 2 o'clock magnetic cutoff to peel oily swarf and flat washers cleanly onto the chute throat.
3. **Stepped-Slot Gravity Chute & 3 Slide-Out Bins:**
   * Angle the $140\text{ mm}$ chute at $15^\circ$ downward toward the rear and line the sliding surface with $0.5\text{ mm}$ adhesive PTFE sheet.
   * Cut two sequential stepped drop apertures: $8.0\text{ mm}$ width over **Bin 1 (M3–M4)**, $11.5\text{ mm}$ width over **Bin 2 (M5–M6)**, and full open discharge at the chute tail into **Bin 3 (M8–M12+)**.
   * Mount a $10\text{ mm}$ 3V coin vibration motor on silicone grommets underneath the chute midpoint.
   * Design all three bins as side- or rear-removable drawers so mechanics can empty sorted screws without flipping the rover upside down.

---

## 3. Workstream 2: Analog Piezo Conditioning & Power Electronics
1. **Piezo Signal-Conditioning Circuit (4 Channels: Bin 1, Bin 2, Bin 3, Chassis Reference):**
   * Support each $27\text{ mm}$ piezo disc strictly by its outer brass perimeter inside a 3D-printed ring bezel so the ceramic center flexes freely under impact.
   * Wire each disc across a $1\text{ M}\Omega$ bleed resistor (prevents DC charge buildup), followed by a $10\text{ k}\Omega$ current-limiting resistor and dual Schottky clamp (`BAT54S`) to $3.3\text{ V}$ and `GND` (clips $20\text{–}100\text{ V}$ impact transients safely).
   * Buffer through a quad rail-to-rail op-amp (`LM324` or `TLV2772`) configured as a non-inverting Schmitt trigger / comparator, feeding a dual monostable multivibrator (`74HC123`) set to $T = 0.45 R C \approx 65\text{ ms}$ to mask mechanical bounce after a single screw impact.
2. **Power Distribution:**
   * Feed the $7.4\text{ V}$ 2S LiPo through a physical master toggle switch and blade fuse into:
     * **Motor Rail ($7.4\text{ V}$ raw):** Powers the `TB6612FNG` drive motors and magnetic drum motor.
     * **Clean Logic/Camera Rail ($5.0\text{ V}$, $3\text{ A}$ UBEC):** Powers the ESP32-S3-CAM, LED ring light, and coin vibration motor (via an N-channel MOSFET GPIO switch). Local $3.3\text{ V}$ LDO feeds the IMU and piezo logic ICs.

---

## 4. Workstream 3: ESP32-S3 Firmware (`firmware/esp32_rover/`)
1. **Core 0 — Low-Latency UDP MJPEG Camera Task:**
   * Initialize `esp_camera` at `FRAMESIZE_SVGA` ($800 \times 600$, JPEG quality $18\text{–}22$).
   * Call `esp_wifi_set_ps(WIFI_PS_NONE)` immediately after Wi-Fi association to eliminate modem-sleep latency spikes.
   * Slice each JPEG frame buffer into $512\text{ B}$ UDP packets prefixed with `[Frame_ID uint16, Chunk_Idx uint8, Total_Chunks uint8]` and transmit to Dock UDP port `5008`.
2. **Core 1 — Deterministic $100\text{ Hz}$ Control & Sensor Task:**
   * Run a hardware timer / FreeRTOS `vTaskDelayUntil` loop at $10\text{ ms}$ intervals:
     * Read quadrature encoder counts and MPU6050 Z-gyro / Z-accel via $400\text{ kHz}$ I2C.
     * Execute dual wheel velocity PID loops tracking the latest `[Linear_v, Angular_w]` command; zero all PWM outputs if `millis() - last_cmd_ms > 500`.
     * Transmit the $32\text{ B}$ telemetry packet to Dock UDP port `5005`.
3. **Hardware Interrupts — Differential Piezo Latching & Clock Sync:**
   * Attach rising-edge GPIO ISRs to the 4 `74HC123` outputs. When any Bin channel (`1..3`) triggers, check whether the Chassis Reference channel triggered within $\pm 10\text{ ms}$; if clean, stamp `esp_timer_get_time()` + `clk_offset_us` and push into a 64-entry ring queue that retransmits over UDP port `5007` every $50\text{ ms}$ until acknowledged by the Dock.

---

## 5. Workstream 4: Dock PC Software Stack (`dock_server/`)
1. **`vision/cctv_tracker.py`:**
   * Captures RTSP frames in a dedicated background thread (grabbing latest frame to prevent OpenCV buffer lag).
   * Detects `DICT_4X4_50` or `tagStandard41h12` markers (`markerBorderBits = 2`, `adaptiveThreshWinSizeStep = 1`), undistorts the 4 corners, projects through $H^{-1}$, and applies radial tag-height parallax correction ($Z_{\text{tag}} = 0.095\text{ m}$).
   * At $2\text{ Hz}$, compares current warped floor against the stored empty-bay reference image using shadow-tolerant HSV/chromaticity thresholding to extract parked car footprints, separating tire contact patches ($O_{\text{hard}}$) from central chassis undercarriage polygons ($O_{\text{under}}$).
2. **`estimation/dc_ekf.py`:**
   * Maintains a $500$-entry ($5\text{ s}$ at $100\text{ Hz}$) ring buffer of states $[x, y, \theta, b_g]^T$ and covariances $\mathbf{P}$.
   * Rewinds to $t_{\text{cap}}$ upon each valid CCTV pose update, applies Mahalanobis $\chi^2$ gating, updates $\hat{\mathbf{x}}_j$, and re-propagates forward to $t_{\text{now}}$.
3. **`vision/fpv_detector.py` & `planning/path_follower.py`:**
   * Reassembles $512\text{ B}$ UDP chunks into complete JPEG frames and submits them to an OpenVINO FP16/INT8 `YOLO11n` / `YOLO26n` worker pool ($\sim 35\text{ ms}$ inference).
   * Projects detected fastener bounding-box bases onto the floor ahead of the drum and applies Smith-predictor delay compensation ($x_{f,\text{pred}} = x_f - v \tau_{\text{vis}}$) to command gentle yaw alignment.
4. **`planning/coverage_planner.py`:**
   * Builds the two-layer Polygon With Holes (`Bay_Boundary - O_hard`) and invokes `Fields2Cover v2.0` Boustrophedon Cellular Decomposition (BCD) with sweep angles locked parallel to parked vehicles beneath $O_{\text{under}}$.
5. **`api/server.py` & `web_ui/`:**
   * FastAPI backend serving a Leaflet.js non-geographical coordinate map (`L.CRS.Simple`). Displays live warped CCTV floor underlay, sweep coverage trail, planned BCD path, and color-coded fastener pins (Blue = Small M3–M4, Green = Medium M5–M6, Orange = Large M8–M12+) with popup FPV thumbnails.