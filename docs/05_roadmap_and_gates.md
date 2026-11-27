# Phased Execution Roadmap & Validation Gates

## Overview
This roadmap sequences development to de-risk the hardest physical and mathematical bottlenecks first—proving mechanical fastener pickup/sorting and off-board CCTV occlusion tracking on the bench before assembling the full mobile system.

---

## Phase 1: Mechanical Pickup & 3-Bin Sorter Bench Prototype
**Objective:** Validate reliable ferrous lifting, oily swarf shedding, passive size sorting, and vibration-immune bin-drop counting without mobile chassis variables.

* **Key Tasks:**
  1. 3D-print the $70\text{ mm}$ OD drum shell, internal $36\text{ mm}$-wavelength N42 Halbach stator core, and $15^\circ$ stepped-slot chute.
  2. Apply the $0.2\text{ mm}$ outer drum PTFE sleeve, $0.5\text{ mm}$ chute PTFE liner, UHMWPE doctor blade, and $3\text{ V}$ coin vibrator.
  3. Wire the 4-channel differential piezo conditioning circuit (`BAT54S` + `LM324` + `74HC123`) to an ESP32 test bench.
* **Validation Gate (Exit Criteria):**
  * **Pickup Rate:** $\ge 90\%$ recovery across 30 mixed fasteners (M3, M4, M6, M8, M10, M12 bolts, nuts, and flat washers) scattered on textured concrete at $0.25\text{ m/s}$ pass speed.
  * **Sorting Accuracy:** $\ge 90\%$ placement into the correct discrete bin (`Small`, `Medium`, `Large`) with zero chute jams when lightly coated in motor oil.
  * **Sensor Rejection:** $0$ false bin triggers while striking the test rig frame with a rubber mallet and running the chute vibrator.

---

## Phase 2: Off-Board Ceiling CCTV Localization & Occlusion DC-EKF
**Objective:** Achieve sub-$3\text{ cm}$ global localization in open bays and sub-$8\text{ cm}$ drift across simulated under-car visual blackouts.

* **Key Tasks:**
  1. Mount the 1080p ceiling CCTV camera at $3.0\text{–}4.0\text{ m}$ height and run `calibrate_cctv.py` (ChArUco intrinsics + 10-point floor homography + $Z_{\text{tag}} = 0.095\text{ m}$ parallax calibration).
  2. Build a wheeled test sled carrying the ESP32-S3, quadrature encoders, MPU6050 IMU, and top fiducial tag (`DICT_4X4_50` or `tagStandard41h12`).
  3. Implement the $100\text{ Hz}$ UDP telemetry stream, $5\text{ s}$ microsecond clock sync, and $5\text{ s}$ ring-buffer DC-EKF on the Dock PC.
* **Validation Gate (Exit Criteria):**
  * **Open-Floor Accuracy:** Mean localization error $\le 25\text{ mm}$ across the entire camera field of view ($\phi \le 45^\circ$).
  * **Occlusion Drift:** Cover the ceiling camera lens (or drive under an opaque table) for $2.5\text{ m}$ of travel ($10\text{ s}$ at $0.25\text{ m/s}$); verify dead-reckoning drift stays $\le 80\text{ mm}$ and re-acquisition upon exit produces zero steering jerks.

---

## Phase 3: Thin-Client Rover Chassis ($\le 98\text{ mm}$) & Low-Latency FPV
**Objective:** Integrate the drivetrain, magnetic drum, sorter, and onboard downward FPV stream inside the sub-$105\text{ mm}$ under-car height envelope.

* **Key Tasks:**
  1. Assemble the complete PETG chassis, integrating the front magnetic drum, $15^\circ$ chute, 3 slide-out bins, dual drive motors, battery pack, and top contact microswitch bumper.
  2. Mount the downward-angled ESP32-S3-CAM behind a replaceable glass microscope slide with a cross-polarized or low-angle dark-field LED ring.
  3. Tune the $512\text{ B}$ raw UDP MJPEG streamer (`WIFI_PS_NONE`) and verify the $500\text{ ms}$ motor dead-man watchdog.
* **Validation Gate (Exit Criteria):**
  * **Physical Clearance:** Total assembled height measures $\le 98\text{ mm}$ and passes cleanly beneath a parked passenger sedan without bumper contact.
  * **Stream Latency:** End-to-end FPV frame latency at the Dock PC measures $\le 110\text{ ms}$ at $800 \times 600$ resolution with stable $100\text{ Hz}$ telemetry.

---

## Phase 4: Dock PC Intelligence, Coverage Planner & Provenance UI
**Objective:** Complete the autonomous coverage planner, FPV fastener classifier, transit-lag back-projector, and interactive Leaflet.js map.

* **Key Tasks:**
  1. Fine-tune `YOLO11n` / `YOLO26n` on 300+ rover-perspective images of oily screws/nuts/washers on concrete and export to OpenVINO FP16/INT8.
  2. Implement the two-layer Polygon With Holes extractor (tire exclusion holes vs. longitudinal under-car sweep zones) and integrate `Fields2Cover v2.0` BCD routing.
  3. Run `calibrate_lag.py` to measure per-bin mechanical transit delay $\Delta t_{\text{mech}}$ and wire the SQLite provenance logger to the FastAPI + Leaflet.js frontend.
* **Validation Gate (Exit Criteria):**
  * **Inference Speed:** Dock PC sustains $\ge 20\text{ FPS}$ OpenVINO inference ($\le 40\text{ ms}$ latency) alongside $100\text{ Hz}$ DC-EKF updates.
  * **Dynamic Re-Routing:** Triggering the top-lip contact bumper under a mock vehicle dynamically inserts a $250 \times 250\text{ mm}$ exclusion hole and re-plans smoothly.

---

## Phase 5: End-to-End Garage Proof-of-Concept Stress Test
**Objective:** Demonstrate complete autonomous sweeping, size sorting, and spatial provenance mapping in a realistic garage bay.

* **Key Tasks:**
  1. Park a test vehicle in the calibrated CCTV bay and scatter 30 mixed fasteners (known ground-truth coordinates) across open floor bays and underneath the vehicle chassis.
  2. Execute a full autonomous coverage mission from Dock launch to completion.
* **Validation Gate (Exit Criteria):**
  * **Overall Recovery:** $\ge 85\%$ of scattered fasteners collected and sorted into the correct bins.
  * **Spatial Provenance Accuracy:** $\ge 90\%$ of logged map pins fall within $100\text{ mm}$ of their true ground-truth drop locations, with accurate zone labels (`Under_Vehicle` vs. `Open_Bay`).

---

## Risk Register & Mitigations

| Risk / Failure Mode | Impact | Likelihood | Engineering Mitigation |
| :--- | :--- | :---: | :--- |
| **Oily iron swarf jams rotating drum** | High | Medium | $0.2\text{ mm}$ PTFE outer wear sleeve + 2 o'clock stator cutoff + spring-loaded UHMWPE doctor blade. |
| **Specular glare from oil pools blinds FPV** | Medium | High | Cross-polarized film over LED ring & lens + short $\le 6\text{ ms}$ fixed shutter exposure. |
| **Partial tag clipping at car shadow edge** | High | Medium | Reject CCTV detections whose bounding area deviates $> \pm 25\%$ or touches car mask corners. |
| **Low exhaust pipe ($< 105\text{ mm}$) traps rover** | High | Low | Top-lip microswitch contact bumper halts forward motion, backs up $150\text{ mm}$, and punches a $250 \times 250\text{ mm}$ PWH obstacle hole. |
| **2.4 GHz Wi-Fi saturation in busy shop** | Medium | Medium | Modular camera bay allows drop-in swap to $5.8\text{ GHz}$ AIO VTX + ROTG02 diversity USB UVC receiver. |