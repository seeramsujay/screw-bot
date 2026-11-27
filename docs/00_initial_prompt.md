Nothing on the market or in maker literature combines all four pillars of your concept—an expendable low-profile rover, off-board ceiling CCTV localization, onboard size-sorting, and a pickup-to-bin spatial provenance map—into a single system. Even though the garage premise is intentionally playful, the underlying architecture (**thin-client expendable hardware + external infrastructure perception + spatial provenance logging**) is genuinely novel, completely feasible for under ₹5,000–₹7,000, and directly transferable to industrial Foreign Object Debris (FOD) cleanup and factory floor fastener reclamation.

### 1. Prior Art & Feasibility Check

* **Autonomous Commercial Sweepers (PUDU MT1, Trombia Free, Advance Protec):** Built for warehouses and roads, weighing 65–395 kg and standing 490–1,200 mm tall. They rely on expensive onboard LiDAR/VSLAM, cannot fit under a car's 130–180 mm ground clearance, and dump debris into a single unsorted hopper.
* **Magnetic Workshop Sweepers (SARV, Permanent Magnets Ltd, Vibromag):** Passive push-trolleys or tow-bars (₹2,700–₹15,000) that pick up ferrous nails and screws, but have zero autonomy, zero sorting, and zero location tracking.
* **Under-Vehicle Inspection Robots (SecuZoan ZA-UVBOT-I, SuperDroid Gopher):** Low-profile (~115 mm tall) tracked or wheeled rovers with live FPV/line-scan cameras built for security checks, with no pickup or sorting hardware.
* **Overhead CCTV Homography Localization:** Research platforms (such as GroundGazer and fixed-surveillance indoor AMR trackers) prove that a single ceiling-mounted camera calibrated via planar homography (`warpPerspective`) can track a mobile robot's $(x, y, \theta)$ pose to centimetre accuracy without onboard SLAM.

**Verdict:** Your "hammer-proof" thin-client split is the strongest part of the design. Keeping all compute inside a protected Dock means the rover itself is just motors, a battery, a camera link, and a microcontroller—cheap enough to rebuild in an afternoon if crushed.

---

### 2. High-Leverage Engineering Adjustments

Before locking the design, four practical adjustments will save weeks of debugging:

1. **Solve the Under-Car CCTV Blind Spot with Entry/Exit Dead-Reckoning:**
Ceiling CCTV tracks the rover cleanly across open bays using an ArUco/AprilTag on its top deck, **until the rover drives underneath a parked car**. Under the chassis, overhead vision is occluded.
* *Fix:* Fuse ceiling CCTV with cheap wheel encoders + a single-axis yaw gyro (MPU6050) on the rover. The Dock records the exact $(x_0, y_0, \theta_0)$ entry vector at the car's shadow edge, propagates pose via odometry across the ~1.8 m car width, and snaps back to absolute CCTV coordinates as soon as the rover exits.


2. **Replace the Raw OV7670 with an OV2640 (ESP32-CAM) or 5.8 GHz AIO FPV:**
A raw **OV7670** outputs uncompressed parallel pixels with no hardware JPEG engine; pushing its frames over Wi-Fi on an ESP32 saturates CPU and GPIO pins.
* *Option A (Digital Wi-Fi, ~₹700):* Use an **ESP32-CAM (OV2640)** or **ESP32-S3-CAM** dedicated strictly to hardware-compressed MJPEG/UDP streaming, while a separate cheap ESP32-C3 handles drive motors and servos.
* *Option B (Drone-Style Zero-Latency Analog FPV, ~₹1,100):* Mount a micro 5.8 GHz AIO camera+VTX (used in Tiny Whoop drones, powered directly off 5V with zero connection to the ESP32) and plug a 5.8 GHz USB OTG UVC receiver into the Dock PC. You get zero-latency frames in OpenCV with zero Wi-Fi interference.


3. **Use a Magnetic Drum + Stepped-Slot Gravity Sorter (Not a Robotic Arm):**
Articulated grippers are too tall, slow, and fragile for an under-car bot.
* *Fix:* Build a **rotating magnetic pickup drum** (3D-printed cylinder with embedded neodymium magnets wrapped in a smooth replaceable PET/Kapton sleeve so iron dust wipes off). As the drum rotates upward, a non-magnetic wiper peels screws onto a **slanted, diverging-gap rail** (passive mechanical sieve). Small M3/M4 fasteners drop through the narrow first gap into Bin 1, M5/M6 drop into Bin 2, and M8/M10 bolts roll into Bin 3. Put a ₹20 **IR break-beam sensor** across each bin mouth—the exact millisecond a screw drops into Bin 2, the rover transmits a trigger packet so the Dock logs Bin #2 against the current $(x, y)$ map coordinate.


4. **Add Undercarriage LEDs & Lens Protection:**
Car underbodies are dark and greasy. Ring the downward-angled FPV camera with warm white LEDs for consistent contrast, and recess the lens behind a cheap, replaceable glass microscope slide.

---

### 3. Structured System Concept

* **Subsystem 1 — Expendable Low-Profile Rover (<105 mm Height):**
Differential-drive chassis with high-traction rubber wheels, ESP32/ESP32-S3 motion controller, wheel encoders + IMU, magnetic pickup drum, passive 3-bin stepped size sorter, IR bin-drop sensors, and an onboard FPV transmitter.
* **Subsystem 2 — Protected Compute Dock:**
A stationary Linux/Windows host PC (or mini-PC/laptop behind a workbench) running the vision, localization, path-planning, and telemetry stack, paired with a simple physical docking bay for charging and manual bin emptying.
* **Subsystem 3 — Dual-Vision Perception Pipeline:**
* *Macro Vision (Ceiling CCTV):* Streams RTSP video to the Dock, performs homography perspective warp into a 2D metric floor map, detects static obstacles (car tires, jack stands, tool carts), and tracks the rover's top-mounted fiducial marker.
* *Micro Vision (Onboard FPV):* Looks directly ahead of the magnetic drum to spot shiny metallic clusters, guide micro-alignment toward screws, and visually distinguish non-ferrous items (plastic clips, brass washers) or verify fastener geometry before bin drop.


* **Subsystem 4 — Spatial Provenance Engine & UI:**
Maintains a live 2D occupancy and coverage heatmap of the garage. Every IR bin-drop event creates a database record: `Fastener_ID | Size_Bin (Small/Med/Large) | Visual_Class | Pickup_Pose (x, y) | Zone_Label (e.g., "Bay 1 - Under Front Axle") | Timestamp`. Clicking any bin in the Dock UI highlights pins on the floor map showing exactly where each screw was recovered.

---

### 4. Deep Research Prompt

Copy and run the prompt below in Deep Research to gather the exact algorithms, mechanical geometries, and calibration math before generating your build documents:

> **Deep Research Prompt:**
> I am designing a low-cost, proof-of-concept autonomous floor-sweeping and fastener-sorting robot for an automotive repair garage, built around a "thin-client expendable rover + off-board compute dock" architecture. Conduct a comprehensive technical investigation covering the following five areas:
> 1. **Off-Board Overhead CCTV Localization & Occlusion Handling:**
> * Best practices and mathematical formulations for calibrating an angled ceiling-mounted CCTV camera to a 2D planar garage floor map using OpenCV planar homography (`findHomography` / `warpPerspective`) and lens distortion correction.
> * Fiducial marker selection (AprilTag vs. ArUco vs. colored LED/active markers) optimized for low-resolution, noisy ceiling CCTV feeds from 3–4 meters height.
> * State-estimation fusion (Extended Kalman Filter / Complementary Filter) to bridge **under-vehicle visual occlusion**: handing off from ceiling CCTV $(x, y, \theta)$ at a car's shadow boundary to onboard wheel-encoder + 6-axis IMU dead reckoning while the rover sweeps underneath a vehicle (1.5–2.5 m travel), and re-acquiring global pose upon exit.
> 
> 
> 2. **Ultra-Low-Profile (<105 mm) Ferrous Pickup & Passive Size-Sorting Mechanisms:**
> * Mechanical designs for compact rotating neodymium magnetic drums or magnetic conveyor belts capable of lifting M3–M12 steel bolts, nuts, and washers off concrete floors without jamming on fine iron swarf.
> * Passive mechanical size-sorting mechanisms suitable for a small mobile chassis (e.g., diverging-rail gravity sorters, stepped slotted chutes, or rotary trommel screens) to separate collected fasteners into 3 discrete size bins (Small M3–M4, Medium M5–M6, Large M8+) without complex multi-axis actuators.
> * Low-cost bin-entry detection (IR break-beam vs. inductive proximity vs. piezo impact sensors) to trigger exact spatial provenance logging upon sorting.
> 
> 
> 3. **Low-Latency Off-Board FPV Vision & Fastener Detection:**
> * Comparison of ultra-cheap wireless video streaming pipelines from a microcontroller-class rover to a Linux/Windows host PC: ESP32-CAM / ESP32-S3-CAM (OV2640/OV3660 MJPEG over UDP/RTSP) vs. 5.8 GHz analog AIO FPV micro-camera + USB UVC receiver.
> * Lightweight computer vision / edge-ML models (e.g., YOLOv8n/v11n, classical metallic specular/edge segmentation, or contour geometry) running on the Dock PC to detect small screws/nuts on oil-stained concrete from a low-angle onboard FPV camera and guide local visual servoing.
> 
> 
> 4. **Coverage Path Planning Under Dynamic Garage Obstacles:**
> * Boustrophedon / cellular decomposition coverage path planning algorithms driven from an overhead camera occupancy grid, specifically handling vehicles as "passable-underneath" zones (where tires are hard obstacles, chassis center is sweepable) vs. solid obstacles (toolboxes, lifts).
> 
> 
> 5. **Spatial Provenance Logging & System Architecture:**
> * Clean software architecture (Python/FastAPI/OpenCV on the Dock + lightweight MicroPython/C++ UDP/WebSocket control loop on ESP32) that links real-time rover pose $(x, y)$ with bin-drop events to render an interactive floor map showing where each sorted fastener originated.
> 
> 
> 
> 
> Provide concrete equations, mechanical design trade-offs, failure-mode mitigations (grease, uneven concrete expansion joints, lighting changes under cars), and recommended open-source libraries.

---

### 5. Phased Execution Roadmap

| Phase | Milestone | Key Deliverables & Validation Criteria |
| --- | --- | --- |
| **1. Bench Mechanism** | Magnetic Pickup & 3-Bin Sorter Prototype | 3D-print the magnetic drum + diverging-slot gravity rail; validate >90% pickup and accurate sorting across mixed M3, M6, and M10 bolts/nuts on concrete, wired to IR break-beam triggers. |
| **2. Off-Board Vision** | Ceiling CCTV Homography & Occlusion EKF | Calibrate a ceiling camera over a test floor; track an ArUco-tagged dummy cart to <3 cm error and verify <8 cm drift during a simulated 2 m "under-car" visual blackout using wheel encoders + IMU. |
| **3. Thin-Client Rover** | Low-Profile Chassis (<105 mm) & Comms | Assemble the differential-drive chassis with ESP32 motion control and FPV video link; achieve <80 ms control-loop latency from the Dock PC and verify physical clearance under a sedan. |
| **4. Dock App & Map** | Coverage Planner & Spatial Provenance UI | Build the Linux/Windows Dock app integrating RTSP CCTV ingest, FPV fastener detection, boustrophedon coverage routing around tire obstacles, and interactive map pins per sorted bin. |
| **5. Garage Stress Test** | End-to-End Proof-of-Concept Demo | Scatter 30 mixed fasteners across open bays and underneath a parked car; run autonomous sweep, verify sorting accuracy, and confirm every pin on the Dock map matches its actual pickup spot. |
