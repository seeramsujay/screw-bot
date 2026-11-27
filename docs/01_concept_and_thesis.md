# Project Concept: Thin-Client Autonomous Garage Fastener-Sweeping Rover

## 1. Executive Summary & Core Philosophy
This project is an engineering proof-of-concept for an autonomous, ultra-low-profile floor-sweeping robot designed for automotive repair garages. Rather than treating the mobile robot as an expensive, self-contained computer on wheels, the architecture enforces a strict **Thin-Client Expendable Rover + Protected Off-Board Compute Dock** split.

In an active mechanic shop, a floor-level robot faces constant physical hazards—dropped wrenches, rolling floor jacks, oil spills, and vehicle tires. By stripping all heavy perception, localization, path-planning, and machine-learning compute off the mobile platform and moving it onto a stationary, protected Dock PC, the rover itself becomes an inexpensive, easily replaceable peripheral (under $\approx 7,000\text{ INR}$ in parts) while unlocking sophisticated spatial intelligence.

## 2. The Four Architectural Pillars
1. **Expendable Ultra-Low-Profile Rover ($\le 98\text{ mm}$ Total Height):**
   Built to fit comfortably beneath standard passenger sedan rocker panels ($130\text{–}180\text{ mm}$ ground clearance) with a $7\text{ mm}$ safety margin below a $105\text{ mm}$ envelope ceiling. The rover carries only wheel motors, wheel encoders, a 6-axis IMU, a budget microcontroller (ESP32 / ESP32-S3), an onboard FPV camera, a magnetic pickup drum, and a passive mechanical sorter.
2. **Infrastructure-Driven Off-Board Localization (Zero Onboard SLAM):**
   Instead of expensive onboard LiDAR or Visual SLAM, the system taps into existing overhead 1080p ceiling CCTV cameras ($3\text{–}4\text{ m}$ height). The Dock PC performs lens undistortion, planar floor homography, and tag-height parallax correction to track the rover globally. When the rover drives underneath a parked car and loses line-of-sight with the ceiling camera, an Extended Kalman Filter (DC-EKF) seamlessly bridges the $1.5\text{–}2.5\text{ m}$ blind zone using onboard wheel encoders and gyroscope data.
3. **Continuous Ferrous Recovery & Passive Size Sorting:**
   A front-mounted rotating non-magnetic drum housing a stationary Halbach neodymium magnet array lifts dropped M3–M12 bolts, nuts, and washers off rough concrete, sheds oily iron dust past a scraper blade, and feeds them down a $15^\circ$ PTFE-lined stepped-slot gravity chute into three discrete size bins (**Small: M3–M4**, **Medium: M5–M6**, **Large: M8–M12+**) without multi-axis robotic arms.
4. **Spatial Provenance Mapping ("Where Did This Screw Come From?"):**
   The defining capability of the system is **pickup-to-bin spatial provenance**. Differential piezoelectric impact sensors detect the exact millisecond a fastener drops into a specific size bin. The Dock PC synchronizes clocks to within $1\text{–}2\text{ ms}$, back-projects the event across the mechanical chute transit delay ($\Delta t_{\text{mech}} \approx 0.6\text{–}1.0\text{ s}$), cross-matches the item with onboard FPV camera detections, and plots an interactive pin on a 2D garage floor map showing the exact bay and vehicle sub-zone (e.g., *"Bay 1 — Under Front Axle"*) where every recovered screw originated.

## 3. Dual-Vision Perception Strategy
* **Macro Vision (Ceiling CCTV):** Provides wide-area bay geometry, tracks the rover's top-mounted fiducial tag, segments parked vehicles into **hard exclusion zones** (tires, jack stands, lift posts) versus **sweepable undercarriage space** (chassis belly between axles), and triggers safety pauses when mechanics walk across the floor.
* **Micro Vision (Onboard Downward FPV):** Mounted behind a replaceable glass shield with cross-polarized or low-angle dark-field LED illumination to cut through oil-slick glare. Streams low-latency video to the Dock PC to classify fasteners (`Bolt`, `Screw`, `Nut`, `Washer`) and apply subtle visual-servoing yaw corrections so the magnetic drum centers over hardware clusters.

## 4. Beyond the Garage: Real-World Transferability
While framed around a playful garage fastener-recovery scenario, this architecture validates a highly practical industrial pattern:
* **Aerospace & Automotive Assembly FOD (Foreign Object Debris):** Autonomous sweeping under aircraft wings, fuselages, and assembly line conveyors where stray rivets and fasteners pose catastrophic safety risks.
* **CNC Machine Shops & Metal Fabrication:** Continuous swarf and dropped hardware reclamation beneath heavy machinery where human sweeping is ergonomic risk and expensive robots risk crushing.
* **Warehouse & Logistics Fleet Scaling:** One stationary edge server can orchestrate multiple ultra-cheap, dumb sweeper nodes simultaneously using existing ceiling security cameras.