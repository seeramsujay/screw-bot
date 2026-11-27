# System Architecture & Mathematical Specification

## 1. End-to-End System Topology

```text
+-----------------------------------------------------------------------------------+
|                           PROTECTED COMPUTE DOCK (Linux/Windows PC)               |
|                                                                                   |
|  [Ceiling CCTV RTSP] ---> [Undistort + Homography + Parallax] ---+                |
|  (1080p, 15-30 Hz)        (OpenCV / pupil-apriltags)             |                |
|                                                                  v                |
|  [Onboard FPV Stream] --> [Async YOLO11n/26n OpenVINO] ---> [4-State DC-EKF]      |
|  (UDP MJPEG / 5.8G UVC)   (Fastener Class + Floor Proj)    (5s Ring Buffer)       |
|                                  |                               |                |
|                                  v                               v                |
|  [Empty-Bay Ref + MOG2] -> [Two-Layer PWH Map] --------> [Fields2Cover BCD]       |
|                            (Tires vs Undercarriage)      (Path Follower 20Hz)     |
|                                                                  |                |
|  [FastAPI + SQLite DB] <--- [Transit-Lag Back-Projector] <-------+                |
|         |                    (t_pickup = t_drop - dt_mech)       |                |
|         v                                                        |                |
|  [Leaflet.js Web UI]       [5s UDP Microsecond Clock Sync] <-----+                |
+------------------------------------------------------------------|----------------+
                                                                   | Wi-Fi (UDP)
                                                                   v
+-----------------------------------------------------------------------------------+
|                        EXPENDABLE LOW-PROFILE ROVER (<= 98 mm Height)             |
|                                                                                   |
|  [ESP32-S3 / ESP32-C3 Firmware (FreeRTOS 100 Hz Loop)]                            |
|   |-- Quadrature Wheel Encoders + 6-Axis IMU (Z-Gyro) ---> 100 Hz UDP Telemetry   |
|   |-- Differential Drive Motor PID + 500 ms Watchdog <---- 20 Hz [v, omega] Cmd   |
|   |-- Top-Lip Microswitch Bumper ------------------------> Immediate Obstacle Flag|
|   |-- 3x Bin Piezo + 1x Frame Piezo (74HC123 One-Shot) --> Reliable ACK BIN_DROP  |
|   +-- ESP32-S3-CAM (OV2640/OV3660) ----------------------> Raw UDP MJPEG Stream   |
+-----------------------------------------------------------------------------------+
```

---

## 2. Off-Board Localization & Occlusion Mathematics

### 2.1 Intrinsic Undistortion & Planar Floor Homography
1. **Brown-Conrady Distortion Model:** Calibrate intrinsics $K$ and distortion vector $[k_1, k_2, p_1, p_2, k_3]$ using a planar ChArUco board. Normalized undistorted image coordinates $(x_u, y_u)$ relate to distorted coordinates $(x_d, y_d)$ at radius $r^2 = x_u^2 + y_u^2$ via:
   $$x_d = x_u \left(1 + k_1 r^2 + k_2 r^4 + k_3 r^6\right) + 2 p_1 x_u y_u + p_2 \left(r^2 + 2 x_u^2\right)$$
   $$y_d = y_u \left(1 + k_1 r^2 + k_2 r^4 + k_3 r^6\right) + p_1 \left(r^2 + 2 y_u^2\right) + 2 p_2 x_u y_u$$
2. **Sparse Corner Rectification:** Detect fiducial corners on the raw frame and rectify only the 4 tag corners via `cv2.undistortPoints` before projecting through the $3 \times 3$ floor homography $H$ (fit via `cv2.findHomography` with `cv2.RANSAC` across $8\text{–}12$ laser-measured floor markers):
   $$s \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = H \begin{bmatrix} X_w \\ Y_w \\ 1 \end{bmatrix}$$
3. **Tag-Height Parallax Correction:** Because the top fiducial sits at $Z_{\text{tag}} = 0.095\text{ m}$ above the floor slab, direct projection via $H^{-1}$ introduces an outward radial shift $\Delta r$ proportional to horizontal distance $r$ from the camera's nadir point $(X_c, Y_c)$:
   $$\Delta r = r \left(\frac{Z_{\text{tag}}}{H_{\text{cam}} - Z_{\text{tag}}}\right), \qquad X_{\text{true}} = X_c + (X_{\text{app}} - X_c)\left(1 - \frac{Z_{\text{tag}}}{H_{\text{cam}}}\right)$$
   *(At $H_{\text{cam}} = 3.5\text{ m}$, $Z_{\text{tag}} = 0.095\text{ m}$, and $r = 3.0\text{ m}$, this eliminates $83.7\text{ mm}$ of radial localization error.)*
4. **Camera Geometry Bounds:** Keep off-nadir viewing angles $\phi \le 45^\circ$ on a 1080p stream ($f_x \approx 960\text{ px}$). At $\phi = 45^\circ$, cross-range GSD is $5.16\text{ mm/px}$, along-range GSD is $7.29\text{ mm/px}$, and $0.5\text{ px}$ corner detection noise stays within $3.65\text{ mm}$.

### 2.2 Ring-Buffer Delay-Compensated Extended Kalman Filter (DC-EKF)
To bridge $1.5\text{–}2.5\text{ m}$ blind runs underneath parked cars ($6\text{–}10\text{ s}$ at $0.25\text{ m/s}$) and compensate for $100\text{–}300\text{ ms}$ RTSP network latency without position jumps, the Dock PC runs a 4-state DC-EKF at $50\text{–}100\text{ Hz}$ ($\Delta t = 10\text{–}20\text{ ms}$):
$$\mathbf{x}_k = \begin{bmatrix} x_k & y_k & \theta_k & b_{g,k} \end{bmatrix}^T$$

* **Discrete Process Model $f(\mathbf{x}_{k-1}, \mathbf{u}_k)$:** Using encoder mean displacement $\Delta s_k = (\Delta s_{L,k} + \Delta s_{R,k})/2$ and IMU Z-axis angular rate $\omega_{z,k}$:
  $$\begin{bmatrix} x_{k|k-1} \\ y_{k|k-1} \\ \theta_{k|k-1} \\ b_{g,k|k-1} \end{bmatrix} = \begin{bmatrix} x_{k-1} + \Delta s_k \cos\left(\theta_{k-1} + \frac{(\omega_{z,k} - b_{g,k-1})\Delta t}{2}\right) \\ y_{k-1} + \Delta s_k \sin\left(\theta_{k-1} + \frac{(\omega_{z,k} - b_{g,k-1})\Delta t}{2}\right) \\ \theta_{k-1} + (\omega_{z,k} - b_{g,k-1})\Delta t \\ b_{g,k-1} \end{bmatrix}$$
  $$\mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1} \mathbf{F}_k^T + \mathbf{Q}_k$$
  where longitudinal noise variance $\sigma_s^2$ scales with $|\Delta s_k|$ and gyro bias $b_g$ updates freeze during under-vehicle occlusion.
* **Delayed Ring-Buffer Update & Outlier Gating:**
  1. Store $(t_i, \hat{\mathbf{x}}_i, \mathbf{P}_i, \mathbf{u}_i)$ in a $5\text{ s}$ circular buffer.
  2. When a CCTV detection arrives with capture timestamp $t_{\text{cap}}$, retrieve buffer index $j$ closest to $t_{\text{cap}}$.
  3. Compute innovation $\mathbf{y}_j = \mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_{j|j-1}$ and innovation covariance $\mathbf{S}_j = \mathbf{H}\mathbf{P}_{j|j-1}\mathbf{H}^T + \mathbf{R}_k$.
  4. Apply Mahalanobis $\chi^2$ gating ($99\%$ confidence): reject updates where $d^2 = \mathbf{y}_j^T \mathbf{S}_j^{-1} \mathbf{y}_j > 11.345$ (3-DoF) or $> 9.210$ (2-DoF), or where tag area deviates by $> \pm 25\%$ (partial bumper clipping).
  5. Apply Kalman update at index $j$ and re-integrate buffered inputs $\mathbf{u}_{j+1 \dots k}$ up to $t_{\text{now}}$. Inflate $\mathbf{R}_{\text{reacq}}$ by $3\times$ over the first 3 frames after exiting car shadows to ensure smooth steering convergence.

---

## 3. Magnetic Pickup & Sorting Physics

### 3.1 Halbach Array Magnetic Drum
* **Geometry:** $70\text{ mm}$ outer-diameter rotating shell ($0.8\text{–}1.0\text{ mm}$ 304 stainless steel or aluminum) wrapped in a replaceable $0.2\text{ mm}$ PTFE wear sleeve, enclosing a stationary $180^\circ\text{–}200^\circ$ N42 NdFeB stator ($B_r = 1.30\text{ T}$, magnet height $h_m = 10\text{ mm}$) arranged in a 4-segment-per-wavelength ($M = 4$) Halbach array with wavelength $\lambda = 36\text{ mm}$ ($18\text{ mm}$ pole pitch, wavenumber $k = 2\pi / \lambda$).
* **Flux & Force Equations:**
  $$B_{\text{surf}} = B_r \left(1 - e^{-k h_m}\right) \frac{\sin(\pi / M)}{\pi / M}, \qquad B(z) = B_{\text{surf}} \, e^{-k z}, \qquad F_{\text{max}} = \frac{B^2 A}{2\mu_0}$$
  At nominal floor clearance $z = 8\text{ mm}$ ($6\text{ mm}$ ground gap + $1\text{ mm}$ shell + $1\text{ mm}$ clearance), $\lambda = 36\text{ mm}$ yields $B(8\text{ mm}) \approx 239.1\text{ mT}$ and field gradient $41.7\text{ T/m}$ ($309.4 \times g$ idealized lift margin), reliably lifting M3 screws ($0.48\text{ g}$) through M12$\times$100 hex bolts ($88.0\text{ g}$).

### 3.2 Vertical Envelope Stack-Up ($\le 98\text{ mm}$ Total)
* **Floor Pan:** $6.0\text{ mm}$ ground clearance + $8.0\text{ mm}$ structural floor pan = $14.0\text{ mm}$ datum.
* **Magnetic Drum:** $70.0\text{ mm}$ OD spans $6.0\text{ mm}$ to $76.0\text{ mm}$ above floor.
* **Stepped-Slot Chute:** $140\text{ mm}$ length angled at $15^\circ$ (vertical drop $140 \tan(15^\circ) = 37.5\text{ mm}$), lined with $0.5\text{ mm}$ PTFE film ($\mu \approx 0.04\text{–}0.05$, critical slide angle $\approx 2.9^\circ$).
  * **Bin 1 (Small, M3–M4):** $8.0\text{ mm}$ pass-through slot; $54.0\text{ mm}$ vertical bin depth.
  * **Bin 2 (Medium, M5–M6):** $11.5\text{ mm}$ pass-through slot; $\sim 40.0\text{ mm}$ vertical bin depth.
  * **Bin 3 (Large, M8–M12+):** End discharge ($> 11.5\text{ mm}$); $26.5\text{ mm}$ vertical bin depth.
* **Upper Electronics Bay:** $76.0\text{ mm}$ to $98.0\text{ mm}$ rear deck houses battery pack, ESP32/piezo PCBs, and top fiducial plate.

---

## 4. Network Protocols, Clock Sync & Provenance Schema

### 4.1 UDP Binary Telemetry & Control Packets
* **Rover $\rightarrow$ Dock Telemetry (`UDP Port 5005`, $100\text{ Hz}$, $32\text{ bytes}$):**
  `[Header 0xAA55 (2B)] [Seq uint32 (4B)] [Rover_Timestamp_us uint64 (8B)] [Enc_L_ticks int32 (4B)] [Enc_R_ticks int32 (4B)] [Gyro_Z_rads float32 (4B)] [Accel_Z_ms2 float32 (4B)] [Flags uint8 (1B)] [CRC8 (1B)]`
  *(Flags bit 0 = Top Bumper Microswitch triggered; bit 1 = Drum stall/overcurrent.)*
* **Dock $\rightarrow$ Rover Velocity Command (`UDP Port 5006`, $20\text{ Hz}$, $16\text{ bytes}$):**
  `[Header 0x55AA (2B)] [Seq uint32 (4B)] [Linear_v_ms float32 (4B)] [Angular_w_rads float32 (4B)] [Drum_PWM uint8 (1B)] [CRC8 (1B)]`
  *(Rover enforces a strict $500\text{ ms}$ dead-man watchdog: if no valid command arrives within $500\text{ ms}$, drive motors brake to zero.)*
* **Rover $\rightarrow$ Dock Bin-Drop Event (`UDP Port 5007`, Event-Driven + ACK Retry, $20\text{ bytes}$):**
  `[Header 0xCC33 (2B)] [Event_ID uint32 (4B)] [Drop_Timestamp_us uint64 (8B)] [Bin_ID uint8 (1B)] [Peak_Piezo_mV uint16 (2B)] [Frame_Noise_mV uint16 (2B)] [CRC8 (1B)]`
  *(Buffered in a 64-entry SRAM ring queue on the ESP32 until Dock returns `[0x33CC, Event_ID]` ACK.)*

### 4.2 Microsecond LAN Clock Synchronization
Every $5\text{ s}$, the Dock sends 5 rapid ping-pong probes ($t_1$ Dock send, $t_2$ ESP receive, $t_3$ ESP reply, $t_4$ Dock receive). Selecting the minimum round-trip-time exchange yields clock offset within $1\text{–}2\text{ ms}$:
$$\Delta_{\text{clk}} = \frac{(t_2 - t_1) + (t_3 - t_4)}{2}$$

### 4.3 Mechanical Transit-Lag Back-Projection
When `BIN_DROP` arrives with synchronized drop timestamp $t_{\text{drop}}$:
1. Subtract calibrated per-bin chute transit delay ($\Delta t_{\text{mech}} \approx 0.6\text{–}1.0\text{ s}$):
   $$t_{\text{pickup}} = t_{\text{drop}} - \Delta t_{\text{mech}}[\text{Bin\_ID}]$$
2. Interpolate historical DC-EKF pose $(x_p, y_p, \theta_p, \sigma_{xy})$ at $t_{\text{pickup}}$.
3. Project forward by the front drum lever-arm offset $d_{\text{drum}}$:
   $$X_{\text{fastener}} = x_p + d_{\text{drum}} \cos\theta_p, \qquad Y_{\text{fastener}} = y_p + d_{\text{drum}} \sin\theta_p$$
4. Query the FPV YOLO detection buffer within $\pm 75\text{ mm}$ and $\pm 0.4\text{ s}$ of $(X_{\text{fastener}}, Y_{\text{fastener}}, t_{\text{pickup}})$ to bind `Visual_Class` and snapshot crop.

### 4.4 SQLite Provenance Database Schema
```sql
CREATE TABLE fastener_events (
    fastener_id TEXT PRIMARY KEY,          -- Format: F-YYYYMMDD-NNNN
    session_id TEXT NOT NULL,              -- Sweep run identifier
    size_bin TEXT NOT NULL,                -- 'Small_M3_M4' | 'Medium_M5_M6' | 'Large_M8_Plus'
    visual_class TEXT NOT NULL,            -- 'Bolt' | 'Screw' | 'Nut' | 'Washer' | 'Unclassified_Ferrous'
    pickup_x_m REAL NOT NULL,              -- Garage world X coordinate (meters)
    pickup_y_m REAL NOT NULL,              -- Garage world Y coordinate (meters)
    rover_theta_rad REAL NOT NULL,         -- Rover heading at pickup (radians)
    sigma_xy_m REAL NOT NULL,              -- EKF 1-sigma position uncertainty (meters)
    zone_label TEXT NOT NULL,              -- e.g., 'Bay_1_Under_Front_Axle', 'Bay_2_Open_Floor'
    pickup_timestamp_utc TEXT NOT NULL,    -- ISO-8601 UTC timestamp (t_pickup)
    snapshot_path TEXT                     -- Relative path to cropped FPV verification frame
);
```