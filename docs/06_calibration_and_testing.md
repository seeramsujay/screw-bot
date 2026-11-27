# Calibration & Garage Stress-Test Protocol

## 1. Ceiling CCTV Intrinsic & Floor Homography Calibration
Perform this procedure once whenever the ceiling CCTV camera is installed or moved.

### Step 1.1: Intrinsic Distortion Calibration (`calibrate_cctv.py --mode intrinsics`)
1. Print a rigid $7 \times 5$ ChArUco calibration board ($40\text{ mm}$ square size, $28\text{ mm}$ marker size, `DICT_4X4_50`).
2. Hold the board at $20\text{–}30$ diverse positions and tilts across the ceiling camera's entire field of view, ensuring corners near the outer edges of the 1080p frame are captured.
3. Run `cv2.calibrateCamera` to save camera matrix $K$ and distortion coefficients $[k_1, k_2, p_1, p_2, k_3]$ into `config/camera_intrinsics.yaml`.
4. **Acceptance Check:** Mean reprojection RMS error must be $< 0.6\text{ pixels}$.

### Step 1.2: Planar Floor Homography & Parallax Setup (`calibrate_cctv.py --mode homography`)
1. Define a right-handed metric floor coordinate frame $(X_w, Y_w)$ in meters with origin $(0,0)$ at the front-left corner of the service bay.
2. Place $10\text{–}12$ high-contrast matte floor markers across the bay (covering corners, center, and vehicle parking spots) and measure their exact $(X_w, Y_w)$ coordinates using a laser distance meter or crossed tape grid ($\pm 2\text{ mm}$ precision).
3. Undistort the clicked pixel centroids via `cv2.undistortPoints` and compute $H$ using `cv2.findHomography(..., cv2.RANSAC, 2.0)`.
4. Measure the vertical height $H_{\text{cam}}$ from the floor slab to the camera lens optical center and record the camera's nadir floor projection $(X_c, Y_c)$ in `config/floor_homography.yaml` alongside $Z_{\text{tag}} = 0.095\text{ m}$.
5. **Verification:** Place the rover's fiducial plate at 5 independent test points on a $95\text{ mm}$ spacer block; verify corrected floor coordinates match laser measurements within $\le 25\text{ mm}$ across all points ($\phi \le 45^\circ$).

---

## 2. Mechanical Transit-Lag Calibration (`calibrate_lag.py`)
Because fasteners take $0.6\text{–}1.0\text{ s}$ to climb the magnetic drum and slide down the $15^\circ$ chute into each bin, each bin requires an empirical transit-lag constant $\Delta t_{\text{mech}}[\text{Bin\_ID}]$ so spatial provenance pins map to the **pickup point** rather than the drop point.

1. Place the rover stationary on a test bench with the magnetic drum spinning at nominal sweep RPM ($75\text{ RPM}$) and the chute coin vibrator active.
2. Point a $60\text{ FPS}$ smartphone camera or the Dock's synchronized clock UI at the front drum pickup line.
3. Feed **20 Small fasteners (M3/M4)** one by one onto the bottom pickup zone of the drum. Record the exact frame timestamp $t_{\text{contact}}$ when each screw snaps onto the drum shell and compare it against the Dock's received `BIN_DROP` timestamp $t_{\text{drop}}$:
   $$\Delta t_{\text{mech}}[1] = \frac{1}{N} \sum_{i=1}^{N} \left(t_{\text{drop}, i} - t_{\text{contact}, i}\right)$$
4. Repeat with **20 Medium fasteners (M5/M6)** for $\Delta t_{\text{mech}}[2]$ and **20 Large fasteners (M8/M10)** for $\Delta t_{\text{mech}}[3]$.
5. Store the mean delays and standard deviations in `config/rover_params.yaml`. *(Typical expected values: Bin 1 $\approx 0.65\text{ s}$, Bin 2 $\approx 0.78\text{ s}$, Bin 3 $\approx 0.92\text{ s}$.)*

---

## 3. DC-EKF Odometry & Occlusion Drift Tuning
1. **Wheel Radius & Track Width Calibration:** Command the rover to drive straight for $3.00\text{ m}$ and spin $360^\circ \times 3$ in place; adjust `wheel_radius_m` and `gyro_scale_factor` until raw encoder distance and integrated Z-gyro angle match physical ground truth within $1\%$.
2. **Baseline Gyro Bias ($b_g$):** Leave the rover stationary for $30\text{ s}$ at power-on so the DC-EKF converges on static Z-gyro bias.
3. **Simulated Under-Car Blackout Test:**
   * Drive the rover along a $2.5\text{ m}$ straight path at $0.25\text{ m/s}$ while masking the ceiling camera feed for the middle $2.0\text{ m}$ ($8.0\text{ s}$ occlusion).
   * Compare the DC-EKF's predicted exit pose right before unmasking against the true CCTV pose upon unmasking.
   * Tune longitudinal process noise $q_s$ and gyro noise $q_\omega$ so predicted $1\sigma$ uncertainty $\sqrt{P_{xx} + P_{yy}}$ matches actual empirical exit error ($\sim 50\text{–}70\text{ mm}$).

---

## 4. End-to-End Garage Stress-Test Protocol
Execute this standardized acceptance test to validate the complete proof-of-concept:

1. **Bay Preparation:**
   * Capture a clean empty-bay reference frame on the Dock UI (`Capture Empty Reference`).
   * Park a passenger sedan inside Bay 1. Verify the Dock UI correctly classifies the four tire patches as **Hard Exclusion Zones** (red) and the central undercarriage as **Sweepable Undercarriage Space** (green) with longitudinal sweep lanes.
2. **Ground-Truth Fastener Seeding (30 Items):**
   * Place **10 Small (M3/M4)**, **10 Medium (M5/M6)**, and **10 Large (M8/M10)** bolts, nuts, and washers across the bay:
     * 15 items in open floor zones (including 3 near oil-stained concrete).
     * 15 items underneath the parked sedan's oil pan, subframe, and exhaust tunnel.
   * Record the true $(X_w, Y_w)$ coordinates of all 30 items on a ground-truth checklist.
3. **Autonomous Execution:**
   * Click **Start Autonomous Sweep** on the Leaflet.js dashboard.
   * Observe hands-free Boustrophedon coverage across open zones and longitudinal passes beneath the vehicle.
   * Mid-run, have a person walk briefly across the open bay to confirm `MOG2` motion detection pauses the rover cleanly and resumes once clear.
4. **Post-Mission Audit:**
   * Pull out Bins 1, 2, and 3 and count physical contents to verify mechanical sorting accuracy.
   * Export `fastener_events` from SQLite and overlay the logged `(pickup_x_m, pickup_y_m)` pins against the 30 ground-truth coordinates.
   * **Pass Criteria:** $\ge 26/30$ fasteners recovered ($\ge 86\%$), $\ge 90\%$ bin classification accuracy, and median provenance position error $\le 100\text{ mm}$.