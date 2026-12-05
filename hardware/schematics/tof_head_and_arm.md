# Rotating ToF Head and DUM-E Arm Integration

## 1. Why this sensor layout

| Constraint | Consequence |
|---|---|
| Rover height `<= 98 mm` | A head on the top deck cannot look down past the deck edge. The head goes on the **front bumper**, ahead of the drum, with its optical centre at 70 mm. |
| Floor objects are short (5–40 mm) | The beam must be **depressed** (12°) so it meets the floor. An object shows up as a return that stops above the floor (`z > 8 mm`). |
| A single tilted beam only samples a thin ring of floor | A **multizone** sensor is used: 4×4 zones over 45° give four depression rows, so each frame covers floor from ~0.13 m to ~0.62 m ahead of the head, and the top row (−5°) sees tall things out to 2 m. |
| The chassis blocks the rear quadrant | The head sweeps back and forth over **±135°** (no slip ring; the cable only winds ±135°). Past ~±80° the drum (crest at 76 mm) shadows part of the view; the scanner drops those zones using the CAD ray-cast mask (`dock_server/config/tof_self_occlusion.json`). |
| "Max" useful sweep rate | 60 Hz frames × 11.25° zone pitch keeps frames overlapping up to ~675°/s. 180°/s is used, so the same spot is revisited every ~1.5 s with <3° motion blur per frame. |

What it can and cannot see: objects of about 12 mm and taller are found reliably within the swept sector. **Small fasteners (M3–M6 nuts, washers) are below ToF resolution.** They are found by the existing FPV camera + YOLO detector, and both sources feed the same Semantic Mapping Engine map.

## 2. Parts

| Part | Role | Approx. INR |
|---|---|---|
| VL53L5CX on the TOF-HEAD board (`hardware/tof_head/pcb/head`) | 4×4 @ 60 Hz or 8×8 @ 15 Hz multizone ToF, 4 m | 1,600 |
| N20 gearmotor 6 V, ~300 rpm (100:1) | Head drive through a 10T/26T m1 gear pair (2.6:1) | 250 |
| AS5600 + 6×2.5 mm diametric magnet, on the TOF-BASE board | Absolute head angle, 12-bit | 150 |
| DRV8833 on the TOF-BASE board, with the 3V3 LDO and the I²C pull-ups | Head motor driver | 120 |
| Printed chin bracket, yoke, pinion, magnet cup (`hardware/tof_head/cad`) | — | — |

The full hardware (CAD, both PCBs, SPICE checks, BOMs, Gerbers) is in [`hardware/tof_head/`](../tof_head/README.md).
Breakout boards (SparkFun/Pololu VL53L5CX, DRV8833, AS5600 modules) still work for a bench build: wire them as below.

A single-zone VL53L1X also works (`tof.zone_grid: 1`), but it only sees a ring of floor and misses many short objects. The simulator showed this, which is why the multizone part is the default.

## 3. Wiring (ESP32-S3)

| Signal | GPIO | Notes |
|---|---|---|
| I2C1 SDA | 38 | VL53L5CX (0x29) + AS5600 (0x36), 1 MHz. Separate from the IMU bus on GPIO 1/2. |
| I2C1 SCL | 39 | **1 kΩ** pull-ups to 3.3 V, on TOF-BASE only. 2.2 kΩ fails the 1 MHz (Fm+) rise time above ~60 pF (SPICE: 186 ns at 100 pF vs 120 ns allowed). Remove any MCU-side pull-ups. |
| DRV8833 AIN1 | 40 | PWM, **20 kHz** (`HEAD_PWM_HZ` in `tof_head.cpp`; the core's 1 kHz default gives ~20× the ripple and a whine) |
| DRV8833 AIN2 | 41 | PWM, 20 kHz |
| VL53L5CX LPn | 42 | High = enabled (47 k pull-up on TOF-HEAD) |
| VL53L5CX INT | J2 pin 10 on TOF-BASE | not used by the firmware yet; free GPIO needed |
| DRV8833 VM | 7.4 V motor rail via 1 A fuse | AISEN 0.5 Ω → 0.40 A current limit; SPICE reversal peak 0.47 A |
| VL53L5CX / AS5600 VCC | 3.3 V from the AP2112K on TOF-BASE (fed from the 5 V UBEC rail) | VL53L5CX peaks ~130 mA; SPICE: sensor pins ≥ 3.26 V on 10→130 mA steps |

TOF-BASE J2 (JST SH 10, to the MCU): 1 VMOT, 2 GND, 3 +5V, 4 GND, 5 SDA, 6 SCL, 7 IN1, 8 IN2, 9 LPn, 10 INT.

> Check these pins against your exact ESP32-S3-CAM board. Several camera boards also use GPIO 4–18 for the camera, and the existing drive firmware already reuses some of them.

## 4. Calibration

1. **Encoder zero:** point the head straight ahead, read the raw AS5600 value and set `AS5600_ZERO_RAW` in `tof_head.cpp`. If CCW head motion decreases the reading, set `AS5600_DIR = -1`.
2. **Zone orientation:** place a box to the front-left of the rover with the head at 0°. In the dock's ToF hits it must appear at +y. If it is mirrored, set `tof.flip_cols`. If tall objects appear as floor and vice versa, set `tof.flip_rows`. The VL53L5CX image is mirrored relative to the lens, so one flip is normal.
3. **Tilt and height:** on bare flat floor, run one sweep. Hits should scatter around `z = 0` (a few mm on the
   steep rows is noise). A constant offset in z means `mount_height_m` is wrong. A z error that grows with
   range means `tilt_deg` is wrong.
4. **Floor calibration (per-zone offsets + noise model):** after the sensor has warmed up for ~15 min (bench
   units drift by up to ~10 mm while warming up), park on a bare, flat patch with nothing within ~0.8 m and run
   `python -m dock_server.tools.calibrate_tof_floor --rover --seconds 20`. It measures every floor-facing
   zone's offset (bench units show 18–30 mm) and fits σ(d) = a + b·d for *this* unit, then writes
   `dock_server/config/tof_calibration.yaml`. The mission loads that file automatically, and the post-grasp
   verification scales with the measured σ. Re-run it if the floor or sensor changes. The upper zone row looks
   above the horizon and can't be floor-calibrated; it only serves tall-object detection, where a few cm don't
   matter.
5. **Arm taught locations:** jog DUM-E to the rover-frame floor point in `arm.taught_locations_m.front` and save it as `table_front` / `hover_front` in DUM-E's `robot/config/poses.yaml`. Do the same for the stow tray (`right`). Run DUM-E's `tests/test_skills.py` after editing poses.

## 5. How the mission picks ("as required")

```
ToF + FPV  ──►  Semantic Mapping Engine map (SemanticObject per floor object)
                    │  size class, label, source, pick status, attempts
                    ▼
small, could be ferrous ──► magnetic drum pass ──► piezo bin-drop pulse? ── yes ─► picked
                                                     └── no ─► marked non-ferrous ─► arm
large / tall ───────────────────────────────────────────────────────────────────► arm
arm: park object on DUM-E taught `front` spot ─► RGC/1 `pick_front` + `place_right`
     ─► back up so the spot sits on the ToF floor ring ─► re-sweep
     ─► any beam aimed at the spot comes back short? retry (max 3)
     ─► beams return the exact floor range there? picked
     ─► no evidence either way? retry (never claimed)
no arm connected: large/tall objects stay in the map as obstacles and are driven around
```

DUM-E is only commanded while the base is stopped. DUM-E v1 has no grasp sensor, so a pick counts only with *positive* evidence that the spot is now empty: ToF floor returns there, judged by range deficit against each beam's exact floor range, or the FPV camera looking at the spot without a detection. Section 3 of `docs/08_pickup_test_report.md` explains why "no longer seen" was not enough.

The arm's taught `front` spot is 0.24 m ahead of the rover centre. It must clear the ToF head (0.175 m) plus the widest grippable object (0.045 m radius).

## 6. Known limitations

* **Pitch:** 1° of rover pitch moves a 0.6 m floor hit by ~10 mm in z. On rough floors, compensate pitch from the IMU accelerometer before trusting `z` (not done yet).
* **Beam model:** the dock uses one centre ray per zone. Real zones are 11° wide and report the strongest return in that cone, so expect noisier `z` near zone edges. The 8 mm floor threshold absorbs some of this, but it has not been tuned on hardware.
* **Mounting the arm:** the FABRI arm (7× MG996R, ~17 A stall) is far heavier than the 98 mm rover. Realistically it sits on a larger base (e.g. Nexus) or a fixed station the rover docks to. The software only needs the taught locations in rover coordinates, and the arm needs its own power rail.
* **Untested on hardware:** the firmware and the UDP link have not run on a real rover yet. Everything above is verified only in simulation: the Python simulator (`tests/test_pickup_mission.py`) and Gazebo Sim 8 (`sim_gz/`, `tests/test_gz_sim.py`).
