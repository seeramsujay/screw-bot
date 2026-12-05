# Object Pickup: Simulation Test Report

This report covers the rotating-ToF + Semantic-Mapping-Engine pickup mission (drum for fasteners,
DUM-E arm for everything else), tested in full-garage simulations against geometric ground truth.
**Nothing here has run on hardware yet.**

## 1. Test environment

`dock_server/sim/scenarios.py` builds the 6 × 4 m bay from `floor_homography.yaml`:

| Element | Effect on the robot |
|---|---|
| 4 walls | hard boundary; objects up to 4 cm from a wall |
| parked sedan (`VehicleFootprint`) | tyres block the rover; the body (150 mm clearance) does not. CCTV is blind underneath, so pose error drifts (3 %/√m, 80 mm cap) |
| workbench | top at 0.75 m (rover drives under it), four legs that block |
| tool chest, tall shelf, bin | blocking furniture, with narrow gaps between them |
| 20–57 objects per run | M3–M12 fasteners (scattered, in 3-piece clusters, under the car, against walls), plastic caps (the magnet can't lift them), boxes, bottles, paint cans wider than the gripper |

Difficulties: `open` (no car, 20 objects), `full` (car + furniture, 37), `hard` (55, more clutter
and edge cases). Every object's expected outcome (`drum`, `arm`, `too_big`, `unreachable`) comes
from geometry alone: is there a collision-free rover pose with that tool over the object? The
mission code is not consulted.

Metrics (`dock_server/sim/evaluate.py`):

* **recall** — picked ÷ objects a correct robot can pick (`drum` + `arm`)
* **false claims** — "picked" reported while the object is still on the floor, or a pick of nothing. **Must be 0**: the dock would log fasteners that are still on the floor.
* **ghosts** — map objects with no real object within 8 cm
* **bumps** — front-bumper presses

## 2. Results with the ideal sensor model (3 mm noise, no offsets; see section 4 for realistic noise)

| difficulty | runs | done | recall | worst run | drum | arm | wrong tool | false claims | ghosts | bumps | median sim min |
|---|---|---|---|---|---|---|---|---|---|---|---|
| open | 10 | 10 | 95.5% | 75.0% | 135/142 | 51/57 | 4 | 0 | 0 | 10 | 25.9 |
| full | 10 | 10 | 95.7% | 86.5% | 247/265 | 94/103 | 11 | 0 | 0 | 24 | 31.3 |
| hard | 10 | 10 | 95.8% | 92.7% | 352/395 | 135/152 | 37 | 0 | 0 | 37 | 38.0 |

* open: missed objects by placement: {'scattered': 5, 'cluster': 3, 'plastic': 1}
* full: missed objects by placement: {'scattered': 7, 'wall_0.10': 2, 'wall_0.04': 4, 'cluster': 3}
* hard: missed objects by placement: {'scattered': 8, 'wall_0.16': 1, 'wall_0.04': 7, 'large': 1, 'cluster': 6}

Across all 30 missions: **1066/1114 pickable objects picked (95.7%)**, every mission
finished, **0 false pick claims, 0 ghost objects**, 71 bumper presses in total (~2.4 per mission),
0 too-big objects touched. Median mission: 26 / 31 / 38 min of sim time (open / full / hard).
"Wrong tool" counts fasteners the drum could not get onto (e.g. against a tyre) that the arm then
picked. That fallback is intended, not an error.

For comparison, the first garage sweep, before the fixes in section 3:

| difficulty | recall | false claims | ghosts | bumps | runs hitting the 1 h limit |
|---|---|---|---|---|---|
| open | 87.5 % | 0 | 0 | 7 | 0 / 4 |
| full | 70.3 % | 14 | 57 | 4,491 | 2 / 4 |
| hard | 65.3 % | 14 | 58 | 4,893 | 2 / 4 |

Gazebo Sim 8 (rendered gpu_lidar ToF, physics, same scenario and scoring): 5 complete car garages on the final code. 4 of them ran as parallel Gazebo
worlds, each with its own `GZ_PARTITION`:

| run | picked | drum | arm | false claims | ghosts | bumps | sim time |
|---|---|---|---|---|---|---|---|
| full_0 | 37/37 | 26/26 | 11/11 | 0 | 0 | 0 | 41.7 min |
| full_1 | 35/37 | 23/26 | 9/11 | 0 | 0 | 4 | 41.3 min |
| full_2 | 36/37 | 26/28 | 8/9 | 0 | 1 | 1 | 40.2 min |
| hard_1 | 53/55 | 35/39 | 15/16 | 0 | 0 | 1 | 46.0 min |
| hard_2 | 53/54 | 34/40 | 13/14 | 0 | 0 | 4 | 49.4 min |

**214/220 (97.3 %), 0 false claims**, consistent with the Python simulator on the same scenarios.
The Gazebo test suite (`sim_gz/docker/run.sh --test`) passes 6/6.

## 3. Bugs the testing found (all fixed, each pinned by a test in `tests/test_garage.py`)

Starting point: the six-object demo patch passed 6/6. In the garage, the first sweep scored 65–87 %
recall, with 28 false claims, 115 ghosts and over 9,000 bumps.

| # | Symptom in the garage | Root cause | Fix |
|---|---|---|---|
| 1 | rover rammed every box it tried to hand to DUM-E | arm pick spot (0.20 m) lay inside the ToF head footprint (0.175 m) + object radius | pick spot moved to 0.24 m |
| 2 | 50 % recall in an empty garage | 0.45 m coverage rows vs. a 0.26 m camera strip; fasteners are invisible to the ToF | rows at 0.22 m; wall sawtooth pass |
| 3 | whole rows dropped | a waypoint inside a safety margin was skipped, cutting the row | blocked waypoints moved to the nearest free spot |
| 4 | arm-reachable objects flagged unreachable | only the drum pose (tightest) was tried | drum-unreachable → try the arm |
| 5 | one screw flagged unreachable 70× | every new sighting re-created the failed object | sightings merge into failed objects |
| 6 | rover stuck for an hour, 2,000+ bumps | sim pressed the bumper for rear contacts; mission reversed into the box behind | front-only bumper; stall detector + escape moves; check behind before reversing |
| 7 | phantom "tall objects" at the tyres, false arm picks | 8 cm pose drift under the car moved tyre returns outside the 3 cm structure mask | mask widens with pose σ; no new ToF objects when σ > 9 cm |
| 8 | **false pick claims after missed grasps** | "verify" = "not seen again". A ghost, or a box beside the mapped spot, is also "not seen" | positive evidence required: floor returns at the spot, or the camera looking at it |
| 9 | missed box still claimed (unit test) | at the floor ring a box is hit only 4 mm up, under the 8 mm object threshold | verification by **range deficit** against the exact floor range per beam |
| 10 | stale "picked" claims under the car | sim drifted pose with time while parked (unrealistic) | drift ∝ distance driven, as dead reckoning does |
| 11 | cap credited as picked by the drum | the 14 cm drum swept up a screw next to it; that bin pulse was credited to the cap | back-project the pulse by the bin's transit lag; credit the target only if the drum was over it |
| 12 | 1,000+ bump loop at a paint can | planner skipped planning while inside a margin; 10 cm back-off stayed inside it | plan out of the margin; back off until clear; dedupe contacts |
| 13 | detour storm (2,000 waypoints) | detour points re-planned on every arrival | detour points re-planned only when obstacles change |
| 14 | north strip never explored | rover in a 45 cm gap (chest ↔ bench leg); rotation-safe clearance (0.21 m) closed it | fallback to straight-driving clearance (0.14 m); step out to free space before planning |
| 15 | coverage holes of any cause | — | coverage feedback: track camera-seen floor cells, revisit unseen patches |
| 16 | wedged under the bench | turning on the spot swung the head into a leg | rotation safety: turn only if the swept footprint is clear, else creep out straight |
| 17 | stall/escape loop for an hour | each recovery looked like progress | progress watchdog: < 0.5 m in 120 s → no-go zone, move on |
| 18 | evaluation itself hung | `Pool.map` waits forever if a worker dies | one task per worker, streamed results, wall limit |

## 4. Real-sensor noise (VL53L5CX) and the retuned verification

**Sources.** ST DS13754 Rev 13, Table 21: 4×4 at 30 Hz, 201–4000 mm, ±4 % (white, dark), ±5 % (17 % grey,
dark), ±7–8 % (5 klx). These are quoted at 2.7σ and include bias, with a perpendicular target filling the
field of view; there are no 60 Hz figures. Caroleo et al., *Sensors* 2026, 26(5):1639 (8×8, 15 Hz)
measured 3–7 mm repeatability at 25–60 cm on grey/dark materials (11 mm on black vinyl at 60 cm), per-unit
offsets of ~18–30 mm, and a ~15 min thermal warm-up drift. The driver also exposes a per-zone
`range_sigma_mm` that the firmware does not use yet.

**Model** (`ToFGeometry.noise_*`): σ(d) = 2 mm + 1 % of range, about 8 mm at the 0.64 m floor ring (typical).
The pessimistic preset (dark floor, daylight) is 3 mm + 2.5 %, with 8 % dropouts and 0.5 % short ghost returns.
Both simulators apply the same model, plus per-zone offsets (20 ± 15 mm).

**What broke under realistic noise, and the fix:**

| Problem | Fix |
|---|---|
| per-zone offsets (cm) swamp the effect being measured (mm) | floor calibration (`tools/calibrate_tof_floor.py`): median residual per zone → `zone_offset_m`, robust spread → σ(d) fit; recovers offsets to ±1.3 mm (typical) / ±2.3 mm (pessimistic) |
| fixed mm thresholds = 1–2σ of the real noise | every threshold scales with the beam's own σ(d) and depression |
| single beams can't tell a 1 cm cap (1–2σ) from floor | model-based test: for each beam, the range a cylinder of the target's size would cause vs. the floor range; capped log-likelihood ratio summed over all beams and sweeps (100:1 decision) |
| at the floor ring a cap barely changes any beam | verify spot placed half a "shadow" (H / tan 6°) in front of the ring: beams aimed beyond it pass over the object and are cut short by several cm |
| a missed grasp can nudge the object off the modelled spot | "empty" requires every candidate position within 4 cm to be empty; "still" needs ln(13) more evidence |
| 3 mm washers are invisible to the ToF | thin / camera-labelled objects: only the camera may confirm "empty" |
| ghost returns built phantom objects, which were then "picked" (122 false claims in the first pessimistic sweep) | clusters need ≥ 1 hit per 1.2 cm of spread; the arm grasps only after the same test says the object is there |
| noisy cluster widths made boxes "too big for the gripper" | robust (percentile) sizes, averaged across sightings |
| escape oscillated forward/back and aborted missions | escape scores progress away from the stuck point; escalates (drop target, no-go zone, longer moves) before aborting |

**Verification stress test** (`tests/test_tof_noise.py` and 20 trials per cell; cap 1 cm radius × 1.6 cm):

| case | typical | pessimistic | pessimistic + 4× ghosts |
|---|---|---|---|
| truly empty spot | 20/20 empty | 20/20 empty | 20/20 empty |
| cap still there (on spot / nudged 3–5 cm / smaller than mapped) | 0 false "empty" | 0 false "empty" | 0 false "empty" |
| 3 mm washer | never "empty" (camera must confirm) | same | same |

**Garage sweeps on the final code** (every mission starts with a floor calibration that removes the simulated unit's per-zone offsets):

**typical (2 mm + 1 %, offsets calibrated out)**, 30 garages: 1036/1114 picked (93.0%), 30/30 finished, **0 false claims**, 3 ghosts, 18 grasps rejected as unverifiable (each costs a retry).

| difficulty | runs | done | recall | worst run | drum | arm | wrong tool | false claims | ghosts | bumps | unverified grasps | median sim min |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| open | 10 | 10 | 94.5% | 70.0% | 135/142 | 49/57 | 4 | 0 | 0 | 22 | 1 | 27.7 |
| full | 10 | 10 | 92.9% | 86.1% | 247/265 | 85/103 | 10 | 0 | 0 | 58 | 4 | 32.5 |
| hard | 10 | 10 | 92.5% | 87.3% | 351/395 | 126/152 | 29 | 0 | 3 | 75 | 13 | 39.6 |

* open: missed objects by placement: {'scattered': 5, 'cluster': 3, 'plastic': 3}
* full: missed objects by placement: {'scattered': 9, 'wall_0.04': 4, 'wall_0.10': 5, 'plastic': 4, 'cluster': 3, 'large': 1}
* hard: missed objects by placement: {'scattered': 16, 'wall_0.16': 1, 'large': 2, 'wall_0.04': 9, 'wall_0.10': 4, 'plastic': 3, 'cluster': 6}

**pessimistic (3 mm + 2.5 %, 8 % dropouts, 0.5 % ghosts)**, 30 garages: 1022/1114 picked (91.7%), 30/30 finished, **0 false claims**, 13 ghosts, 17 grasps rejected as unverifiable (each costs a retry).

| difficulty | runs | done | recall | worst run | drum | arm | wrong tool | false claims | ghosts | bumps | unverified grasps | median sim min |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| open | 10 | 10 | 93.5% | 75.0% | 135/142 | 47/57 | 4 | 0 | 6 | 20 | 1 | 30.2 |
| full | 10 | 10 | 92.1% | 86.5% | 247/265 | 86/103 | 6 | 0 | 1 | 52 | 6 | 35.7 |
| hard | 10 | 10 | 90.9% | 87.0% | 346/395 | 123/152 | 28 | 0 | 6 | 79 | 10 | 40.3 |

* open: missed objects by placement: {'plastic': 4, 'scattered': 5, 'cluster': 3, 'large': 1}
* full: missed objects by placement: {'scattered': 11, 'wall_0.10': 5, 'wall_0.04': 4, 'cluster': 5, 'plastic': 3, 'tall': 1}
* hard: missed objects by placement: {'wall_0.04': 7, 'wall_0.10': 4, 'scattered': 19, 'cluster': 9, 'plastic': 7, 'wall_0.16': 1, 'under_car': 1, 'large': 2}

The cost of realistic noise compared with the ideal 3 mm model: about 3 to 5 points of recall, mostly
plastic caps and wall-adjacent objects that now need more evidence, plus a few extra verification
sweeps. The safety property holds at both noise levels: no false claims and all missions finish.
Before these fixes, the first pessimistic sweep had 122 false claims, 404 ghosts and 25 of 30 missions
cut off by the time limit.

## 5. Known limitations (not fixed, measured)

* **Objects touching a wall or furniture** (≤ 4 cm) — the ToF structure mask hides them, and the rover often
  can't put a tool there. These are most of the remaining misses (`wall_0.04`).
* **Small non-ferrous objects** are found only by the ToF, which needs ~12 mm of height. Flat plastic
  stays invisible.
* **Clusters next to furniture** — the camera never gets a view, so they can't be found.
* **Under the car**, arm picks run at 8 cm pose uncertainty. Verification keeps the map honest, but expect retries.
* **Sensor model**: one centre ray per zone, Gaussian noise σ(d), random ghosts and dropouts, flat floor,
  no rover pitch. Not modelled: grazing-incidence effects on the shallow row. Each zone is about 11° wide and
  smears along the floor at a 6° depression, which neither ST nor the paper characterise (the paper's angle
  data stops at 40° from normal). Also not modelled: crosstalk bias below ~60 cm, reflective or wet floors,
  and floor tilt or rover pitch. **On hardware, run the floor calibration first.** Then check the measured σ
  of the shallow row against the model. If it is much larger, the verification needs more sweeps (it adapts
  automatically, but costs time).
* **The camera is ground truth plus noise** (a stand-in for YOLO): no false positives, no missed detections.
* **Physics of pickup** (magnet, gripper) is emulated, not simulated.

## 6. Reproduce

```bash
python -m pytest -q                                                    # unit + regression + one full garage
python -m dock_server.sim.evaluate --difficulty open,full,hard --seeds 0-9 --jobs 8 --noise typical --md report.md
python -m dock_server.sim.evaluate --difficulty open,full,hard --seeds 0-9 --jobs 8 --noise pessimistic
python -m dock_server.tools.calibrate_tof_floor --sim --noise typical --dry-run      # calibration dry run
sim_gz/docker/run.sh --test                                            # Gazebo integration tests
```
