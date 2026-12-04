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

## 2. Final results (current code, 30 complete missions)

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

## 4. Known limitations (not fixed, measured)

* **Objects touching a wall or furniture** (≤ 4 cm) — the ToF structure mask hides them, and the rover often
  can't put a tool there. These are most of the remaining misses (`wall_0.04`).
* **Small non-ferrous objects** are found only by the ToF, which needs ~12 mm of height. Flat plastic
  stays invisible.
* **Clusters next to furniture** — the camera never gets a view, so they can't be found.
* **Under the car**, arm picks run at 8 cm pose uncertainty. Verification keeps the map honest, but expect retries.
* **Sensor model**: one centre ray per zone, 3 mm Gaussian range noise, flat floor, no rover pitch. The
  verification thresholds (`verify_*` in `PickupConfig`) are set at ~3σ of that noise. **They must be
  re-tuned to the real VL53L5CX** (expect 5–8 mm at 0.6 m in 4×4 mode). Floor tilt / rover pitch
  is not compensated.
* **The camera is ground truth plus noise** (a stand-in for YOLO): no false positives, no missed detections.
* **Physics of pickup** (magnet, gripper) is emulated, not simulated.

## 5. Reproduce

```bash
python -m pytest -q                                                    # unit + regression + one full garage
python -m dock_server.sim.evaluate --difficulty open,full,hard --seeds 0-9 --jobs 8 --md report.md
sim_gz/docker/run.sh --test                                            # Gazebo integration tests
```
