# Rotating ToF head: hardware

The sensing head the pickup mission depends on: a VL53L5CX multizone ToF sensor on a yoke at the front of the
chassis. An N20 gearmotor sweeps it ±135° at 180°/s, and an AS5600 magnetic encoder reads the angle. This folder
holds the mechanism (built with **cadagent**), the two circuit boards (built with the **spice-ai** atopile recipe)
and the **SPICE** checks behind the electrical choices.

![mechanism](img/tof_head_cad.png)

| | |
|---|---|
| `cad/build_tof_head.py` | cadagent TaskPlans for the 4 printed parts, plus mechanism checks, ray-cast view check, mass model |
| `cad/out/` | STEP (exact) + STL (print) per part, `tof_head_assembly.step`, `tof_head_report.json`, occlusion mask |
| `spice/*.cir`, `spice/run.sh` | ngspice: I²C rise time, N20 reversal through the DRV8833, 3V3 rail under VL53L5CX load steps |
| `pcb/boards.py` | both boards defined once: parts, nets, placement |
| `pcb/build.sh` | gen → `ato build` → place → freerouting → pour → schematic → DRC/ERC → Gerbers/BOM/CPL → design check |
| `pcb/base/`, `pcb/head/` | KiCad 10 projects, `gerbers/`, `*_bom.csv`, `*_cpl.csv`, `drc.rpt`, `erc.rpt`, `design_check.txt` |
| `pcb/requirements/` | requirement tables (spice-ai format), written before the boards were generated |
| `pcb/verify/` | `spice-ai verify --no-llm` results |

## Rebuild

```bash
# mechanism (cadagent engine environment), ~45 s; writes cad/out/ and dock_server/config/tof_self_occlusion.json
cd ~/my_private_projects/cadagent/engine && uv run --no-sync python <screw-bot>/hardware/tof_head/cad/build_tof_head.py
# SPICE (spice-ai-bakeoff:1 container, ngspice 44), < 1 s each, 120 s cap per sim
hardware/tof_head/spice/run.sh
# boards (same container: atopile 0.15.9, KiCad 10, freerouting), ~1 min per board
hardware/tof_head/pcb/build.sh            # or: build.sh base | build.sh head
```

Every container these scripts start is named `tofhead-*`, runs with `--rm` (or is removed by name on exit) and
has a hard time limit.

## Mechanism (cadagent)

The parts are the **chin bracket** (on the floor pan front: bearing tower with 2× 683ZZ, N20 box, PCB tunnel), the
**yoke** (26T m1 gear, hub, head block with a 12° face), the **10T pinion** and the **magnet cup**. Each part
is a cadagent TaskPlan. Every step passed the Tier 1 (topology/watertight) and Tier 2 (boolean delta + bbox)
gates. Tier 2 caught two real mistakes along the way: an unbounded tilt cut that shaved the gear, and a wrong
expected bbox for a 10-tooth gear.

| Check | Result |
|---|---|
| Rotating parts vs. bracket, N20, PCBs, floor pan, drum, deck (55 angles, −135…+135°) | **0 collisions** |
| Head gear to drum clearance | 3.6 mm |
| Rays blocked by the head's own hardware (16 zones × 25 sub-rays × 55 angles = 22 000) | **0** |
| Top of head / 98 mm cap | 82 mm |
| Optical centre (software: x 0.150, h 0.070, 12° tilt) | (154.5, 0, 69.5) mm |
| AS5600 to magnet gap | 1.05 mm (AS5600 range 0.5–3 mm) |
| Gear pair | m1, 10T (x = +0.45) / 26T (x = −0.45), centre distance 18 mm, 2.6:1 |
| Rotating mass / inertia about the axis | 10.0 g / 3.85e-7 kg·m² (cadagent physics, FDM shell model) |
| Torque for a 180→−180°/s reversal | dominated by the N20 rotor (99.9 %, 8e-9 kg·m² through 260:1); reversal at the 0.40 A limit ≈ 18.6 ms |

**The drum shadows the sensor.** The sorting drum's crest (z = 76 mm) sits above the optical centre
(70 mm). Past about ±80° the head looks back across the drum: at ±135° nearly every zone sees drum, not floor.
The ray-cast exports this as a per-angle, per-zone mask (`dock_server/config/tof_self_occlusion.json`). The
scanner drops those zones, and the Python simulator now returns drum ranges there. Re-running the 30-garage
evaluation with the drum modelled, against the previous no-drum model (typical noise, same seeds):

| | open | full | hard | false claims |
|---|---|---|---|---|
| clear view (old model) | 94.5 % | 92.9 % | 92.5 % | 0 |
| drum shadows the view | 94.5 % | 93.8 % | 93.2 % | 0 |

The difference is within run-to-run noise. The mission relies on the front ±80°, so losing the rear quadrant costs nothing.

## SPICE (spice-ai container, ngspice 44.2)

| Sim | Result | Consequence |
|---|---|---|
| `i2c_rise.cir`: t_r (30→70 %), 3.3 V | 1 k: 25 / 51 / 85 ns at 30 / 60 / 100 pF; 2.2 k: 56 / 112 / **186** ns | **1 k pull-ups** (Fm+ needs ≤ 120 ns at the firmware's 1 MHz). VOL 0.30 V at 3.3 mA, inside the VL53L5CX's 0.4 V @ 4 mA |
| `head_motor.cir`: N20 + DRV8833, averaged bridge, 8.4 V | 18.6 % duty for 180°/s; 0 → −180°/s in 16.6 ms; peak 0.47 A; VM 8.32–8.40 V | AISEN 0.5 Ω (0.40 A), 22 µF bulk is enough. Hand calc: 70 mA p-p ripple at **20 kHz** |
| `ldo_load.cir`: UBEC → cable → AP2112K → cable → sensor, 10→130 mA steps | sensor pins ≥ 3.257 V (38 mV droop) | spec ≥ 3.0 V: margin |

The motor model is averaged on purpose. A switching-level model, which resolves every 20 kHz edge and every
current-limit chop, stalled the solver (ns time steps over thousands of periods) and adds nothing to these questions.

## Boards (spice-ai atopile recipe: atopile 0.15.9 → KiCad 10 → freerouting)

| | TOF-BASE (40 × 20 mm) | TOF-HEAD (14 × 18 mm) |
|---|---|---|
| Parts | DRV8833PWP, AS5600 (on the shaft axis), AP2112K-3.3, 1 k I²C pull-ups, JST SH 10 / 6 / 2 | VL53L5CX (custom LGA16 land pattern), 4.7 µF + 2× 100 nF, 4× 47 k, JST SH 6 (back, side exit) |
| DRC / unrouted / parity | 0 / 0 / 0 | 0 / 0 / 0 |
| ERC | 0 errors, 0 warnings | 0 errors, 0 warnings |
| `spice-ai verify --no-llm` | ERC, DRC, parity, Gerber+drill: met; pin/pad: 0 mismatches | same |
| Design requirements (`check_design.py`, read back from the routed copper) | **8/8** | **6/6** |

![TOF-BASE](img/tof_base_F.png)
![TOF-HEAD front / back](img/tof_head_F.png) ![](img/tof_head_B.png)

**VL53L5CX land pattern.** ST publishes no KiCad footprint. This one comes from ST's "PCB manufacturing
guidelines VL53L5" solder pattern, checked against DS13754 fig. 22:
- two rows of seven 0.5 × 0.5 mm NSMD lands at 0.75 mm pitch, rows ±1.05 mm
- B1/B7 at ±2.65 mm
- thermal pad 2.316 × 1.2 mm, centred
- no vias or pour under the body (rule area)

My first reading of the drawing placed the rows at ±0.8 mm, which shorts the thermal pad. The PCB render
caught it.

### Connectors

| Board | Ref | Pins |
|---|---|---|
| BASE | J2 (SH10, rear edge → MCU) | 1 VMOT, 2 GND, 3 +5V, 4 GND, 5 SDA, 6 SCL, 7 IN1 (GPIO40), 8 IN2 (GPIO41), 9 LPn (GPIO42), 10 INT |
| BASE | J1 (SH6, front edge → head) | 1 3V3, 2 GND, 3 SDA, 4 SCL, 5 LPn, 6 INT |
| BASE | J3 (SH2, front edge → N20) | 1 MOT_A, 2 MOT_B |
| HEAD | J1 (SH6, back, +y edge) | same order as BASE J1: use a pin-1-to-pin-1 SH cable, ~120 mm, soft silicone wire, coiled once round the hub as the ±135° service loop |

### Bought parts besides the BOMs

2× 683ZZ bearings (3×7×3); 3 mm steel shaft, 36.6 mm; 6 × 2.5 mm diametric NdFeB magnet; N20 6 V 300 rpm (100:1) with a 3 mm D shaft;
M2 set screw (gear hub); 2× M3 (bracket to floor pan); 2× M1.6 × 4 self-tappers (head PCB to yoke); 2× M1.6 (N20 gearbox face).

## Not yet verified / open

- **Nothing here has been built.** The checks are CAD geometry, ngspice models, KiCad DRC/ERC and the simulators.
- **LCSC numbers:** spice-ai reported them as *unverified* because no part-lookup provider was configured. The
  VL53L5CX, the JST connectors and the 0.5 Ω resistor have no LCSC number in the BOM. Check stock before ordering.
- **VL53L5CX footprint:** compare it with ST's EDA download (st.com, VL53L5CX "CAD resources") before fabrication.
- **spice-ai design rows:** spice-ai's LLM grader was not run (it costs money). The same rows were checked
  deterministically by `pcb/check_design.py` instead.
- **MCU-side I²C pull-ups:** the wiring guide's 2.2 kΩ pull-ups on the MCU side must be removed. The 1 k pair on
  TOF-BASE is the only set.
- **INT and nFAULT:** they reach J2 and TP1, but the firmware doesn't use them yet. INT would give exact
  frame-ready timestamps for the angle sync.
- **Gazebo:** the `gpu_lidar` world does not model the drum shadow. The scanner applies the mask there too, so
  it only loses those zones, as the real head will.
- **Drum lever arm:** the config uses 0.115 m against ~0.098 m in the CAD (carried over from before).
