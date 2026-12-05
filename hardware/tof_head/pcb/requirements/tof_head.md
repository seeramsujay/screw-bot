# TOF-HEAD: VL53L5CX on the rotating yoke: requirements

Written 2026-12-05 from DS13754 Rev 13, ST "PCB manufacturing guidelines VL53L5" and the yoke CAD.

| ID | Requirement | Check |
|---|---|---|
| TH-01 | VL53L5CX AVDD and IOVDD on 3V3, AVDD with 4.7 uF and IOVDD with 100 nF next to the pins. | schematic + PCB geometry |
| TH-02 | LPn, INT and GPIO1 each have a 47 k pull-up to IOVDD; I2C_RST has a 47 k pull-down; RSVD pins tied as DS13754 table 3 (GND, C5 open). | schematic |
| TH-03 | No I2C pull-ups on the head (they are on the base board). | schematic |
| TH-04 | Land pattern per ST: NSMD 0.5 x 0.5 lands, 0.75 pitch, rows +/-1.05 mm, B1/B7 at +/-2.65 mm, thermal pad 2.316 x 1.2 mm. | PCB geometry |
| TH-05 | No vias or copper pour under the sensor body on the top layer. | PCB zones/keepout |
| TH-06 | Board 14 x 18 mm, sensor centred, 2x 1.7 mm holes at (1.6, 1.6) / (12.4, 1.6), JST SH 6 on the back with its mating face at the bottom edge. | PCB geometry |
| TH-07 | ERC 0 errors; DRC 0 errors; 0 unrouted; no schematic/PCB parity mismatches. | kicad-cli |
| TH-08 | Gerber + drill export succeed. | kicad-cli export |
| TH-09 | Every part has a real MPN and pad count matches pin count. | LCSC lookup + pin/pad count |
