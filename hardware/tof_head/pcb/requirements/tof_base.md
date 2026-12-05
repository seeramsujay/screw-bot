# TOF-BASE: head motor driver, head encoder, 3V3 rail: requirements

Written 2026-12-05 from the mechanism (hardware/tof_head/cad) and the SPICE checks (hardware/tof_head/spice).

| ID | Requirement | Check |
|---|---|---|
| TB-01 | DRV8833 drives the N20 head motor from VMOT (2S LiPo, 6.0-8.4 V); bridge A only, BIN1/BIN2/BISEN tied to GND. | schematic |
| TB-02 | AISEN sense resistor 0.5 ohm (ITRIP = 0.2 V / R = 0.40 A); VCP 10 nF to VM; VINT 2.2 uF to GND; VM decoupled with >= 22 uF bulk and 100 nF. | schematic |
| TB-03 | nSLEEP pulled up to 3V3 (driver enabled with the logic rail); nFAULT has a 10 k pull-up and a test pad. | schematic |
| TB-04 | AS5600 runs at 3.3 V (VDD5V and VDD3V3 both on 3V3), 100 nF + 1 uF decoupling, DIR tied to GND (not floating). | schematic |
| TB-05 | AP2112K-3.3 from the 5 V rail with >= 1 uF in and >= 10 uF + 1 uF out. | schematic |
| TB-06 | One pull-up per I2C line, 1 k to 3V3 (Fm+ rise time at 100 pF: 85 ns <= 120 ns, SPICE). | schematic |
| TB-07 | J1 (JST SH 10) carries VMOT, GND, 5V, GND, SDA, SCL, IN1, IN2, LPN, INT; J2 (JST SH 6) carries 3V3, GND, SDA, SCL, LPN, INT to the head; J3 (JST SH 2) carries the motor. | schematic connectivity |
| TB-08 | AS5600 centred on the head axis (board x = 20 mm, y = 10 mm); board 40 x 20 mm fits the 20.4 mm tunnel. | PCB geometry |
| TB-09 | ERC 0 errors; DRC 0 errors; 0 unrouted; no schematic/PCB parity mismatches. | kicad-cli |
| TB-10 | Gerber + drill export succeed. | kicad-cli export |
| TB-11 | Every part has a real MPN and pad count matches pin count. | LCSC lookup + pin/pad count |
