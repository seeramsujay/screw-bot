"""The two ToF-head boards: parts, nets and placement, defined once.

TOF-BASE (40 x 20 mm, 2 layers) sits flat on the chin bracket inside the tower's PCB tunnel, AS5600 under the
head shaft's diametric magnet. Board frame: x 0..40 = rover x 130..170 (x 20 = head axis), y 0..20 with
y = 0 on the rover's +y (N20 motor) side.  Height under the tower (board x 12..28): <= 5.8 mm above the board.

TOF-HEAD (14 x 18 mm, 2 layers) rides on the yoke's 12 deg face: VL53L5CX on the front at the board centre
(the optical centre the software assumes, 70 mm above the floor), JST-SH6 on the back at the bottom edge
(turned to face the side edge; the yoke has a side-open recess for it), 2x M1.6 holes in the top corners
matching the yoke.

Electrical choices and the SPICE result behind each (hardware/tof_head/spice/):
* I2C pull-ups 1 k to 3V3 on the base board only: Fm+ (1 MHz, the firmware's clock) needs t_r <= 120 ns;
  1 k gives 51 ns at 60 pF / 85 ns at 100 pF, 2.2 k fails at 100 pF (186 ns). VOL 0.30 V at 3.3 mA, inside the
  VL53L5CX's 0.4 V @ 4 mA. Remove/disable the MCU-side pull-ups.
* DRV8833 AISEN = 0.5 ohm -> 0.40 A current limit; VM bulk 22 uF + 100 nF; VCP 10 nF to VM; VINT 2.2 uF.
  Reversal sim: peak 0.47 A, VM stays 8.32..8.40 V.
* AP2112K-3.3 from the 5 V UBEC rail, 1 u + 10 u in and out; head: 4.7 u (AVDD) + 2x 100 n.
  Load-step sim (10 -> 130 mA): sensor pins >= 3.257 V (spec >= 3.0 V).
"""

R0603 = ("kicad", "Resistor_SMD", "R_0603_1608Metric")
C0603 = ("kicad", "Capacitor_SMD", "C_0603_1608Metric")
TWO = [("1", "p1"), ("2", "p2")]


def passive(mfr, mpn, prefix, fp, lcsc, desc):
    return dict(mfr=mfr, mpn=mpn, prefix=prefix, fp=fp, lcsc=lcsc, desc=desc, pins=TWO)


PARTS = {
    "R1K": passive("UNI-ROYAL", "0603WAF1001T5E", "R", R0603, "C21190", "RES 1k 1% 0603"),
    "R10K": passive("UNI-ROYAL", "0603WAF1002T5E", "R", R0603, "C25804", "RES 10k 1% 0603"),
    "R47K": passive("UNI-ROYAL", "0603WAF4702T5E", "R", R0603, "C25819", "RES 47k 1% 0603"),
    "R0R5": passive("UNI-ROYAL", "0805W8F500LT5E", "R", ("kicad", "Resistor_SMD", "R_0805_2012Metric"), None,
                    "RES 0.5 ohm 1% 1/8W 0805 (DRV8833 AISEN)"),
    "C100N": passive("Samsung Electro-Mechanics", "CL10B104KB8NNNC", "C", C0603, "C1591", "CAP 100nF 50V X7R 0603"),
    "C10N": passive("Samsung Electro-Mechanics", "CL10B103KB8NNNC", "C", C0603, "C57112", "CAP 10nF 50V X7R 0603"),
    "C1U": passive("Samsung Electro-Mechanics", "CL10A105KB8NNNC", "C", C0603, "C15849", "CAP 1uF 50V X5R 0603"),
    "C2U2": passive("Samsung Electro-Mechanics", "CL10A225KO8NNNC", "C", C0603, "C23630", "CAP 2.2uF 16V X5R 0603"),
    "C4U7": passive("Samsung Electro-Mechanics", "CL10A475KO8NNNC", "C", C0603, "C19666", "CAP 4.7uF 16V X5R 0603"),
    "C10U": passive("Samsung Electro-Mechanics", "CL21A106KAYNNNE", "C", ("kicad", "Capacitor_SMD", "C_0805_2012Metric"),
                    "C15850", "CAP 10uF 25V X5R 0805"),
    "C22U": passive("Samsung Electro-Mechanics", "CL31A226KAHNNNE", "C", ("kicad", "Capacitor_SMD", "C_1206_3216Metric"),
                    "C12891", "CAP 22uF 25V X5R 1206"),
    "AP2112K": dict(mfr="Diodes Incorporated", mpn="AP2112K-3.3TRG1", prefix="U", lcsc="C51118",
                    fp=("kicad", "Package_TO_SOT_SMD", "SOT-23-5"), desc="LDO 3.3V 600mA SOT-23-5",
                    pins=[("1", "VIN"), ("2", "GND"), ("3", "EN"), ("4", None), ("5", "VOUT")]),
    "AS5600": dict(mfr="ams OSRAM", mpn="AS5600-ASOM", prefix="U", lcsc="C499485",
                   fp=("kicad", "Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm"), desc="12-bit magnetic rotary encoder SOIC-8",
                   pins=[("1", "VDD5V"), ("2", "VDD3V3"), ("3", None), ("4", "GND"), ("5", None), ("6", "SDA"),
                         ("7", "SCL"), ("8", "DIR")]),
    "DRV8833": dict(mfr="Texas Instruments", mpn="DRV8833PWPR", prefix="U", lcsc="C50506",
                    fp=("kicad", "Package_SO", "HTSSOP-16-1EP_4.4x5mm_P0.65mm_EP3.4x5mm"),
                    desc="Dual H-bridge motor driver 1.5A HTSSOP-16",
                    pins=[("1", "NSLEEP"), ("2", "AOUT1"), ("3", "AISEN"), ("4", "AOUT2"), ("5", "BOUT2"),
                          ("6", "BISEN"), ("7", "BOUT1"), ("8", "NFAULT"), ("9", "BIN1"), ("10", "BIN2"),
                          ("11", "VCP"), ("12", "VM"), ("13", "GND"), ("14", "VINT"), ("15", "AIN2"),
                          ("16", "AIN1"), ("17", "GND")]),
    "VL53L5CX": dict(mfr="STMicroelectronics", mpn="VL53L5CXV0GC/1", prefix="U", lcsc=None, fp=("vl53l5cx",),
                     desc="8x8 multizone ToF sensor LGA16 6.4x3.0",
                     pins=[("A1", "I2C_RST"), ("A2", "GND"), ("A3", "INT"), ("A4", "IOVDD"), ("A5", "LPN"),
                           ("A6", "GND"), ("A7", "GND"), ("B1", "AVDD"), ("B4", "GND"), ("B7", "AVDD"),
                           ("C1", "GND"), ("C2", "GPIO1"), ("C3", "SDA"), ("C4", "SCL"), ("C5", None),
                           ("C6", "GND"), ("C7", "GND")]),
    "TP": dict(mfr="Test point", mpn="TESTPOINT-PAD-1.0", prefix="TP", lcsc=None,
               fp=("kicad", "TestPoint", "TestPoint_Pad_D1.0mm"), desc="Test pad 1.0 mm", pins=[("1", "TP")]),
}
for n in (2, 6, 10):
    PARTS[f"JSH{n}"] = dict(mfr="JST", mpn=f"SM{n:02d}B-SRSS-TB(LF)(SN)", prefix="J", lcsc=None,
                            fp=("kicad", "Connector_JST", f"JST_SH_SM{n:02d}B-SRSS-TB_1x{n:02d}-1MP_P1.00mm_Horizontal"),
                            desc=f"JST SH {n}-pin 1.0mm right-angle SMD",
                            pins=[(str(i), f"P{i}") for i in range(1, n + 1)] )   # MP1/MP2 fitting nails: footprint-only pads


def I(name, part, **nets):  # noqa: E743 - instance
    return dict(name=name, part=part, nets=nets)


def C(name, part, a, b="GND"):
    return I(name, part, p1=a, p2=b)


BASE = dict(
    title="TOF-BASE: DRV8833 head motor driver, AS5600 head encoder, 3V3 LDO, I2C pull-ups",
    size=(40.0, 20.0),
    instances=[
        I("u_drv", "DRV8833", NSLEEP="NSLEEP", AOUT1="MOT_A", AOUT2="MOT_B", AISEN="ISENSE", BISEN="GND",
          NFAULT="NFAULT", BIN1="GND", BIN2="GND", VCP="VCP", VM="VMOT", GND="GND", VINT="VINT", AIN1="IN1", AIN2="IN2"),
        C("r_sense", "R0R5", "ISENSE"),
        C("c_vcp", "C10N", "VCP", "VMOT"),
        C("c_vint", "C2U2", "VINT"),
        C("c_vm_bulk", "C22U", "VMOT"),
        C("c_vm_hf", "C100N", "VMOT"),
        C("r_nsleep", "R10K", "V3V3", "NSLEEP"),
        C("r_fault", "R10K", "V3V3", "NFAULT"),
        I("tp_fault", "TP", TP="NFAULT"),
        I("u_enc", "AS5600", VDD5V="V3V3", VDD3V3="V3V3", GND="GND", SDA="SDA", SCL="SCL", DIR="GND"),
        C("c_enc_hf", "C100N", "V3V3"),
        C("c_enc_bulk", "C1U", "V3V3"),
        I("u_ldo", "AP2112K", VIN="V5", EN="V5", GND="GND", VOUT="V3V3"),
        C("c_ldo_in", "C1U", "V5"),
        C("c_ldo_in_bulk", "C10U", "V5"),
        C("c_ldo_out", "C1U", "V3V3"),
        C("c_ldo_out_bulk", "C10U", "V3V3"),
        C("r_sda", "R1K", "V3V3", "SDA"),
        C("r_scl", "R1K", "V3V3", "SCL"),
        I("j_mcu", "JSH10", P1="VMOT", P2="GND", P3="V5", P4="GND", P5="SDA", P6="SCL", P7="IN1", P8="IN2",
          P9="LPN", P10="INT"),
        I("j_head", "JSH6", P1="V3V3", P2="GND", P3="SDA", P4="SCL", P5="LPN", P6="INT"),
        I("j_motor", "JSH2", P1="MOT_A", P2="MOT_B"),
    ],
    # instance -> (x, y, rotation deg, side)
    # JST SH horizontal footprints have their pads at the rear (-y) and the mating face at +y; in KiCad's
    # Y-down frame +90 deg turns that face to +x. Courtyards: SH10 13.3 x 6.05, SH6 9.3, SH2 5.3 long.
    place={
        "u_enc": (20.0, 10.0, 0, "F"), "c_enc_hf": (20.0, 13.9, 0, "F"), "c_enc_bulk": (16.6, 13.9, 0, "F"),
        "r_sda": (14.6, 5.4, 90, "F"), "r_scl": (16.4, 5.4, 90, "F"),
        "j_mcu": (3.05, 10.0, 270, "F"),                       # mating face on the rear edge (toward the rover)
        "u_ldo": (10.0, 15.5, 0, "F"), "c_ldo_in": (8.6, 11.6, 90, "F"), "c_ldo_out": (11.4, 11.6, 90, "F"),
        "c_ldo_in_bulk": (8.2, 18.6, 0, "F"), "c_ldo_out_bulk": (12.0, 18.6, 0, "F"),
        # DRV8833 rotated 90: top row (L->R) AIN1 AIN2 VINT GND VM VCP BIN2 BIN1, bottom row nSLEEP AOUT1 AISEN
        # AOUT2 BOUT2 BISEN BOUT1 nFAULT; outputs face the motor connector, supply pins face the caps above
        "u_drv": (30.0, 10.0, 90, "F"),
        "c_vint": (27.6, 4.6, 90, "F"), "c_vm_hf": (29.2, 4.6, 90, "F"), "c_vcp": (30.8, 4.6, 90, "F"),
        "c_vm_bulk": (29.4, 1.6, 0, "F"),
        "r_nsleep": (27.0, 15.6, 90, "F"), "r_sense": (29.0, 15.6, 270, "F"), "r_fault": (32.4, 15.6, 90, "F"),
        "tp_fault": (31.0, 18.3, 0, "F"),
        "j_head": (36.95, 5.8, 90, "F"), "j_motor": (36.95, 16.4, 90, "F"),   # mating faces on the front edge
    },
    holes=[],
    keepouts=[],          # (x0, y0, x1, y1): F.Cu: no vias, no pour
)

HEAD = dict(
    title="TOF-HEAD: VL53L5CX on the rotating yoke, JST-SH6 to the base board",
    size=(14.0, 18.0),
    instances=[
        I("u_tof", "VL53L5CX", I2C_RST="I2C_RST", GND="GND", INT="INT", IOVDD="V3V3", LPN="LPN", AVDD="V3V3",
          GPIO1="GPIO1", SDA="SDA", SCL="SCL"),
        C("c_avdd", "C4U7", "V3V3"),
        C("c_avdd_hf", "C100N", "V3V3"),
        C("c_iovdd", "C100N", "V3V3"),
        C("r_rst", "R47K", "I2C_RST", "GND"),
        C("r_int", "R47K", "V3V3", "INT"),
        C("r_lpn", "R47K", "V3V3", "LPN"),
        C("r_gpio1", "R47K", "V3V3", "GPIO1"),
        I("j_base", "JSH6", P1="V3V3", P2="GND", P3="SDA", P4="SCL", P5="LPN", P6="INT"),
    ],
    place={
        "u_tof": (7.0, 9.0, 0, "F"),
        "c_avdd": (2.0, 9.0, 90, "F"), "c_avdd_hf": (12.0, 9.0, 90, "F"), "c_iovdd": (7.0, 11.7, 0, "F"),
        "r_rst": (10.1, 11.7, 0, "F"), "r_int": (3.9, 11.7, 0, "F"), "r_lpn": (3.9, 13.4, 0, "F"),
        "r_gpio1": (10.1, 13.4, 0, "F"),
        # on the back, turned so the mating face is flush with the +x edge (the cable leaves sideways, above
        # the yoke hub, into the service loop); the yoke recess matches (cad: CONN_U0..U1, CONN_V)
        "j_base": (10.95, 13.0, 270, "B"),
    },
    holes=[(1.6, 1.6, 1.7), (12.4, 1.6, 1.7)],         # M1.6 clearance, matching the yoke
    keepouts=[(3.8, 7.5, 10.2, 10.5)],                  # VL53L5CX body: ST "no vias / structures under the sensor"
)

BOARDS = {"base": BASE, "head": HEAD}
