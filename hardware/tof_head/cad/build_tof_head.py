"""Rotating ToF head for Screw-Bot, built through the cadagent B-Rep engine.

Every printed part is a TaskPlan of `apply_step(base)` functions executed by cadagent's
cad_pi orchestrator (incremental .brep kernel, Tier 1 topology/watertight gate, Tier 2
boolean-delta + bbox gate; Tier 3 critic in mock-VRAM mode). The script then checks the
mechanism as a whole:

  * the rotating parts (yoke, gear, head PCB, shaft, magnet cup) against everything static
    (chin bracket, N20 motor, base PCB, the rover's floor pan, drum and deck) at every head
    angle from -135 to +135 deg;
  * every VL53L5CX zone ray (4x4 zones, 7x7 sub-rays across the 45 deg field of view) cast
    against the hardware: nothing may block the sensor's view;
  * gear centre distance, the 98 mm height cap and ground clearance;
  * mass properties of the rotating assembly (cadagent physics) -> motor torque needed for
    the 180 deg/s sweep reversals.

Run (from the cadagent engine environment):
    cd ~/my_private_projects/cadagent/engine
    uv run --no-sync python <screw-bot>/hardware/tof_head/cad/build_tof_head.py

Frame: rover frame, X forward, Y left, Z up, origin on the floor under the rover centre, mm.
The chassis numbers come from hardware/cad/chassis_and_sorter.scad (X_rover = 140 - x_scad).
"""

from __future__ import annotations

import asyncio
import json
import math
import shutil
from pathlib import Path

import cadquery as cq
import numpy as np

from cad_pi.executor import CadCoderExecutor
from cad_pi.kernel import BRepKernel
from cad_pi.models import OperationType as Op
from cad_pi.models import TaskPlan, TaskStep
from cad_pi.pipeline import VerificationPipeline
from cad_pi.state_orchestrator import BRepStateOrchestrator
from cad_pi.vram_manager import VramManager

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"

# ------------------------------------------------------------------ parameters (mm)
P = dict(
    # rover (from chassis_and_sorter.scad)
    PAN_TOP=14.0, PAN_BOTTOM=6.0, PAN_FRONT=140.0, ROVER_W=240.0, ROVER_H_CAP=98.0, DECK_FRONT=65.0,
    DRUM_X=98.0, DRUM_Z=41.0, DRUM_R=35.0, DRUM_W=180.0,
    # head axis (software: ToFGeometry.mount_x_m = 0.150, mount_height_m = 0.070, tilt 12 deg)
    AX=150.0, AY=0.0, OPTIC_Z=70.0, TILT_DEG=12.0,
    # chin plate
    CH_X0=128.0, CH_X1=172.0, CH_HW=28.0, CH_T=4.0, CH_R=4.0, M3_X=134.0, M3_Y=20.0, M3_D=3.4,
    # bearing tower (2x 683ZZ: 3 x 7 x 3) with a tunnel for the base PCB under it
    TW_X0=142.0, TW_X1=158.0, TW_HW=15.0, TW_TOP=37.0,
    TUN_HW=10.2, TUN_TOP=25.4, BRG_D=7.05, BRG_H=3.2, LIP_D=5.0, SHAFT_CLR=3.4,
    # N20 gear motor (12 x 10 x 24 body, gearbox face at the top, 3 mm D shaft x 10)
    MOT_Y=18.0, MOT_LX=12.0, MOT_LY=10.0, MOT_TOP=34.0, MOT_LEN=24.0, MOT_WALL=1.6, MOT_PLATE=2.0,
    MOT_HOLE_PITCH=9.0,
    # gears: module 1, 10T pinion (x=+0.45) / 26T head gear (x=-0.45): V-zero, centre distance 18
    MOD=1.0, Z1=10, Z2=26, X1=0.45, X2=-0.45, PA_DEG=20.0, BACKLASH=0.10, GEAR_Z0=38.0, GEAR_H=5.0,
    # yoke + head PCB (14 x 18 x 1.0) on a face tilted 12 deg down, optical centre at z 70
    HUB_R=4.5, HUB_TOP=60.0, BLK_X0=-4.0, BLK_X1=2.0, BLK_HW=7.0, BLK_Z0=58.0, BLK_Z1=82.0,
    HPCB_W=14.0, HPCB_H=18.0, HPCB_T=1.0, M16_D=1.4,
    # JST SH6 on the PCB back, turned to face the +y edge (pcb/boards.py j_base): body 6.05 x 9.3 centred
    # 4 mm right of / 4 mm below the PCB centre. Recess open through the block's +y side for the cable.
    CONN_U0=0.7, CONN_U1=9.0, CONN_V=-4.0, CONN_LEN=10.0, CONN_D=3.4,
    SETSCREW_D=1.8,
    # shaft + magnet cup (6 x 2.5 diametric magnet over the AS5600)
    SHAFT_D=3.0, SHAFT_Z0=22.4, SHAFT_Z1=59.0, CUP_D=8.0, MAG_D=6.1, MAG_H=2.5, CUP_Z0=22.4, CUP_Z1=25.0,
    # base PCB (40 x 20 x 1.6) under the tower, AS5600 (SOIC-8, 1.75 tall) on the shaft axis
    BPCB_X0=130.0, BPCB_X1=170.0, BPCB_HW=10.0, BPCB_T=1.6, AS_H=1.75,
)
P["CD"] = P["MOD"] * (P["Z1"] + P["Z2"]) / 2.0          # 18.0
P["MOT_X"] = P["AX"]
assert abs(P["CD"] - P["MOT_Y"]) < 1e-9, "motor must sit on the gear centre distance"


# ------------------------------------------------------------------ involute gear outline
def involute_gear(z: int, m: float, x: float, pa_deg: float, backlash: float, n_flank: int = 8) -> list:
    """Closed outline of a profile-shifted involute spur gear (points in mm, CCW)."""
    a = math.radians(pa_deg)
    rp = m * z / 2.0
    rb = rp * math.cos(a)
    ra = rp + m * (1.0 + x)
    rf = rp - m * (1.25 - x)
    inv = lambda t: math.tan(t) - t
    # half tooth angle on the pitch circle (thickness grows with +x, thinned by half the backlash)
    s_half = (m * (math.pi / 2.0 + 2.0 * x * math.tan(a)) - backlash / 2.0) / 2.0
    psi = s_half / rp

    def theta(r):  # half-angle of the tooth at radius r
        ar = math.acos(min(1.0, rb / r))
        return psi + inv(a) - inv(ar)

    r0 = max(rb, rf)
    radii = [r0 + (ra - r0) * i / n_flank for i in range(n_flank + 1)]
    pts = []
    for k in range(z):
        c = 2.0 * math.pi * k / z
        th0 = theta(r0)
        if rf < rb:
            pts.append((rf * math.cos(c - th0), rf * math.sin(c - th0)))
        for r in radii:                                   # right flank, root -> tip
            t = c - theta(r)
            pts.append((r * math.cos(t), r * math.sin(t)))
        tt = theta(ra)
        for i in range(1, 3):                             # tip land
            t = c - tt + 2 * tt * i / 3
            pts.append((ra * math.cos(t), ra * math.sin(t)))
        for r in reversed(radii):                         # left flank, tip -> root
            t = c + theta(r)
            pts.append((r * math.cos(t), r * math.sin(t)))
        if rf < rb:
            pts.append((rf * math.cos(c + th0), rf * math.sin(c + th0)))
        # root land to the next tooth
        c2 = 2.0 * math.pi * (k + 1) / z
        a0, a1 = c + theta(r0), c2 - theta(r0)
        for i in range(1, 3):
            t = a0 + (a1 - a0) * i / 3
            pts.append((rf * math.cos(t), rf * math.sin(t)))
    return [(round(px, 5), round(py, 5)) for px, py in pts]


GEAR2 = involute_gear(P["Z2"], P["MOD"], P["X2"], P["PA_DEG"], P["BACKLASH"])
GEAR1 = involute_gear(P["Z1"], P["MOD"], P["X1"], P["PA_DEG"], P["BACKLASH"])
RA2 = P["MOD"] * (P["Z2"] / 2 + 1 + P["X2"])
RA1 = P["MOD"] * (P["Z1"] / 2 + 1 + P["X1"])
ext = lambda pts, i: max(q[i] for q in pts) - min(q[i] for q in pts)   # outline extents (odd tooth counts
G1X, G1Y, G2X, G2Y = ext(GEAR1, 0), ext(GEAR1, 1), ext(GEAR2, 0), ext(GEAR2, 1)  # don't reach OD on every axis)

PRE = ("import math\nimport cadquery as cq\nP = %r\nGEAR1 = %r\nGEAR2 = %r\n\n" % (P, GEAR1, GEAR2) + """
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))

def cyl(r, h, x, y, z, d=(0, 0, 1)):
    return cq.Workplane('XY').newObject([cq.Solid.makeCylinder(r, h, cq.Vector(x, y, z), cq.Vector(*d))])

def tilt_normal():
    t = math.radians(P['TILT_DEG'])
    return (math.cos(t), 0.0, -math.sin(t))
""")


def step(code: str) -> str:
    return PRE + "def apply_step(base):\n" + "\n".join("    " + ln for ln in code.strip().splitlines()) + "\n"


AX, AY = P["AX"], P["AY"]
CW = P["CH_X1"] - P["CH_X0"]
# expected bounding boxes are worked out from the parameters, independently of the step code
CHIN = [
    ("Chin plate", Op.CREATE, [CW, 2 * P["CH_HW"], P["CH_T"]],
     "44 x 56 x 4 plate on the floor pan, overlapping it by 12 mm",
     step("return box(P['CH_X0'], P['CH_X1'], -P['CH_HW'], P['CH_HW'], P['PAN_TOP'], P['PAN_TOP'] + P['CH_T'])")),
    ("Plate corner radii", Op.FILLET, [CW, 2 * P["CH_HW"], P["CH_T"]],
     "R4 vertical edges",
     step("return base.edges('|Z').fillet(P['CH_R'])")),
    ("Bearing tower", Op.ADD, [CW, 2 * P["CH_HW"], P["TW_TOP"] - P["PAN_TOP"]],
     "16 x 30 tower up to z 37 on the head axis",
     step("return base.union(box(P['TW_X0'], P['TW_X1'], -P['TW_HW'], P['TW_HW'], P['PAN_TOP'] + P['CH_T'], P['TW_TOP']))")),
    ("N20 motor box", Op.ADD, [CW, 2 * P["CH_HW"], P["TW_TOP"] - (P["MOT_TOP"] - P["MOT_LEN"])],
     "1.6 mm walls round the N20 at y 18, from z 10 (below the plate) to the 2 mm top plate at z 36",
     step("""
w = P['MOT_WALL']
x0, x1 = P['MOT_X'] - P['MOT_LX'] / 2 - w, P['MOT_X'] + P['MOT_LX'] / 2 + w
y0, y1 = P['MOT_Y'] - P['MOT_LY'] / 2 - w, P['MOT_Y'] + P['MOT_LY'] / 2 + w
return base.union(box(x0, x1, y0, y1, P['MOT_TOP'] - P['MOT_LEN'], P['MOT_TOP'] + P['MOT_PLATE']))""")),
    ("PCB tunnel", Op.CUT, [CW, 2 * P["CH_HW"], P["TW_TOP"] - (P["MOT_TOP"] - P["MOT_LEN"])],
     "tunnel through the tower base for the 20 mm base PCB (slides in along X)",
     step("return base.cut(box(P['TW_X0'] - 1, P['TW_X1'] + 1, -P['TUN_HW'], P['TUN_HW'], P['PAN_TOP'] + P['CH_T'], P['TUN_TOP']))")),
    ("Bearing seats", Op.CUT, [CW, 2 * P["CH_HW"], P["TW_TOP"] - (P["MOT_TOP"] - P["MOT_LEN"])],
     "two 683ZZ seats (7.05 bore) with a 5 mm lip between them, 3.4 shaft clearance",
     step("""
z0, z1 = P['TUN_TOP'], P['TW_TOP']
out = base.cut(cyl(P['BRG_D'] / 2, P['BRG_H'], P['AX'], P['AY'], z0))
out = out.cut(cyl(P['BRG_D'] / 2, P['BRG_H'], P['AX'], P['AY'], z1 - P['BRG_H']))
out = out.cut(cyl(P['LIP_D'] / 2, z1 - z0, P['AX'], P['AY'], z0))
return out.cut(cyl(P['SHAFT_CLR'] / 2, z1 - z0 + 2, P['AX'], P['AY'], z0 - 1))""")),
    ("Motor cavity + mounting", Op.CUT, [CW, 2 * P["CH_HW"], P["TW_TOP"] - (P["MOT_TOP"] - P["MOT_LEN"])],
     "12.4 x 10.4 cavity open at the bottom, 4 mm shaft hole and 2x M1.6 gearbox screws in the top plate",
     step("""
cx, cy = P['MOT_X'], P['MOT_Y']
out = base.cut(box(cx - P['MOT_LX'] / 2 - 0.2, cx + P['MOT_LX'] / 2 + 0.2, cy - P['MOT_LY'] / 2 - 0.2, cy + P['MOT_LY'] / 2 + 0.2,
                   P['MOT_TOP'] - P['MOT_LEN'] - 1, P['MOT_TOP']))
out = out.cut(cyl(2.0, P['MOT_PLATE'] + 2, cx, cy, P['MOT_TOP'] - 1))
for s in (-1, 1):
    out = out.cut(cyl(0.9, P['MOT_PLATE'] + 2, cx + s * P['MOT_HOLE_PITCH'] / 2, cy, P['MOT_TOP'] - 1))
return out""")),
    ("M3 mounting holes", Op.CUT, [CW, 2 * P["CH_HW"], P["TW_TOP"] - (P["MOT_TOP"] - P["MOT_LEN"])],
     "2x M3 clearance holes through the overlap with the floor pan",
     step("""
out = base
for s in (-1, 1):
    out = out.cut(cyl(P['M3_D'] / 2, 10, P['M3_X'], s * P['M3_Y'], P['PAN_TOP'] - 2))
return out""")),
]

YOKE_H = P["BLK_Z1"] - P["GEAR_Z0"]
YOKE = [
    ("Head gear 26T m1 x-0.45", Op.CREATE, [G2X, G2Y, P["GEAR_H"]],
     f"involute spur gear, OD {2 * RA2:.2f}, 5 mm face, on the head axis at z 38",
     step("return cq.Workplane('XY').polyline(GEAR2).close().extrude(P['GEAR_H']).translate((P['AX'], P['AY'], P['GEAR_Z0']))")),
    ("Hub", Op.ADD, [G2X, G2Y, P["HUB_TOP"] - P["GEAR_Z0"]],
     "R4.5 hub from the gear to z 60",
     step("return base.union(cyl(P['HUB_R'], P['HUB_TOP'] - P['GEAR_Z0'], P['AX'], P['AY'], P['GEAR_Z0']))")),
    ("Head block", Op.ADD, [G2X, G2Y, YOKE_H],
     "6 x 14 x 24 block carrying the head PCB, optical centre at z 70",
     step("return base.union(box(P['AX'] + P['BLK_X0'], P['AX'] + P['BLK_X1'] + 3, -P['BLK_HW'], P['BLK_HW'], P['BLK_Z0'], P['BLK_Z1']))")),
    ("12 deg PCB face", Op.CUT, [G2X, G2Y, YOKE_H],
     "front face tilted 12 deg down through (x 152, z 70): the sensor looks 12 deg below horizontal",
     step("""
n = tilt_normal()
o = cq.Vector(P['AX'] + P['BLK_X1'], P['AY'], P['OPTIC_Z'])
cutter = (cq.Workplane(cq.Plane(origin=o, xDir=(0, 1, 0), normal=n)).rect(60, 60).extrude(20))
# only the head block's height band: an unbounded half-space would also shave the gear and hub
band = box(P['AX'] - 30, P['AX'] + 30, -30, 30, P['BLK_Z0'], P['BLK_Z1'] + 5)
return base.cut(cutter.intersect(band))""")),
    ("Connector recess + screw holes", Op.CUT, [G2X, G2Y, YOKE_H],
     "side-opening recess for the JST-SH6 on the PCB back, 2x M1.6 holes along the face normal",
     step("""
n = tilt_normal()
t = math.radians(P['TILT_DEG'])
up = cq.Vector(math.sin(t), 0.0, math.cos(t))           # in-plane 'up' on the tilted face
o = cq.Vector(P['AX'] + P['BLK_X1'], P['AY'], P['OPTIC_Z'])
pl = cq.Plane(origin=o, xDir=(0, 1, 0), normal=n)        # local x = rover y, local y = up the face
cw = P['CONN_U1'] - P['CONN_U0']
out = base.cut(cq.Workplane(pl).center(P['CONN_U0'] + cw / 2, P['CONN_V']).rect(cw, P['CONN_LEN']).extrude(-P['CONN_D']))
for sy in (-1, 1):
    c = o + up * (P['HPCB_H'] / 2 - 1.6) + cq.Vector(0, sy * (P['HPCB_W'] / 2 - 1.6), 0)
    out = out.cut(cq.Workplane(cq.Plane(origin=c, xDir=(0, 1, 0), normal=n)).circle(P['M16_D'] / 2).extrude(-5))
return out""")),
    ("Shaft bore + set screw", Op.CUT, [G2X, G2Y, YOKE_H],
     "3.0 press bore from the gear to the hub top, M2 radial set screw through the gear hub",
     step("""
out = base.cut(cyl(P['SHAFT_D'] / 2, P['HUB_TOP'] - P['GEAR_Z0'] + 1, P['AX'], P['AY'], P['GEAR_Z0'] - 0.5))
return out.cut(cyl(P['SETSCREW_D'] / 2, P['HUB_R'] + 1, P['AX'], P['AY'], P['GEAR_Z0'] + P['GEAR_H'] + 3, d=(-1, 0, 0)))""")),
]

PINION = [
    ("Pinion 10T m1 x+0.45", Op.CREATE, [G1X, G1Y, P["GEAR_H"]],
     f"profile-shifted involute pinion, OD {2 * RA1:.2f}, on the N20 shaft",
     step("return cq.Workplane('XY').polyline(GEAR1).close().extrude(P['GEAR_H']).translate((P['MOT_X'], P['MOT_Y'], P['GEAR_Z0']))")),
    ("D bore", Op.CUT, [G1X, G1Y, P["GEAR_H"]],
     "3 mm D bore (2.5 mm across the flat) for the N20 shaft",
     step("""
d = cyl(1.5, P['GEAR_H'] + 2, P['MOT_X'], P['MOT_Y'], P['GEAR_Z0'] - 1)
flat = box(P['MOT_X'] - 2, P['MOT_X'] + 2, P['MOT_Y'] + 1.0, P['MOT_Y'] + 2, P['GEAR_Z0'] - 1, P['GEAR_Z0'] + P['GEAR_H'] + 1)
return base.cut(d.cut(flat))""")),
]

CUP = [
    ("Magnet cup", Op.CREATE, [P["CUP_D"], P["CUP_D"], P["CUP_Z1"] - P["CUP_Z0"]],
     "8 mm cup on the shaft bottom, below the lower bearing",
     step("return cyl(P['CUP_D'] / 2, P['CUP_Z1'] - P['CUP_Z0'], P['AX'], P['AY'], P['CUP_Z0'])")),
    ("Magnet pocket + shaft bore", Op.CUT, [P["CUP_D"], P["CUP_D"], P["CUP_Z1"] - P["CUP_Z0"]],
     "6.1 x 2.5 magnet pocket opening down, 3 mm shaft bore from the top",
     step("""
out = base.cut(cyl(P['MAG_D'] / 2, P['MAG_H'], P['AX'], P['AY'], P['CUP_Z0'] - 0.01))
return out.cut(cyl(P['SHAFT_D'] / 2, 1.0, P['AX'], P['AY'], P['CUP_Z1'] - 0.99))""")),
]


class ScriptedExecutor(CadCoderExecutor):
    """Returns the hand-written apply_step code instead of querying CAD-Coder."""

    def __init__(self, codes):
        super().__init__(mock_vram=True)
        self.codes = codes

    async def generate_step_code(self, step, manifest, critique=None):
        return self.codes[step.step_index]


async def build_part(name: str, spec) -> dict:
    kernel = BRepKernel(work_dir=f"/dev/shm/cad_tof_head_{name}")
    vram = VramManager(mock_vram=True)
    orch = BRepStateOrchestrator(vram_manager=vram, kernel=kernel,
                                 executor=ScriptedExecutor({i: s[4] for i, s in enumerate(spec)}),
                                 pipeline=VerificationPipeline(kernel=kernel, vram_manager=vram),
                                 exports_dir=str(OUT / "_tmp"))
    plan = TaskPlan(design_intent=f"screw-bot ToF head {name}",
                    steps=[TaskStep(step_index=i, description=s[0], operation_type=s[1],
                                    expected_bbox_mm=s[2], exact_spec=s[3]) for i, s in enumerate(spec)])
    orch.set_plan(plan)
    ok = await orch.execute_plan_autonomous()
    for s in plan.steps:
        print(f"  [{name}] step {s.step_index} {s.description:<32} {s.status.value}"
              + (f"  !! {s.last_critique}" if s.last_critique else ""))
    if not ok:
        raise SystemExit(f"{name}: plan failed verification")
    stl, stp, brp = orch.export()
    for src, ext in ((stl, "stl"), (stp, "step"), (brp, "brep")):
        shutil.move(src, OUT / f"tof_{name}.{ext}")
    m = orch.manifest
    print(f"  [{name}] OK bbox={[round(v, 2) for v in m.bbox_extents_mm]} vol={m.volume_mm3:,.0f} mm3 faces={m.total_faces}")
    return dict(bbox=[round(v, 2) for v in m.bbox_extents_mm], volume_mm3=round(m.volume_mm3, 1), faces=m.total_faces)


# ------------------------------------------------------------------ reference geometry (not printed)
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def cyl(r, h, x, y, z, d=(0, 0, 1)):
    return cq.Workplane("XY").newObject([cq.Solid.makeCylinder(r, h, cq.Vector(x, y, z), cq.Vector(*d))])


def head_frame_vectors():
    t = math.radians(P["TILT_DEG"])
    n = cq.Vector(math.cos(t), 0.0, -math.sin(t))      # sensor boresight at head angle 0
    up = cq.Vector(math.sin(t), 0.0, math.cos(t))
    o = cq.Vector(AX + P["BLK_X1"], AY, P["OPTIC_Z"])  # PCB back face centre
    return n, up, o


def head_pcb_and_sensor():
    """Head PCB (14 x 18 x 1.0) on the tilted face and the VL53L5CX (6.4 x 3.0 x 1.5) on its front."""
    n, up, o = head_frame_vectors()
    pl = cq.Plane(origin=o, xDir=(0, 1, 0), normal=n)
    pcb = cq.Workplane(pl).rect(P["HPCB_W"], P["HPCB_H"]).extrude(P["HPCB_T"])
    pl2 = cq.Plane(origin=o + n * P["HPCB_T"], xDir=(0, 1, 0), normal=n)
    sensor = cq.Workplane(pl2).rect(6.4, 3.0).extrude(1.5)
    optic = o + n * (P["HPCB_T"] + 1.5)
    return pcb, sensor, optic


def static_refs():
    """Rover structure near the head, the N20, the base PCB and the AS5600 (envelopes)."""
    pan = box(-140, P["PAN_FRONT"], -P["ROVER_W"] / 2, P["ROVER_W"] / 2, P["PAN_BOTTOM"], P["PAN_TOP"])
    drum = cyl(P["DRUM_R"], P["DRUM_W"], P["DRUM_X"], -P["DRUM_W"] / 2, P["DRUM_Z"], d=(0, 1, 0))
    deck = box(-140, P["DECK_FRONT"], -P["ROVER_W"] / 2, P["ROVER_W"] / 2, 95 - 3, 95)
    mot = box(P["MOT_X"] - 6, P["MOT_X"] + 6, P["MOT_Y"] - 5, P["MOT_Y"] + 5, P["MOT_TOP"] - P["MOT_LEN"], P["MOT_TOP"])
    mshaft = cyl(1.5, 10, P["MOT_X"], P["MOT_Y"], P["MOT_TOP"])
    bpcb = box(P["BPCB_X0"], P["BPCB_X1"], -P["BPCB_HW"], P["BPCB_HW"], P["PAN_TOP"] + P["CH_T"], P["PAN_TOP"] + P["CH_T"] + P["BPCB_T"])
    z_as = P["PAN_TOP"] + P["CH_T"] + P["BPCB_T"]
    as5600 = box(AX - 2.45, AX + 2.45, AY - 3.0, AY + 3.0, z_as, z_as + P["AS_H"])
    return dict(floor_pan=pan, drum=drum, deck=deck, n20_motor=mot, n20_shaft=mshaft, base_pcb=bpcb, as5600=as5600)


def rotating_set(yoke, cup):
    pcb, sensor, _ = head_pcb_and_sensor()
    shaft = cyl(P["SHAFT_D"] / 2, P["SHAFT_Z1"] - P["SHAFT_Z0"], AX, AY, P["SHAFT_Z0"])
    magnet = cyl(3.0, P["MAG_H"], AX, AY, P["CUP_Z0"])
    return dict(yoke=yoke, head_pcb=pcb, vl53l5cx=sensor, shaft=shaft, magnet_cup=cup, magnet=magnet)


def rot(wp, deg):
    return wp.rotate((AX, AY, 0), (AX, AY, 1), deg)


def vol(shape) -> float:
    try:
        return float(shape.val().Volume()) if hasattr(shape, "val") else float(shape.Volume())
    except Exception:  # noqa: BLE001 - empty intersection
        return 0.0


# ------------------------------------------------------------------ checks
def check_interference(static: dict, rotating: dict, step_deg: float = 5.0) -> dict:
    """Intersection volume between every rotating and every static solid over the sweep.
    The pinion/gear pair is excluded (they mesh by design); the shaft passes through bearing
    seats and is checked against the chin only by clearance (3.4 bore vs 3.0 shaft)."""
    worst = {}
    angles = np.arange(-135.0, 135.0 + 1e-9, step_deg)
    for a in angles:
        for rn, r in rotating.items():
            rr = rot(r, a)
            for sn, s in static.items():
                if (rn, sn) in (("shaft", "chin"),):
                    continue
                v = vol(rr.intersect(s))
                if v > 1e-3:
                    key = f"{rn} x {sn}"
                    worst[key] = max(worst.get(key, 0.0), round(v, 3))
    return dict(angles=len(angles), collisions=worst)


def clearance_min(static: dict, yoke_gear_r: float) -> dict:
    """Radial clearance of the sweep envelope (max radius of rotating parts) to the drum and pan."""
    gx = AX - yoke_gear_r
    z = P["GEAR_Z0"]
    drum_front = P["DRUM_X"] + math.sqrt(max(0.0, P["DRUM_R"] ** 2 - (z - P["DRUM_Z"]) ** 2))
    return dict(head_gear_to_drum_mm=round(gx - drum_front, 2))


def tri_mesh(shapes) -> np.ndarray:
    """(N, 3, 3) triangles of a list of CadQuery shapes."""
    tris = []
    for s in shapes:
        sh = s.val() if hasattr(s, "val") else s
        vs, fs = sh.tessellate(0.1, 0.3)
        v = np.array([[p.x, p.y, p.z] for p in vs])
        tris.append(v[np.array(fs)])
    return np.concatenate(tris, axis=0)


def ray_hits(origins: np.ndarray, dirs: np.ndarray, tris: np.ndarray, tmax: float) -> np.ndarray:
    """Moller-Trumbore, vectorised over triangles; returns nearest hit distance per ray (inf = clear)."""
    v0, v1, v2 = tris[:, 0], tris[:, 1], tris[:, 2]
    e1, e2 = v1 - v0, v2 - v0
    out = np.full(len(origins), np.inf)
    for i, (o, d) in enumerate(zip(origins, dirs)):
        p = np.cross(d, e2)
        det = np.einsum("ij,ij->i", e1, p)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        tv = o - v0
        u = np.einsum("ij,ij->i", tv, p) * inv
        q = np.cross(tv, e1)
        v = (q @ d) * inv
        t = np.einsum("ij,ij->i", e2, q) * inv
        hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6) & (t < tmax)
        if hit.any():
            out[i] = t[hit].min()
    return out


def zone_rays(head_deg: float, sub: int):
    """Sub-rays of every VL53L5CX zone at one head angle, in ToFGeometry's physical zone order
    (row-major, row 0 = top, col 0 = left as seen from behind the sensor, no flips)."""
    g, fov = 4, 45.0
    pitch = math.radians(fov / g)
    t, ar = math.radians(P["TILT_DEG"]), math.radians(head_deg)
    _, _, optic = head_pcb_and_sensor()
    o = np.array([AX + (optic.x - AX) * math.cos(ar), AY + (optic.x - AX) * math.sin(ar), optic.z])
    origins, dirs, zone = [], [], []
    for k in range(g * g):
        r, c = divmod(k, g)
        for i in range(sub):
            for j in range(sub):
                v = ((g - 1) / 2.0 - r) * pitch + pitch * ((i + 0.5) / sub - 0.5)
                h = ((g - 1) / 2.0 - c) * pitch + pitch * ((j + 0.5) / sub - 0.5)
                x, y, zz = math.cos(v) * math.cos(h), math.cos(v) * math.sin(h), math.sin(v)
                xp, zp = x * math.cos(t) + zz * math.sin(t), -x * math.sin(t) + zz * math.cos(t)
                d = np.array([xp * math.cos(ar) - y * math.sin(ar), xp * math.sin(ar) + y * math.cos(ar), zp])
                origins.append(o + d * 0.2)          # start just in front of the cover glass
                dirs.append(d)
                zone.append(k)
    return np.array(origins), np.array(dirs), np.array(zone)


def check_view(static: dict, yoke, pinion, step_deg: float = 5.0, sub: int = 5, max_mm: float = 900.0) -> dict:
    """Ray-cast every zone (sub x sub rays each) at every head angle.

    * own hardware (chin bracket, N20, pinion, the yoke itself): must block nothing -> hard check;
    * rover structure (drum, deck, floor pan): blocking only counts if the ray was going to land
      outside the rover's footprint (returns inside it are dropped as self-hits anyway); the result
      is exported as a per-angle zone occlusion mask for the scanner / simulator.
    """
    own = tri_mesh([static["chin"], static["n20_motor"], static["n20_shaft"], pinion])
    rover = tri_mesh([static["drum"], static["deck"], static["floor_pan"]])
    own_blocked, total = 0, 0
    mask = []
    for a in np.arange(-135.0, 135.0 + 1e-9, step_deg):
        O, D, Z = zone_rays(float(a), sub)
        tfloor = np.where(D[:, 2] < 0, O[:, 2] / -D[:, 2], np.inf)
        tmax = np.minimum(tfloor, max_mm)
        end = O + D * tmax[:, None]
        useful = (np.abs(end[:, 0]) > P["PAN_FRONT"]) | (np.abs(end[:, 1]) > P["ROVER_W"] / 2)
        h_own = ray_hits(O, D, np.concatenate([own, tri_mesh([rot(yoke, a)])]), float(tmax.max()))
        own_blocked += int((h_own < tmax - 1e-6).sum())
        total += len(O)
        h_rov = ray_hits(O, D, rover, float(tmax.max()))
        b = (h_rov < tmax - 1e-6) & useful
        frac, rng = [], []
        for k in range(16):
            zk = Z == k
            n_use = int((zk & useful).sum())
            frac.append(round(float(b[zk].sum()) / n_use, 3) if n_use else 0.0)
            rng.append(round(float(np.median(h_rov[zk & b])) + 0.2, 1) if b[zk].any() else None)
        mask.append(dict(head_deg=float(a), blocked_fraction=frac, occluder_range_mm=rng))
    worst = max((max(m["blocked_fraction"]) for m in mask), default=0.0)
    occl = [m["head_deg"] for m in mask if max(m["blocked_fraction"]) >= 0.25]
    return dict(rays=total, own_hardware_blocked=own_blocked, rover_occlusion_worst_zone_fraction=worst,
                head_angles_with_a_zone_25pct_occluded=[min(occl), max(occl)] if occl else [],
                mask=mask)


def mass_properties(yoke_path: Path, cup_path: Path) -> dict:
    """cadagent physics: rotating assembly about the head axis, and the motor torque it needs."""
    from cad_pi.physics.materials import get_material
    from cad_pi.physics.mass import Component, GeometryTerms, Part, assembly_props
    from cad_pi.physics.uncertain import Uncertain

    pcb, sensor, _ = head_pcb_and_sensor()
    shaft = cyl(P["SHAFT_D"] / 2, P["SHAFT_Z1"] - P["SHAFT_Z0"], AX, AY, P["SHAFT_Z0"])
    magnet = cyl(3.0, P["MAG_H"], AX, AY, P["CUP_Z0"])
    items = [
        Part("yoke", GeometryTerms.from_file(str(yoke_path)), get_material("PETG"), process="fdm",
             infill=Uncertain(0.40, 0.30, 0.60, "small part, assumed")),
        Part("magnet_cup", GeometryTerms.from_file(str(cup_path)), get_material("PETG"), process="fdm",
             infill=Uncertain(1.0, 0.8, 1.0, "tiny part prints solid")),
        Part("shaft", GeometryTerms.from_shape(shaft), get_material("STEEL"), process="solid"),
        Part("magnet", GeometryTerms.from_shape(magnet), get_material("STEEL"), process="solid",
             density_g_cm3=Uncertain(7.5, 7.4, 7.6, "sintered NdFeB, typical datasheet")),
        Part("head_pcb", GeometryTerms.from_shape(pcb), get_material("STEEL"), process="solid",
             density_g_cm3=Uncertain(1.85, 1.70, 2.00, "FR-4 with copper, typical")),
        Component("vl53l5cx_and_parts", Uncertain(0.0006, 0.0004, 0.0010, "module + passives + connector, estimated"),
                  [Uncertain(AX + 5.0, AX + 4.0, AX + 6.0, "on the PCB front"), Uncertain(0.0, -0.5, 0.5, "centred"),
                   Uncertain(70.0, 69.0, 71.0, "optical centre height")]),
        Component("jst_sh6_cable_end", Uncertain(0.0005, 0.0003, 0.0008, "connector + 3 cm of cable, estimated"),
                  [Uncertain(AX, AX - 1, AX + 1, "behind the PCB"), Uncertain(0.0, -1, 1, "centred"),
                   Uncertain(63.0, 61.0, 65.0, "PCB bottom")]),
    ]
    mp = assembly_props(items)
    izz = float(mp.about_point([AX, AY, 0.0])[2, 2])          # kg*mm^2 about the head axis
    izz_si = izz * 1e-6
    # sweep reversal: +180 -> -180 deg/s in t_rev (head rate loop at 500 Hz; assume 50 ms)
    w = math.radians(180.0)
    t_rev = 0.050
    alpha = 2 * w / t_rev
    tau_head = izz_si * alpha
    ratio = P["Z2"] / P["Z1"]
    eta = 0.8
    # the N20's own rotor dominates: J_rotor (8e-9 kg m^2, 10 mm can) reflected through 100:1 x 2.6 is
    # ~1400x the head's inertia. Motor-side torque = rotor term + head term through the gears.
    n_total = 100.0 * ratio
    j_rotor = 8e-9
    tau_rotor = j_rotor * alpha * n_total
    tau_motor = tau_rotor + tau_head / n_total / eta
    kt, itrip = 1.76e-3, 0.40
    tau_limit = kt * itrip
    return dict(mass_g=round(mp.mass * 1000, 2), com_mm=[round(float(v), 2) for v in mp.com],
                izz_about_axis_kg_mm2=round(izz, 4), izz_kg_m2=izz_si,
                reversal=dict(rate_deg_s=180.0, t_rev_s=t_rev, alpha_rad_s2=round(alpha, 1),
                              torque_at_head_Nm=tau_head, gear_ratio=ratio, gear_efficiency=eta,
                              rotor_inertia_kg_m2=j_rotor, rotor_reflected_to_head_kg_m2=j_rotor * n_total ** 2,
                              torque_at_motor_Nm=tau_motor, torque_rotor_share=round(tau_rotor / tau_motor, 4),
                              motor_torque_at_ITRIP_Nm=tau_limit,
                              reversal_time_at_ITRIP_s=round(t_rev * tau_motor / tau_limit, 4),
                              note="SPICE (spice/head_motor.cir): 0 -> -180 deg/s in 16.6 ms at the 0.40 A limit"),
                max_head_speed_deg_s_at_300rpm=round(300 / ratio * 6.0, 1))


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    print("Building parts through cadagent (cad_pi orchestrator, Tier 1 + Tier 2 gates)")
    parts = {}
    for name, spec in (("chin", CHIN), ("yoke", YOKE), ("pinion", PINION), ("magnet_cup", CUP)):
        parts[name] = asyncio.run(build_part(name, spec))
    shutil.rmtree(OUT / "_tmp", ignore_errors=True)

    load = lambda n: cq.Workplane("XY").newObject([cq.importers.importStep(str(OUT / f"tof_{n}.step")).val()])
    chin, yoke, pinion, cup = (load(n) for n in ("chin", "yoke", "pinion", "magnet_cup"))
    static = static_refs()
    static["chin"] = chin
    rotating = rotating_set(yoke, cup)

    # assembly export (head at 0 deg), with the reference parts for context
    pcb, sensor, optic = head_pcb_and_sensor()
    asm = cq.Assembly(name="tof_head")
    for n, s, c in (("chin", chin, (0.85, 0.45, 0.1)), ("yoke", yoke, (0.2, 0.4, 0.8)), ("pinion", pinion, (0.8, 0.8, 0.2)),
                    ("magnet_cup", cup, (0.2, 0.4, 0.8)), ("head_pcb", pcb, (0.1, 0.5, 0.2)), ("vl53l5cx", sensor, (0.1, 0.1, 0.1)),
                    ("n20_motor", static["n20_motor"], (0.6, 0.6, 0.6)), ("base_pcb", static["base_pcb"], (0.1, 0.5, 0.2)),
                    ("as5600", static["as5600"], (0.1, 0.1, 0.1))):
        asm.add(s, name=n, color=cq.Color(*c))
    asm.save(str(OUT / "tof_head_assembly.step"))
    ctx = cq.Assembly(name="tof_head_on_rover")
    ctx.add(asm, name="head")
    for n in ("floor_pan", "drum", "deck"):
        ctx.add(static[n], name=n, color=cq.Color(0.5, 0.5, 0.55))
    ctx.save(str(OUT / "tof_head_on_rover.step"))

    print("Checking the mechanism")
    interf = check_interference(static, rotating)
    clear = clearance_min(static, RA2)
    view = check_view(static, yoke, pinion)
    mask_json = json.dumps(dict(
        frame="ToFGeometry physical zone order: row-major, row 0 top, col 0 left, before flip_rows/cols",
        source="hardware/tof_head/cad/build_tof_head.py (CAD ray-cast)",
        tilt_deg=P["TILT_DEG"], mount_x_mm=AX, optic_z_mm=P["OPTIC_Z"], sweep_step_deg=5.0,
        mask=view.pop("mask")), indent=1)
    (OUT / "tof_self_occlusion.json").write_text(mask_json)
    # the scanner and the simulator read the mask from the software config
    (HERE.parents[2] / "dock_server" / "config" / "tof_self_occlusion.json").write_text(mask_json)
    allz = [s.val().BoundingBox() for s in list(static.values())[3:] + list(rotating.values()) + [pinion]]
    top = max(b.zmax for b in allz)
    low = min(b.zmin for b in [chin.val().BoundingBox(), static["n20_motor"].val().BoundingBox()])
    geom = dict(centre_distance_mm=P["CD"], motor_offset_mm=P["MOT_Y"],
                head_gear_od_mm=round(2 * RA2, 3), pinion_od_mm=round(2 * RA1, 3),
                top_of_head_mm=round(top, 2), height_cap_mm=P["ROVER_H_CAP"],
                lowest_point_mm=round(low, 2), ground_clearance_rover_mm=P["PAN_BOTTOM"],
                optical_centre_mm=[round(optic.x, 2), round(optic.y, 2), round(optic.z, 2)],
                as5600_magnet_gap_mm=round(P["CUP_Z0"] - (P["PAN_TOP"] + P["CH_T"] + P["BPCB_T"] + P["AS_H"]), 2))
    massp = mass_properties(OUT / "tof_yoke.step", OUT / "tof_magnet_cup.step")
    report = dict(parts=parts, interference=interf, clearance=clear, field_of_view=view, geometry=geom, rotating_mass=massp)
    (OUT / "tof_head_report.json").write_text(json.dumps(report, indent=2, default=float))
    print(json.dumps(report, indent=1, default=float))
    ok = (not interf["collisions"] and view["own_hardware_blocked"] == 0 and top <= P["ROVER_H_CAP"]
          and low > P["PAN_BOTTOM"] - 2.0 and clear["head_gear_to_drum_mm"] > 1.0)
    print("MECHANISM CHECKS:", "PASS" if ok else "FAIL")
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
