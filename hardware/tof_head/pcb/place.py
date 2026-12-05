"""Assign nets from boards.py, place parts, add outline / holes / keepouts, set rules, export Specctra DSN.

    python3 place.py <board> <in.kicad_pcb> <out.kicad_pcb> <out.dsn>

Nets are rebuilt from boards.py instead of trusting the names atopile gives them (it names some nets after
pin numbers), so every pad ends up on exactly the net the design says, and unused pins on no net.
"""

import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from boards import BOARDS, PARTS  # noqa: E402

mm = pcbnew.FromMM
board, src, dst, dsn = sys.argv[1:5]
B = BOARDS[board]
W, H = B["size"]
b = pcbnew.LoadBoard(src)

fps = {}
for f in b.GetFootprints():
    addr = f.GetFieldText("atopile_address") if hasattr(f, "GetFieldText") else f.GetProperty("atopile_address")
    fps[addr] = f
missing = [i["name"] for i in B["instances"] if i["name"] not in fps]
if missing:
    raise SystemExit(f"footprints missing for {missing}")

# ---- nets
nets = {}
def net(name):
    if name not in nets:
        n = pcbnew.NETINFO_ITEM(b, name)
        b.Add(n)
        nets[name] = n
    return nets[name]

for inst in B["instances"]:
    f = fps[inst["name"]]
    f.SetValue(PARTS[inst["part"]]["mpn"])   # schematic symbols carry the MPN as their value
    f.Reference().SetLayer(pcbnew.F_Fab)     # tiny boards: designators on the fab layer, not silk
    sig_of_pad = dict(PARTS[inst["part"]]["pins"])
    for p in f.Pads():
        if p.GetNumber() not in sig_of_pad:   # mechanical pad (fitting nail): footprint-only, no net
            p.SetNetCode(0)
            continue
        sig = sig_of_pad.get(p.GetNumber())
        target = inst["nets"].get(sig) if sig else None
        # unused pins: KiCad names their schematic net "unconnected-(<ref>-<pin name>-Pad<n>)"; give the pad
        # the same name so schematic/PCB parity matches (the schematic marks them no-connect)
        p.SetNet(net(target or f"unconnected-({f.GetReference()}-{sig or 'NC'}-Pad{p.GetNumber()})"))
# atopile's old nets are left in place with no pads: removing a NETINFO_ITEM through the KiCad 10 SWIG
# bindings frees memory the wrappers still reference (heap corruption, then segfaults). KiCad drops pad-less nets.

# ---- placement
for name, (x, y, rot, side) in B["place"].items():
    f = fps[name]
    if side == "B" and not f.IsFlipped():
        f.Flip(f.GetPosition(), True)        # mirror left-right: the part keeps its up/down orientation
    f.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))
    f.SetOrientationDegrees(rot)
    if side == "B":
        f.Reference().SetLayer(pcbnew.B_Fab)
unplaced = [n for n in fps if n not in B["place"]]
if unplaced:
    raise SystemExit(f"no placement for {unplaced}")

# ---- outline (0.5 mm corner chamfers keep the board from snagging the tunnel / yoke)
def seg(x1, y1, x2, y2):
    s = pcbnew.PCB_SHAPE(b)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetLayer(pcbnew.Edge_Cuts)
    s.SetStart(pcbnew.VECTOR2I(mm(x1), mm(y1)))
    s.SetEnd(pcbnew.VECTOR2I(mm(x2), mm(y2)))
    s.SetWidth(mm(0.1))
    b.Add(s)

c = 0.5
pts = [(c, 0), (W - c, 0), (W, c), (W, H - c), (W - c, H), (c, H), (0, H - c), (0, c), (c, 0)]
for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
    seg(x1, y1, x2, y2)

# ---- mounting holes (NPTH), built in code (pcbnew.FootprintLoad is broken in the KiCad 10 bindings)
for i, (x, y, d) in enumerate(B["holes"]):
    h = pcbnew.FOOTPRINT(b)
    h.SetReference(f"H{i + 1}")
    h.SetValue(f"MountingHole_{d:.1f}mm")
    h.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    pd = pcbnew.PAD(h)
    pd.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
    pd.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
    pd.SetSize(pcbnew.VECTOR2I(mm(d), mm(d)))
    pd.SetDrillSize(pcbnew.VECTOR2I(mm(d), mm(d)))
    pd.SetLayerSet(pd.UnplatedHoleMask())
    h.Add(pd)
    h.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))
    h.Reference().SetLayer(pcbnew.F_Fab)
    h.Value().SetLayer(pcbnew.F_Fab)
    b.Add(h)

# ---- keepouts on the top layer (VL53L5CX: no vias or pour under the sensor)
for x0, y0, x1, y1 in B["keepouts"]:
    k = pcbnew.ZONE(b)
    k.SetIsRuleArea(True)
    k.SetDoNotAllowZoneFills(True)
    k.SetDoNotAllowVias(True)
    k.SetDoNotAllowTracks(False)
    k.SetDoNotAllowPads(False)
    k.SetDoNotAllowFootprints(False)
    k.SetLayer(pcbnew.F_Cu)
    ol = k.Outline()
    ol.NewOutline()
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        ol.Append(mm(x), mm(y))
    b.Add(k)

# ---- rules: JLCPCB standard 2-layer capabilities, wider default track on the motor/power board
ds = b.GetDesignSettings()
ds.m_TrackMinWidth = mm(0.15)    # freerouting necks down to 0.15 at the 0.65 mm-pitch DRV8833 pins (JLC min 0.127)
ds.m_MinClearance = mm(0.2)
ds.m_ViasMinSize = mm(0.5)
ds.m_ViasMinAnnulus = mm(0.1)
ds.m_MinThroughDrill = mm(0.25)
ds.m_CopperEdgeClearance = mm(0.25)
nc = ds.m_NetSettings.GetDefaultNetclass()
nc.SetClearance(mm(0.2))
nc.SetTrackWidth(mm(0.3 if board == "base" else 0.2))
nc.SetViaDiameter(mm(0.6))
nc.SetViaDrill(mm(0.3))

pcbnew.SaveBoard(dst, b)
pcbnew.ExportSpecctraDSN(b, dsn)
print(f"{board}: placed {len(B['place'])} parts, {len(nets)} nets, board {W} x {H} mm")
