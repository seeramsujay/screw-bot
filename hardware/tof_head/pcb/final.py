"""Import the freerouting session, pour GND on both layers (outside keepouts), fill, save.

    python3 final.py <board> <placed.kicad_pcb> <routed.ses> <out.kicad_pcb>
"""

import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from boards import BOARDS, PARTS  # noqa: E402

mm = pcbnew.FromMM
board, src, ses, dst = sys.argv[1:5]
W, H = BOARDS[board]["size"]
b = pcbnew.LoadBoard(src)
if not pcbnew.ImportSpecctraSES(b, ses):
    raise SystemExit("SES import failed")
gnd = b.GetNetsByName()["GND"]
for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
    z = pcbnew.ZONE(b)
    z.SetLayer(layer)
    z.SetNet(gnd)
    ol = z.Outline()
    ol.NewOutline()
    e = 0.6                           # KiCad default board-edge clearance is 0.5 mm
    for x, y in ((e, e), (W - e, e), (W - e, H - e), (e, H - e)):
        ol.Append(mm(x), mm(y))
    z.SetMinThickness(mm(0.2))
    z.SetLocalClearance(mm(0.2))
    # solid pad connections: reflow-assembled, and the DRV8833 exposed pad wants the copper
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    b.Add(z)
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(dst, b)


def add_fields(path):
    """Schematic/PCB parity wants the symbol fields on the footprints too. Added as text (cloning the
    hidden atopile_address property block) rather than through the KiCad 10 bindings, which mis-own new
    fields. The block ends at the ')' line with the same indentation as its opening line."""
    import re
    part_of = {i["name"]: PARTS[i["part"]] for i in BOARDS[board]["instances"]}
    lines = open(path).read().split("\n")
    out, i = [], 0
    while i < len(lines):
        ln = lines[i]
        m = re.match(r'^(\t+)\(property "atopile_address" "([^"]+)"$', ln)
        if not m or m.group(2) not in part_of:
            out.append(ln)
            i += 1
            continue
        indent, addr = m.group(1), m.group(2)
        j = i + 1
        while lines[j] != indent + ")":
            j += 1
        block = lines[i:j + 1]
        out += block
        p = part_of[addr]
        for k, v in (("MPN", p["mpn"]), ("Manufacturer", p["mfr"]), ("LCSC", p.get("lcsc") or "NA")):
            nb = [indent + f'(property "{k}" "{v}"'] + [b for b in block[1:] if "(uuid " not in b]
            out += nb
        i = j + 1
    open(path, "w").write("\n".join(out))


add_fields(dst)
tracks = [t for t in b.GetTracks() if t.GetClass() == "PCB_TRACK"]
vias = [t for t in b.GetTracks() if t.GetClass() == "PCB_VIA"]
print(f"{board}: {len(tracks)} track segments, {len(vias)} vias")
