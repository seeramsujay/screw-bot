"""Generate an atopile project for one of the ToF-head boards (runs inside the spice-ai container).

    python3 gen_board.py <base|head> <project_dir>

Writes parts/<NAME>/{.kicad_mod,.kicad_sym,.ato}, main.ato and ato.yaml. Footprints come from the KiCad 10
standard library (pads re-emitted in the format atopile 0.15 parses) except the VL53L5CX, whose land
pattern is built from ST DS13754 Rev 13 fig. 22 + "PCB manufacturing guidelines VL53L5" (see vl53l5cx()).

Both boards and every net are defined once in boards.py; place.py and mksch.py read the same file.
"""

from __future__ import annotations

import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from boards import BOARDS, PARTS  # noqa: E402

KICAD_FP = "/usr/share/kicad/footprints"
# mechanical pads (fitting nails, shields, mounting) are footprint-only: no symbol pin, no net (KiCad convention,
# and what spice-ai's pin/pad check expects)
MECHANICAL = re.compile(r"^(MP\d*|SH\d*|MH\d*|)$", re.I)


# ------------------------------------------------------------------ footprint text helpers
def pad(n, x, y, w, h, shape="roundrect", layers='"F.Cu" "F.Paste" "F.Mask"', extra=""):
    rr = " (roundrect_rratio 0.25)" if shape == "roundrect" else ""
    return f'\t(pad "{n}" smd {shape} (at {x:.4f} {y:.4f}) (size {w:.4f} {h:.4f}) (layers {layers}){rr}{extra})'


def npth(x, y, d):
    return f'\t(pad "" np_thru_hole circle (at {x} {y}) (size {d} {d}) (drill {d}) (layers "*.Cu" "*.Mask"))'


def header(name, x0, y0, x1, y1, attr="smd"):
    crt = (f'\t(fp_rect (start {x0:.3f} {y0:.3f}) (end {x1:.3f} {y1:.3f}) (stroke (width 0.05) (type solid)) '
           f'(fill none) (layer "F.CrtYd"))')
    fab = (f'\t(fp_rect (start {x0 + 0.1:.3f} {y0 + 0.1:.3f}) (end {x1 - 0.1:.3f} {y1 - 0.1:.3f}) '
           f'(stroke (width 0.1) (type solid)) (fill none) (layer "F.Fab"))')
    return (f'(footprint "{name}"\n\t(version 20240108)\n\t(generator "pcbnew")\n\t(layer "F.Cu")\n'
            f'\t(property "Reference" "REF**" (at 0 {y0 - 0.6:.3f}) (layer "F.Fab") '
            f'(effects (font (size 0.6 0.6) (thickness 0.1))))\n'
            f'\t(property "Value" "{name}" (at 0 {y1 + 0.6:.3f}) (layer "F.Fab") '
            f'(effects (font (size 0.6 0.6) (thickness 0.1))))\n\t(attr {attr})\n{crt}\n{fab}\n')


def from_kicad_lib(lib: str, fp: str) -> str:
    """Re-emit a KiCad library footprint's SMD pads (and its courtyard) in the 2024 format."""
    s = open(f"{KICAD_FP}/{lib}.pretty/{fp}.kicad_mod").read()
    pads = []
    for m in re.finditer(r'\(pad "([^"]*)" smd (\w+)\s*\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)\s*\(size ([-\d.]+) ([-\d.]+)\)'
                         r'(.*?)\(layers ([^)]*)\)', s, re.S):
        num, shape, x, y, rot, w, h, _, layers = m.groups()
        if not num:                       # paste-only sub-pads of an exposed pad
            continue
        x, y, w, h = float(x), float(y), float(w), float(h)
        if rot and round(float(rot)) % 180 == 90:
            w, h = h, w
        lay = '"F.Cu" "F.Mask"' + (' "F.Paste"' if "Paste" in layers else "")
        pads.append((num, x, y, w, h, "roundrect" if shape in ("roundrect", "oval") else "rect", lay))
    if not pads:
        raise SystemExit(f"no SMD pads parsed from {lib}:{fp}")
    # mechanical pads that share a name (JST "MP" fitting nails) get their own numbers, so the symbol can
    # have one pin per pad (pin/pad counts match)
    names = [p[0] for p in pads]
    seen = {}
    for k, p in enumerate(pads):
        if p[0] == "MP" and names.count("MP") > 1:
            seen["MP"] = seen.get("MP", 0) + 1
            pads[k] = (f"MP{seen['MP']}",) + p[1:]
    xs = [p[1] - p[3] / 2 for p in pads] + [p[1] + p[3] / 2 for p in pads]
    ys = [p[2] - p[4] / 2 for p in pads] + [p[2] + p[4] / 2 for p in pads]
    cy = re.search(r'\(fp_rect\s*\(start ([-\d.]+) ([-\d.]+)\)\s*\(end ([-\d.]+) ([-\d.]+)\).*?\(layer "F.CrtYd"\)', s, re.S)
    if cy:
        x0, y0, x1, y1 = (float(v) for v in cy.groups())
    else:  # courtyard drawn as lines: use pad extents + body lines
        pts = [(float(a), float(b)) for a, b in re.findall(r'\((?:start|end) ([-\d.]+) ([-\d.]+)\)[^()]*(?:\([^()]*\))*[^()]*\(layer "F.CrtYd"\)', s)]
        crt = [(float(a), float(b)) for a, b in re.findall(r'\(xy ([-\d.]+) ([-\d.]+)\)', s)] or pts
        allx = [p[0] for p in crt] + xs
        ally = [p[1] for p in crt] + ys
        x0, y0, x1, y1 = min(allx), min(ally), max(allx), max(ally)
    x0, x1 = min(x0, x1, min(xs) - 0.25), max(x0, x1, max(xs) + 0.25)
    y0, y1 = min(y0, y1, min(ys) - 0.25), max(y0, y1, max(ys) + 0.25)
    out = header("X", x0, y0, x1, y1)
    out += "\n".join(pad(n, x, y, w, h, sh, lay) for n, x, y, w, h, sh, lay in pads) + "\n)\n"
    return out


def vl53l5cx() -> str:
    """VL53L5CX LGA16 land pattern, top view, origin = package pad-field centre.

    From ST "PCB manufacturing guidelines VL53L5", solder pattern (view through top of module), checked
    against DS13754 fig. 22: two rows of seven 0.5 x 0.5 lands at 0.75 pitch, row centres 2.1 apart
    (+/-1.05; outer land edge 1.300 from the centre line), B1/B7 0.4 outboard of the row ends (+/-2.65) on the
    centre line, thermal pad B4 2.316 x 1.2 centred (0.2 clear of the rows). A1 (the notched pad) is bottom
    right seen from the top, B1 next to it; row C on top. KiCad Y points down, so row A is y = +1.05.
    ST PCB guidelines: NSMD lands, 0.5 x 0.5 mm (1:1 with the LGA pins), solder mask opened 0.05 mm outside
    the land; no vias/traces/pour in the top layer under the body except the pad escapes (enforced by the
    rule area that place.py adds over the body)."""
    lands = []
    for i in range(7):                       # A1 / C1 on the right (+x) seen from the top
        x = round(2.25 - 0.75 * i, 4)
        lands.append((f"A{i + 1}", x, 1.05))
        lands.append((f"C{i + 1}", x, -1.05))
    lands.append(("B1", 2.65, 0.0))
    lands.append(("B7", -2.65, 0.0))
    out = header("X", -3.45, -1.75, 3.45, 1.75)
    out += "\n".join(pad(n, x, y, 0.5, 0.5, "rect", '"F.Cu" "F.Paste" "F.Mask"', " (solder_mask_margin 0.05)")
                     for n, x, y in lands) + "\n"
    bx = 0.0
    # thermal pad: paste reduced to ~70 % by a smaller paste-only aperture
    out += pad("B4", bx, 0.0, 2.316, 1.2, "rect", '"F.Cu" "F.Mask"', " (solder_mask_margin 0.05)") + "\n"
    out += pad("", bx, 0.0, 1.94, 1.0, "rect", '"F.Paste"') + "\n"
    # body outline and pin-1 (A1) marker on silk, outside the lands
    out += ('\t(fp_rect (start -3.2 -1.5) (end 3.2 1.5) (stroke (width 0.1) (type solid)) (fill none) (layer "F.Fab"))\n'
            '\t(fp_line (start 3.35 1.65) (end 3.35 0.9) (stroke (width 0.12) (type solid)) (layer "F.SilkS"))\n'
            '\t(fp_line (start 3.35 1.65) (end 2.6 1.65) (stroke (width 0.12) (type solid)) (layer "F.SilkS"))\n')
    return out + ")\n"


def mounting_hole(d: float) -> str:
    r = d / 2 + 0.6
    return header("X", -r, -r, r, r, "through_hole").replace("(attr through_hole)", "(attr exclude_from_pos_files exclude_from_bom)") \
        + npth(0, 0, d) + "\n)\n"


def footprint(src) -> str:
    kind = src[0]
    if kind == "kicad":
        return from_kicad_lib(src[1], src[2])
    if kind == "vl53l5cx":
        return vl53l5cx()
    if kind == "hole":
        return mounting_hole(src[1])
    raise ValueError(src)


# ------------------------------------------------------------------ symbol + .ato
def sym(name, prefix, pins):
    half = (len(pins) + 1) // 2
    height = half * 2.54 + 2.54
    s = ['(kicad_symbol_lib (version 20231120) (generator "ato_gen") (generator_version "1")',
         f' (symbol "{name}" (exclude_from_sim no) (in_bom yes) (on_board yes)']
    for k, v, at in (("Reference", prefix, (0, height / 2 + 1.27)), ("Value", name, (0, -height / 2 - 1.27)),
                     ("Footprint", "", (0, 0)), ("Datasheet", "", (0, 0)), ("Description", "", (0, 0))):
        hide = "" if k in ("Reference", "Value") else " hide"
        s.append(f'  (property "{k}" "{v}" (at {at[0]} {at[1]} 0) (effects (font (size 1.27 1.27)){hide}))')
    s.append(f'  (symbol "{name}_0_1" (rectangle (start -7.62 {height / 2}) (end 7.62 {-height / 2}) '
             f'(stroke (width 0.254) (type default)) (fill (type background))))')
    s.append(f'  (symbol "{name}_1_1"')
    for i, (num, pn) in enumerate(pins):
        left = i < half
        row = i if left else i - half
        y = height / 2 - 2.54 - row * 2.54
        x, ang = (-10.16, 0) if left else (10.16, 180)
        s.append(f'   (pin passive line (at {x} {y} {ang}) (length 2.54) (name "{pn}" (effects (font (size 1.0 1.0)))) '
                 f'(number "{num}" (effects (font (size 1.0 1.0)))))')
    s.append('  )\n )\n)')
    return "\n".join(s) + "\n"


def make_part(out, name, p):
    d = os.path.join(out, "parts", name)
    os.makedirs(d, exist_ok=True)
    fp = footprint(p["fp"])
    fp = re.sub(r'^\(footprint "[^"]*"', f'(footprint "{name}"', fp)
    fp = re.sub(r'\(property "Value" "[^"]*"', f'(property "Value" "{name}"', fp)
    open(f"{d}/{name}.kicad_mod", "w").write(fp)
    pads = [n for n in dict.fromkeys(re.findall(r'\(pad "([^"]+)"', fp)) if not MECHANICAL.match(n)]
    pinmap = dict(p["pins"])
    missing = [n for n in pinmap if n not in pads]
    if missing:
        raise SystemExit(f"{name}: pins {missing} have no pad in the footprint (pads: {pads})")
    sympins = [(n, pinmap.get(n) or "NC") for n in pads]
    open(f"{d}/{name}.kicad_sym", "w").write(sym(name, p["prefix"], sympins))
    lines = ["import is_atomic_part", "import has_designator_prefix", "import has_part_picked", "",
             f"component {name}_package:",
             f'    trait is_atomic_part<manufacturer="{p["mfr"]}", partnumber="{p["mpn"]}", '
             f'footprint="{name}.kicad_mod", symbol="{name}.kicad_sym">',
             f'    trait has_designator_prefix<prefix="{p["prefix"]}">',
             f'    trait has_part_picked::by_supplier<supplier_id="lcsc", supplier_partno="{p.get("lcsc") or "NA"}", '
             f'manufacturer="{p["mfr"]}", partno="{p["mpn"]}">']
    seen = set()
    for n in pads:
        sig = pinmap.get(n)
        if sig is None:
            lines.append(f"    pin {n}")
        elif sig in seen:
            lines.append(f"    {sig} ~ pin {n}")
        else:
            seen.add(sig)
            lines.append(f"    signal {sig} ~ pin {n}")
    open(f"{d}/{name}.ato", "w").write("\n".join(lines) + "\n")


def main():
    board, out = sys.argv[1], sys.argv[2]
    B = BOARDS[board]
    os.makedirs(out, exist_ok=True)
    used = sorted({inst["part"] for inst in B["instances"]})
    for name in used:
        make_part(out, name, PARTS[name])
    nets = sorted({n for inst in B["instances"] for n in inst["nets"].values()})
    L = ["import Electrical"] + [f'from "parts/{n}/{n}.ato" import {n}_package' for n in used] + ["",
         "module App:", f'    """{B["title"]}"""']
    L += [f"    n_{n.lower()} = new Electrical" for n in nets]   # n_ prefix: net names like INT are ato keywords
    for inst in B["instances"]:
        L.append(f'    {inst["name"]} = new {inst["part"]}_package')
        for sig, net in inst["nets"].items():
            L.append(f'    {inst["name"]}.{sig} ~ n_{net.lower()}')
    open(os.path.join(out, "main.ato"), "w").write("\n".join(L) + "\n")
    open(os.path.join(out, "ato.yaml"), "w").write(
        'requires-atopile: "0.15.9"\n\npaths:\n  src: ./\n  layout: ./layouts\n\nbuilds:\n  default:\n    entry: main.ato:App\n')
    print(f"{board}: {len(B['instances'])} parts, {len(nets)} nets, {len(used)} part types")


if __name__ == "__main__":
    main()
