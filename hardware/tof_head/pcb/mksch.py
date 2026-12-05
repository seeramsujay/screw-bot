"""Generate .kicad_sch, .kicad_pro and the BOM from the routed PCB + part folders (adapted from the spice-ai
bake-off atopile recipe).  usage: mksch.py <outdir> <project name>"""
import pcbnew, sys, re, uuid, os, csv, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from boards import PARTS

out = sys.argv[1]
NAME = sys.argv[2]
b = pcbnew.LoadBoard(os.path.join(out, NAME + ".kicad_pcb"))
U = lambda: str(uuid.uuid4())
root = U()

# part metadata from the .ato files
meta = {}
for name in os.listdir(os.path.join(out, "parts")):
    if name in ("R0603", "R0402") or not os.path.exists(f"{out}/parts/{name}/{name}.ato"):
        continue
    ato = open(f"{out}/parts/{name}/{name}.ato").read()
    g = lambda k: re.search(k + r'="([^"]*)"', ato).group(1)
    meta[name] = dict(mfr=g("manufacturer"), mpn=g("partnumber"), lcsc=g("supplier_partno"))
    sy = open(f"{out}/parts/{name}/{name}.kicad_sym").read()
    meta[name]["sym"] = sy
    meta[name]["pins"] = [(m.group(3), float(m.group(1)), float(m.group(2)), m.group(4)) for m in
                          re.finditer(r'\(pin passive line \(at (\S+) (\S+) (\S+)\) \(length 2.54\) \(name "[^"]*" .*?\(number "([^"]+)"', sy)]
    # regroup: (number, x, y, ang)
    meta[name]["pins"] = [(m.group(4), float(m.group(1)), float(m.group(2)), float(m.group(3))) for m in
                          re.finditer(r'\(pin passive line \(at (\S+) (\S+) (\S+)\) \(length 2.54\) \(name "[^"]*" .*?\(number "([^"]+)"', sy)]

libsyms = []
for name, m in meta.items():
    body = m["sym"]
    i = body.index(f' (symbol "{name}"')
    inner = body[i:body.rindex(")")]
    inner = inner.replace(f'(symbol "{name}" ', f'(symbol "{name}:{name}" ', 1)
    libsyms.append(inner)

# net per pad
fps = sorted(b.GetFootprints(), key=lambda f: (re.sub(r"\d+", "", f.GetReference()), int(re.sub(r"\D", "", f.GetReference()))))
netcount = {}
for f in fps:
    for p in f.Pads():
        netcount[p.GetNetname()] = netcount.get(p.GetNetname(), 0) + 1

items = []
x0, y0, cx, rowh = 40.0, 40.0, 40.0, 0.0
rows_y = y0
fps = [f for f in fps if not f.GetReference().startswith("H")]
for f in fps:
    ref = f.GetReference()
    part = f.GetFPIDAsString().split(":")[0]
    m = meta[part]
    ys = [p[2] for p in m["pins"]]
    h = (max(ys) - min(ys)) + 12
    w = 48
    if cx + w > 760:
        cx = x0; rows_y += rowh + 10; rowh = 0
    cy = rows_y + h / 2 + 5
    cxs = round((cx + w / 2) / 1.27) * 1.27
    cy = round(cy / 1.27) * 1.27
    cxs, cy = round(cxs, 2), round(cy, 2)
    rowh = max(rowh, h + 5)
    nets = {p.GetNumber(): p.GetNetname() for p in f.Pads()}
    value = m["mpn"]
    items.append(
        f'(symbol (lib_id "{part}:{part}") (at {cxs} {cy} 0) (unit 1) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp no) (uuid "{U()}")\n'
        f'  (property "Reference" "{ref}" (at {cxs} {cy - h/2 - 1.5} 0) (effects (font (size 1.27 1.27))))\n'
        f'  (property "Value" "{value}" (at {cxs} {cy + h/2 + 1.5} 0) (effects (font (size 1.27 1.27))))\n'
        f'  (property "Footprint" "{part}:{part}" (at {cxs} {cy} 0) (effects (font (size 1.27 1.27)) hide))\n'
        f'  (property "Datasheet" "" (at {cxs} {cy} 0) (effects (font (size 1.27 1.27)) hide))\n'
        f'  (property "Manufacturer" "{m["mfr"]}" (at {cxs} {cy} 0) (effects (font (size 1.27 1.27)) hide))\n'
        f'  (property "MPN" "{m["mpn"]}" (at {cxs} {cy} 0) (effects (font (size 1.27 1.27)) hide))\n'
        f'  (property "LCSC" "{m["lcsc"]}" (at {cxs} {cy} 0) (effects (font (size 1.27 1.27)) hide))\n'
        + "".join(f'  (pin "{p[0]}" (uuid "{U()}"))\n' for p in m["pins"]) +
        f'  (instances (project "{NAME}" (path "/{root}" (reference "{ref}") (unit 1))))\n)')
    for num, px, py, ang in m["pins"]:
        net = nets.get(num)
        ex, ey = cxs + px, cy - py
        if not net or netcount.get(net, 0) < 2:      # unconnected pads have net name "" (not None)
            items.append(f'(no_connect (at {ex} {ey}) (uuid "{U()}"))')
            continue
        left = px < 0
        items.append(
            f'(global_label "{net}" (shape passive) (at {ex} {ey} {180 if left else 0}) (fields_autoplaced yes) '
            f'(effects (font (size 1.27 1.27)) (justify {"right" if left else "left"})) (uuid "{U()}") '
            f'(property "Intersheetrefs" "${{INTERSHEET_REFS}}" (at {ex} {ey} 0) (effects (font (size 1.27 1.27)) hide)))')
    cx += w + 40

sch = ('(kicad_sch (version 20231120) (generator "ato_gen") (generator_version "1")\n'
       f' (uuid "{root}")\n (paper "A1")\n (lib_symbols\n' + "\n".join(libsyms) + "\n )\n" + "\n".join(items) +
       '\n (sheet_instances (path "/" (page "1")))\n)\n')
open(os.path.join(out, NAME + ".kicad_sch"), "w").write(sch)

# project file
# keep the project file pcbnew wrote (KiCad 10 keeps the board's design rules there); add the sheet
pp = os.path.join(out, NAME + ".kicad_pro")
pro = json.load(open(pp)) if os.path.exists(pp) else {"board": {}}
pro.setdefault("meta", {}).update({"filename": NAME + ".kicad_pro", "version": 3})
pro["sheets"] = [[root, "Root"]]
pro.setdefault("text_variables", {})
json.dump(pro, open(os.path.join(out, NAME + ".kicad_pro"), "w"), indent=2)

# library tables so ERC/DRC find the part libraries (parts/<NAME>/ holds the .kicad_mod and .kicad_sym)
libs = sorted(meta)
open(os.path.join(out, "fp-lib-table"), "w").write("(fp_lib_table\n\t(version 7)\n" + "".join(
    f'\t(lib (name "{n}") (type "KiCad") (uri "${{KIPRJMOD}}/parts/{n}") (options "") (descr ""))\n' for n in libs) + ")\n")
open(os.path.join(out, "sym-lib-table"), "w").write("(sym_lib_table\n\t(version 7)\n" + "".join(
    f'\t(lib (name "{n}") (type "KiCad") (uri "${{KIPRJMOD}}/parts/{n}/{n}.kicad_sym") (options "") (descr ""))\n' for n in libs) + ")\n")

# BOM
rows = {}
for f in fps:
    part = f.GetFPIDAsString().split(":")[0]
    rows.setdefault(part, []).append(f.GetReference())
desc = {k: v["desc"] for k, v in PARTS.items()}
with open(os.path.join(out, NAME + "_bom.csv"), "w", newline="") as fh:
    w = csv.writer(fh)
    w.writerow(["Designator", "Quantity", "Description", "Footprint", "Manufacturer", "MPN", "LCSC Part #"])
    for part, refs in sorted(rows.items(), key=lambda kv: kv[1][0]):
        m = meta[part]
        lc = "" if m["lcsc"] == "NA" else m["lcsc"]
        w.writerow([", ".join(sorted(refs, key=lambda r: int(re.sub(r"\D", "", r)))), len(refs), desc[part], part, m["mfr"], m["mpn"], lc])
print("done")
