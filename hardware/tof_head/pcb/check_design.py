"""Deterministic check of the design requirements (requirements/tof_base.md, tof_head.md) on the routed boards.

    python3 check_design.py <board> <routed.kicad_pcb>       (inside the spice-ai container: needs pcbnew)

spice-ai grades these rows only with its LLM grader; here they are checked from the routed board itself:
which part sits on which net (read back from the pads, not from boards.py), part values, and geometry.
"""

import math
import sys

import pcbnew

board, path = sys.argv[1], sys.argv[2]
b = pcbnew.LoadBoard(path)
toMM = pcbnew.ToMM
def addr(f):
    try:
        return f.GetFieldText("atopile_address")
    except KeyError:                      # mounting holes are board-only footprints
        return None


fp = {addr(f): f for f in b.GetFootprints() if addr(f)}
results = []


def pad_net(inst, pad):
    for p in fp[inst].Pads():
        if p.GetNumber() == pad:
            return p.GetNetname()
    raise KeyError(f"{inst} has no pad {pad}")


def nets_of(inst):
    return sorted({p.GetNetname() for p in fp[inst].Pads() if p.GetNetname() and not p.GetNetname().startswith("unconnected")})


def mpn(inst):
    return fp[inst].GetFieldText("MPN")


def between(inst, a, c="GND"):
    return sorted(nets_of(inst)) == sorted([a, c])


def on_net(net):
    """Instances with at least one pad on `net`."""
    return sorted(n for n, f in fp.items() if any(p.GetNetname() == net for p in f.Pads()))


def pos(inst):
    p = fp[inst].GetPosition()
    return toMM(p.x), toMM(p.y)


def outline_mm():
    """Board size along the Edge.Cuts centrelines (the bounding box includes the 0.1 mm line width)."""
    bb = b.GetBoardEdgesBoundingBox()
    return round(toMM(bb.GetWidth()) - 0.1, 3), round(toMM(bb.GetHeight()) - 0.1, 3)


def check(rid, ok, evidence):
    results.append((rid, bool(ok), evidence))


if board == "base":
    d = "u_drv"
    check("TB-01", pad_net(d, "12") == "VMOT" and all(pad_net(d, n) == "GND" for n in ("9", "10", "6", "13", "17"))
          and pad_net(d, "2") == "MOT_A" and pad_net(d, "4") == "MOT_B" and pad_net(d, "16") == "IN1" and pad_net(d, "15") == "IN2",
          f"VM={pad_net(d, '12')} BIN1/BIN2/BISEN={pad_net(d, '9')}/{pad_net(d, '10')}/{pad_net(d, '6')} AOUT={pad_net(d, '2')}/{pad_net(d, '4')}")
    caps_vm = [n for n in on_net("VMOT") if n.startswith("c_") and between(n, "VMOT")]
    check("TB-02", mpn("r_sense") == "0805W8F500LT5E" and between("r_sense", "ISENSE") and pad_net(d, "3") == "ISENSE"
          and mpn("c_vcp") == "CL10B103KB8NNNC" and between("c_vcp", "VCP", "VMOT") and pad_net(d, "11") == "VCP"
          and mpn("c_vint") == "CL10A225KO8NNNC" and between("c_vint", "VINT") and pad_net(d, "14") == "VINT"
          and {mpn(c) for c in caps_vm} >= {"CL31A226KAHNNNE", "CL10B104KB8NNNC"},
          f"Rsense {mpn('r_sense')} (0.5 ohm -> 0.40 A); VCP {mpn('c_vcp')}; VINT {mpn('c_vint')}; VM caps {[mpn(c) for c in caps_vm]}")
    check("TB-03", between("r_nsleep", "V3V3", "NSLEEP") and pad_net(d, "1") == "NSLEEP" and mpn("r_nsleep") == "0603WAF1002T5E"
          and between("r_fault", "V3V3", "NFAULT") and pad_net(d, "8") == "NFAULT" and "tp_fault" in on_net("NFAULT"),
          f"nSLEEP pull-up {mpn('r_nsleep')}, nFAULT pull-up {mpn('r_fault')} + test pad")
    e = "u_enc"
    caps = [mpn(c) for c in on_net("V3V3") if c.startswith("c_enc")]
    check("TB-04", pad_net(e, "1") == "V3V3" and pad_net(e, "2") == "V3V3" and pad_net(e, "8") == "GND"
          and sorted(caps) == sorted(["CL10B104KB8NNNC", "CL10A105KB8NNNC"]),
          f"VDD5V={pad_net(e, '1')} VDD3V3={pad_net(e, '2')} DIR={pad_net(e, '8')} caps={caps}")
    ld = "u_ldo"
    cin = [mpn(c) for c in on_net("V5") if c.startswith("c_") and between(c, "V5")]
    cout = [mpn(c) for c in on_net("V3V3") if c.startswith("c_ldo") and between(c, "V3V3")]
    check("TB-05", mpn(ld) == "AP2112K-3.3TRG1" and pad_net(ld, "1") == "V5" and pad_net(ld, "3") == "V5" and pad_net(ld, "5") == "V3V3"
          and "CL21A106KAYNNNE" in cin and "CL10A105KB8NNNC" in cin and "CL21A106KAYNNNE" in cout and "CL10A105KB8NNNC" in cout,
          f"in caps {cin}, out caps {cout}")
    pulls = {net: [n for n in on_net(net) if n.startswith("r_") and between(n, "V3V3", net)] for net in ("SDA", "SCL")}
    check("TB-06", all(len(v) == 1 and mpn(v[0]) == "0603WAF1001T5E" for v in pulls.values()),
          "pull-ups " + str({k: [mpn(x) for x in v] for k, v in pulls.items()}))
    want = {"j_mcu": ["VMOT", "GND", "V5", "GND", "SDA", "SCL", "IN1", "IN2", "LPN", "INT"],
            "j_head": ["V3V3", "GND", "SDA", "SCL", "LPN", "INT"], "j_motor": ["MOT_A", "MOT_B"]}
    got = {j: [pad_net(j, str(i + 1)) for i in range(len(w))] for j, w in want.items()}
    check("TB-07", got == want, f"{got}")
    x, y = pos("u_enc")
    w, h = outline_mm()
    check("TB-08", abs(x - 20) < 0.05 and abs(y - 10) < 0.05 and w <= 40.0 and h <= 20.0,
          f"AS5600 at ({x:.2f}, {y:.2f}); board {w} x {h} mm (tunnel 20.4 mm)")
else:
    u = "u_tof"
    near = []
    for c, pins in (("c_avdd", ("B7",)), ("c_avdd_hf", ("B1",)), ("c_iovdd", ("A4",))):
        cx, cy = pos(c)
        pp = [p for p in fp[u].Pads() if p.GetNumber() in pins][0].GetPosition()
        near.append((c, round(math.hypot(cx - toMM(pp.x), cy - toMM(pp.y)), 2)))
    check("TH-01", all(pad_net(u, p) == "V3V3" for p in ("A4", "B1", "B7")) and mpn("c_avdd") == "CL10A475KO8NNNC"
          and mpn("c_iovdd") == "CL10B104KB8NNNC" and all(dd <= 5.0 for _, dd in near),
          f"AVDD/IOVDD on {pad_net(u, 'B1')}; cap distance to pin (mm): {near}")
    pu = {sig: [n for n in on_net(sig) if n.startswith("r_") and between(n, "V3V3", sig)] for sig in ("LPN", "INT", "GPIO1")}
    rsvd_gnd = all(pad_net(u, p) == "GND" for p in ("A2", "A6", "A7", "C6", "C1", "C7", "B4"))
    check("TH-02", all(len(v) == 1 and mpn(v[0]) == "0603WAF4702T5E" for v in pu.values())
          and between("r_rst", "I2C_RST") and mpn("r_rst") == "0603WAF4702T5E" and rsvd_gnd
          and pad_net(u, "C5").startswith("unconnected"),
          f"pull-ups {{{', '.join(f'{k}: {[mpn(x) for x in v]}' for k, v in pu.items())}}}; I2C_RST pull-down {mpn('r_rst')}; "
          f"RSVD/GND pins on GND: {rsvd_gnd}; C5 {pad_net(u, 'C5')}")
    sda_scl_r = [n for n in on_net("SDA") + on_net("SCL") if n.startswith("r_")]
    check("TH-03", not sda_scl_r, f"resistors on SDA/SCL: {sda_scl_r}")
    lands = {p.GetNumber(): (round(toMM(p.GetPosition().x) - pos(u)[0], 3), round(toMM(p.GetPosition().y) - pos(u)[1], 3),
                             round(toMM(p.GetSize().x), 3), round(toMM(p.GetSize().y), 3)) for p in fp[u].Pads() if p.GetNumber()}
    ok = (lands["A1"] == (2.25, 1.05, 0.5, 0.5) and lands["C7"] == (-2.25, -1.05, 0.5, 0.5) and lands["B1"][:2] == (2.65, 0.0)
          and lands["B7"][:2] == (-2.65, 0.0) and lands["B4"] == (0.0, 0.0, 2.316, 1.2)
          and all(abs(lands[f"A{i}"][0] - lands[f"A{i + 1}"][0] - 0.75) < 1e-6 for i in range(1, 7)))
    check("TH-04", ok, f"A1 {lands['A1']}, C7 {lands['C7']}, B1 {lands['B1']}, B7 {lands['B7']}, B4 {lands['B4']}")
    x0, y0, x1, y1 = 3.8, 7.5, 10.2, 10.5
    vias_under = [(round(toMM(t.GetPosition().x), 2), round(toMM(t.GetPosition().y), 2)) for t in b.GetTracks()
                  if t.GetClass() == "PCB_VIA" and x0 <= toMM(t.GetPosition().x) <= x1 and y0 <= toMM(t.GetPosition().y) <= y1]
    keep = [z for z in b.Zones() if z.GetIsRuleArea() and z.GetDoNotAllowZoneFills() and z.GetDoNotAllowVias()]
    check("TH-05", not vias_under and len(keep) == 1, f"vias under the body: {vias_under}; F.Cu keepout rule areas: {len(keep)}")
    holes = sorted((round(toMM(f.GetPosition().x), 2), round(toMM(f.GetPosition().y), 2)) for f in b.GetFootprints()
                   if f.GetReference().startswith("H"))
    jx, jy = pos("j_base")
    w, h = outline_mm()
    check("TH-06", pos(u) == (7.0, 9.0) and holes == [(1.6, 1.6), (12.4, 1.6)] and fp["j_base"].IsFlipped()
          and (w, h) == (14.0, 18.0),
          f"sensor at {pos(u)}, holes {holes}, J1 on back: {fp['j_base'].IsFlipped()} at ({jx:.2f}, {jy:.2f}), "
          f"board {w} x {h} mm")

fails = 0
for rid, ok, ev in results:
    fails += not ok
    print(f"{rid} {'met' if ok else 'NOT MET'} | {ev}")
print(f"{board}: {len(results) - fails}/{len(results)} design requirements met")
sys.exit(1 if fails else 0)
