"""v1.2 piece = v1.1 piece + a filter in the 3.3 V feed of the TUSS4470 (R63 4.7 ohm in series, C14 1 uF -> 10 uF).

Why: the TUSS4470 runs its whole receiver from VDD (11.5 mA; data sheet section 9: "this supply should be stable ... TI recommends
an LDO"). Here VDD comes straight from the TPS63020, which is in power-save mode below about 100 mA of load: its output moves
between +2.5 % and +3.5 % (33 mV steps, recharged in a few microseconds, every 0.1 to 0.3 ms). R63 with C14 (10 uF, about 7 uF at
3.3 V) is a low-pass at about 5 kHz: 32 dB less of that at 200 kHz. DC drop 54 mV at 11.5 mA (VDD stays above the 3.1 V minimum).

What moves to the new net TVDD: U1 pin 10, C13, C14, the NCS pull-up R34 and ADS7042 pin 1 (they hang on the same branch).
Copper: the branch used to leave the 3V3 via at (22.21, 6.41) on the back; it now leaves C31's pad on the front, through R63.
usage: eco_v12.py piece_v11.kicad_pcb out.kicad_pcb"""
import pcbnew, sys, math, json, os
from pcbnew import FromMM as mm, ToMM as T, VECTOR2I
src, dst = sys.argv[1], sys.argv[2]
b = pcbnew.LoadBoard(src)
for z in b.Zones():
    if not z.GetIsRuleArea(): z.UnFill()
LIB = "/usr/share/kicad/footprints"; OLD, NEW = "3V3", "TVDD"; F, B = pcbnew.F_Cu, pcbnew.B_Cu
def net(name):
    ni = b.GetNetInfo().GetNetItem(name)
    if ni is None or ni.GetNetCode() <= 0 and name:
        ni = pcbnew.NETINFO_ITEM(b, name); b.Add(ni); ni = b.GetNetInfo().GetNetItem(name)
    return ni
def track(n, layer, pts, w=0.25):
    out = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b); t.SetStart(VECTOR2I(mm(x0), mm(y0))); t.SetEnd(VECTOR2I(mm(x1), mm(y1))); t.SetWidth(mm(w)); t.SetLayer(layer); t.SetNet(net(n)); b.Add(t); out.append(t)
    return out
def via(n, x, y):
    v = pcbnew.PCB_VIA(b); v.SetPosition(VECTOR2I(mm(x), mm(y))); v.SetWidth(mm(0.6)); v.SetDrill(mm(0.3)); v.SetViaType(pcbnew.VIATYPE_THROUGH); v.SetLayerPair(F, B); v.SetNet(net(n)); b.Add(v); return v
def ends(t): return (round(T(t.GetStart().x), 2), round(T(t.GetStart().y), 2)), (round(T(t.GetEnd().x), 2), round(T(t.GetEnd().y), 2))
def take(layer, a, e):
    """remove the one track of net 3V3 on this layer between these two points"""
    hit = [t for t in b.GetTracks() if t.GetClass() == "PCB_TRACK" and t.GetNetname() == OLD and t.GetLayer() == layer and set(ends(t)) == {a, e}]
    assert len(hit) == 1, (layer, a, e, len(hit)); b.Remove(hit[0]); return hit[0]
TRASH = [take(F, (23.20, 6.98), (27.20, 10.97)),          # front: C31 -> R34 diagonal (replaced below, through R63)
         take(B, (22.31, 6.41), (22.21, 6.41)),           # back: the stub from the 3V3 via to the chip's branch
         take(B, (32.61, 16.71), (22.31, 6.41))]          # back: the branch itself (its far part is put back below)

# ---- R63, 0603, parallel to the old diagonal and 0.86 mm to its lower left, in the empty triangle below C31
# (pads 0.77 mm clear of the USB D+ track; its outline clear of C31's and of the USB socket's)
S2 = math.sqrt(0.5); P1 = (23.45, 8.45); P2 = (P1[0] + 1.65 * S2, P1[1] + 1.65 * S2); CEN = ((P1[0] + P2[0]) / 2, (P1[1] + P2[1]) / 2); ROT = -45.0
fp = pcbnew.FootprintLoad(LIB + "/Resistor_SMD.pretty", "R_0603_1608Metric"); fp.SetReference("R63"); fp.SetValue("4R7")
fp.SetPosition(VECTOR2I(mm(CEN[0]), mm(CEN[1]))); fp.SetOrientationDegrees(ROT); fp.SetProperty("LCSC", "C23164")
for p in fp.Pads(): p.SetNet(net(OLD if p.GetNumber() == "1" else NEW))
b.Add(fp)
got = {p.GetNumber(): (T(p.GetPosition().x), T(p.GetPosition().y)) for p in fp.Pads()}
assert math.dist(got["1"], P1) < 0.01 and math.dist(got["2"], P2) < 0.01, got
VN = (25.90, 10.00)                                        # new via, on the line of the old back-side branch (y = x - 15.9)
track(OLD, F, [(23.20, 6.98), (23.20, 8.20), P1])          # C31 pad 1 -> R63 pad 1
track(NEW, F, [P2, (round(P2[1] + 15.9, 3), P2[1]), VN, (26.87, 10.97), (27.20, 10.97)])      # R63 pad 2 -> via -> the old track to R34
via(NEW, *VN); track(NEW, B, [VN, (32.61, 16.71)])         # via -> the old branch to the chip, back side

# ---- everything downstream of R63 changes its name: walk the copper that hangs together, starting from the new pieces
def pseg(p, a, e):
    d = math.hypot(e[0] - a[0], e[1] - a[1]); t = 0 if d == 0 else max(0, min(1, ((p[0] - a[0]) * (e[0] - a[0]) + (p[1] - a[1]) * (e[1] - a[1])) / d / d))
    return math.hypot(a[0] + t * (e[0] - a[0]) - p[0], a[1] + t * (e[1] - a[1]) - p[1])
def touch(u, v):
    if u.GetClass() == "PCB_VIA" and v.GetClass() == "PCB_VIA": return False
    if u.GetClass() == "PCB_VIA": u, v = v, u
    a, e = (T(u.GetStart().x), T(u.GetStart().y)), (T(u.GetEnd().x), T(u.GetEnd().y))
    if v.GetClass() == "PCB_VIA": return pseg((T(v.GetPosition().x), T(v.GetPosition().y)), a, e) < 0.31
    if u.GetLayer() != v.GetLayer(): return False
    c, d = (T(v.GetStart().x), T(v.GetStart().y)), (T(v.GetEnd().x), T(v.GetEnd().y))
    return min(pseg(a, c, d), pseg(e, c, d), pseg(c, a, e), pseg(d, a, e)) < 0.13
old = [t for t in b.GetTracks() if t.GetNetname() == OLD]; front = [t for t in b.GetTracks() if t.GetNetname() == NEW]; moved = []
while front:
    u = front.pop()
    for v in list(old):
        if touch(u, v): old.remove(v); v.SetNet(net(NEW)); moved.append(v); front.append(v)
new_cu = [t for t in b.GetTracks() if t.GetNetname() == NEW]; hit = set(); WANT = {"U1.10", "C13.1", "C14.1", "U8.1", "R34.1", "R63.2"}
for f in b.GetFootprints():
    for p in f.Pads():
        if p.GetNetname() not in (OLD, NEW): continue
        q = p.GetBoundingBox(); x0, x1, y0, y1 = T(q.GetLeft()) - 0.02, T(q.GetRight()) + 0.02, T(q.GetTop()) - 0.02, T(q.GetBottom()) + 0.02; lay = B if f.GetLayer() == B else F
        on = False
        for t in new_cu:
            if t.GetClass() == "PCB_VIA": pts = [(T(t.GetPosition().x), T(t.GetPosition().y))]
            elif t.GetLayer() == lay or p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH: pts = [(T(t.GetStart().x), T(t.GetStart().y)), (T(t.GetEnd().x), T(t.GetEnd().y))]
            else: pts = []
            if any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in pts): on = True
        if on: hit.add(f.GetReference() + "." + p.GetNumber()); p.SetNet(net(NEW))
assert hit == WANT, ("pads on the new net", sorted(hit))
c14 = b.FindFootprintByReference("C14"); c14.SetValue("10uF"); c14.SetProperty("LCSC", "C19702")
pcbnew.SaveBoard(dst, b)
json.dump(dict(placed={"R63": [round(CEN[0], 3), round(CEN[1], 3), ROT]}, via=VN), open(os.path.join(os.path.dirname(os.path.abspath(dst)), "piece_v12.json"), "w"))
print("v1.2 piece: R63 at (%.2f, %.2f), %d old tracks and vias moved to %s, pads %s" % (CEN[0], CEN[1], len(moved), NEW, sorted(hit)))
