"""v1.1 piece = routed v1.0 board + engineering changes (no re-route of the existing copper).
  1. transformer links -> solder bridges (parts fitted by JLC, bridge left open): SJ42, SJ43, SJ46, SJ54, SJ48, SJ53, SJ59
  2. CFLT in series with a 0R link (R62): remove it to let the carrier through to the ADC
  3. OUT3 (zero-cross) wired: U1.1 -> In2 -> tab, and -> ESP32 IO35 (pad 28)
  4. tab bus on In2 (inner layer 2): 12 nets brought to the top edge, x = 2.4 ... 20.0 mm, one per mouse-bite web
usage: eco_piece.py base.kicad_pcb out.kicad_pcb"""
import pcbnew, sys, math, heapq, json
from pcbnew import FromMM as mm, ToMM as T, VECTOR2I
src, dst = sys.argv[1], sys.argv[2]
b = pcbnew.LoadBoard(src)
for z in b.Zones():
    if not z.GetIsRuleArea(): z.UnFill()
LIB = "/usr/share/kicad/footprints"

def net(name):
    ni = b.GetNetInfo().GetNetItem(name)
    if ni is None or ni.GetNetCode() <= 0 and name:
        ni = pcbnew.NETINFO_ITEM(b, name); b.Add(ni); ni = b.GetNetInfo().GetNetItem(name)
    return ni
def FP(ref): return b.FindFootprintByReference(ref)
def padpos(ref, num):
    for p in FP(ref).Pads():
        if p.GetNumber() == str(num): return (T(p.GetPosition().x), T(p.GetPosition().y))
def track(n, layer, pts, w=0.2):
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b); t.SetStart(VECTOR2I(mm(x0), mm(y0))); t.SetEnd(VECTOR2I(mm(x1), mm(y1)))
        t.SetWidth(mm(w)); t.SetLayer(layer); t.SetNet(net(n)); b.Add(t)
def via(n, x, y):
    v = pcbnew.PCB_VIA(b); v.SetPosition(VECTOR2I(mm(x), mm(y))); v.SetWidth(mm(0.6)); v.SetDrill(mm(0.3))
    v.SetViaType(pcbnew.VIATYPE_THROUGH); v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); v.SetNet(net(n)); b.Add(v)

def sj(ref, c, rot, pads, value="open"):
    """solder-bridge footprint: pads = [(u, length, width, net)] along the local x axis (same convention as a 0603)"""
    fp = pcbnew.FOOTPRINT(b); fp.SetFPID(pcbnew.LIB_ID("SonarPod", "SolderBridge_gap0.3")); fp.SetAttributes(pcbnew.FP_SMD | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    for i, (u, L, W, n) in enumerate(pads, 1):
        p = pcbnew.PAD(fp); p.SetNumber(str(i)); p.SetShape(pcbnew.PAD_SHAPE_ROUNDRECT); p.SetRoundRectRadiusRatio(0.25); p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        p.SetSize(VECTOR2I(mm(L), mm(W))); p.SetPos0(VECTOR2I(mm(u), 0)); p.SetPosition(VECTOR2I(mm(u), 0))
        p.SetLayerSet(pcbnew.PAD.SMDMask()); p.SetNet(net(n)); fp.Add(p)
    fp.SetReference(ref); fp.SetValue(value)
    fp.SetPosition(VECTOR2I(mm(c[0]), mm(c[1]))); fp.SetOrientationDegrees(rot); b.Add(fp)
    return fp
def lib(ref, libname, name, c, rot, nets_, value, lcsc):
    fp = pcbnew.FootprintLoad(LIB + "/" + libname + ".pretty", name); fp.SetReference(ref); fp.SetValue(value)
    fp.SetPosition(VECTOR2I(mm(c[0]), mm(c[1]))); fp.SetOrientationDegrees(rot); fp.SetProperty("LCSC", lcsc)
    for p in fp.Pads(): p.SetNet(net(nets_[int(p.GetNumber()) - 1]))
    b.Add(fp); return fp
def old2(ref):
    """centre, rotation, axis (pad1 -> pad2 unit vector), nets of a 2-pad part; the part is removed"""
    f = FP(ref); p1, p2 = padpos(ref, 1), padpos(ref, 2); n = [p.GetNetname() for p in sorted(f.Pads(), key=lambda p: p.GetNumber())]
    c = ((p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2); d = math.hypot(p2[0] - p1[0], p2[1] - p1[1]); ax = ((p2[0] - p1[0]) / d, (p2[1] - p1[1]) / d)
    rot = f.GetOrientationDegrees(); b.Remove(f); TRASH.append(f); return c, rot, ax, n, p1, p2
def at(c, ax, u): return (c[0] + ax[0] * u, c[1] + ax[1] * u)
PLACED = {}; TRASH = []      # ref -> (x, y, rot) for design.py / CPL

# ---- 1a. plain 0R links -> open solder bridges (0603 pads grown inward to a 0.3 mm gap) ----
for ref, new in (("R48", "SJ48"), ("R53", "SJ53"), ("R59", "SJ59")):
    c, rot, ax, n, p1, p2 = old2(ref)
    sj(new, c, rot, [(-0.6875, 1.075, 0.95, n[0]), (0.6875, 1.075, 0.95, n[1])]); PLACED[new] = (c[0], c[1], rot)
# ---- 1b. link resistors -> 0402 resistor (fitted) + open bridge on the pad-1 side, inside the old 0603 outline ----
for ref, new, mid, val, lcsc in (("R42", "SJ42", "GAX", "10R", "C25077"), ("R43", "SJ43", "GBX", "10R", "C25077")):
    c, rot, ax, n, p1, p2 = old2(ref)
    cs = at(c, ax, -0.5275); sj(new, cs, rot, [(-0.4225, 0.55, 0.8, n[0]), (0.4225, 0.54, 0.64, mid)]); PLACED[new] = (cs[0], cs[1], rot)
    cr = at(c, ax, 0.405); lib(ref, "Resistor_SMD", "R_0402_1005Metric", cr, rot, [mid, n[1]], val, lcsc); PLACED[ref] = (cr[0], cr[1], rot)
    track(n[0], pcbnew.F_Cu, [p1, at(c, ax, -0.95)], 0.25); track(n[1], pcbnew.F_Cu, [p2, at(c, ax, 0.915)], 0.25)
# R54 (FB_B bottom / VBOOST top): bridge on the VBOOST side, everything 0.3 mm lower so the VBOOST trace (y 36.94) stays clear
c, rot, ax, n, p1, p2 = old2("R54")            # ax points up (pad 1 FB_B at the bottom)
sj("SJ54", (46.25, 37.2725), rot, [(-0.4225, 0.54, 0.64, "FBX"), (0.4225, 0.55, 0.8, "VBOOST")]); PLACED["SJ54"] = (46.25, 37.2725, rot)
lib("R54", "Resistor_SMD", "R_0402_1005Metric", (46.25, 38.205), rot, ["FB_B", "FBX"], "100k", "C25741"); PLACED["R54"] = (46.25, 38.205, rot)
for t in list(b.GetTracks()):                  # the FB_B stub came in diagonally across the new middle pad: bring it in from the left
    if t.GetClass() != "PCB_VIA" and t.GetNetname() == "FB_B" and t.GetLayer() == pcbnew.F_Cu:
        a, e = (T(t.GetStart().x), T(t.GetStart().y)), (T(t.GetEnd().x), T(t.GetEnd().y))
        if {(round(a[0], 2), round(a[1], 1)), (round(e[0], 2), round(e[1], 1))} == {(45.55, 37.6), (46.25, 38.3)}:
            b.Remove(t); TRASH.append(t); lo = a if a[0] < e[0] else e
            track("FB_B", pcbnew.F_Cu, [lo, (45.55, 38.3), (45.9, 38.65), (46.25, 38.65)], 0.25)
# ---- 1c. R46 (0805, stays): bridge SJ46 cut into its VBOOST feed trace ----
p1 = padpos("R46", 1)
for p in FP("R46").Pads():
    if p.GetNumber() == "1": p.SetNet(net("VBX46"))
for t in list(b.GetTracks()):
    if t.GetClass() == "PCB_VIA" or t.GetLayer() != pcbnew.F_Cu or t.GetNetname() != "VBOOST": continue
    xs = sorted((T(t.GetStart().x), T(t.GetEnd().x))); ys = (T(t.GetStart().y), T(t.GetEnd().y))
    if abs(ys[0] - 35.5) < 0.02 and abs(ys[1] - 35.5) < 0.02 and xs[0] > 40.5 and xs[1] < 43.6:
        w = T(t.GetWidth()); b.Remove(t); TRASH.append(t)
        track("VBX46", pcbnew.F_Cu, [(xs[0], 35.5), (41.6, 35.5)], w); track("VBOOST", pcbnew.F_Cu, [(42.8, 35.5), (xs[1], 35.5)], w)
sj("SJ46", (42.2, 35.5), 0, [(-0.6, 0.9, 1.0, "VBX46"), (0.6, 0.9, 1.0, "VBOOST")]); PLACED["SJ46"] = (42.2, 35.5, 0)
# ---- 2. CFLT (C17, now 0402) in series with R62 0R 0402 to GND ----
c, rot, ax, n, p1, p2 = old2("C17")
lib("C17", "Capacitor_SMD", "C_0402_1005Metric", at(c, ax, -0.51), rot, [n[0], "FLTX"], "3.3nF", "C1536"); PLACED["C17"] = (*at(c, ax, -0.51), rot)
lib("R62", "Resistor_SMD", "R_0402_1005Metric", at(c, ax, 0.48), rot, ["FLTX", n[1]], "0R", "C17168"); PLACED["R62"] = (*at(c, ax, 0.48), rot)
track(n[0], pcbnew.F_Cu, [p1, at(c, ax, -0.99)], 0.25); track(n[1], pcbnew.F_Cu, [p2, at(c, ax, 0.99)], 0.25)

# ---- 3. OUT3 and the new vias ----
for p in FP("U1").Pads():
    if p.GetNumber() == "1": p.SetNet(net("OUT3"))
for p in FP("U4").Pads():
    if p.GetNumber() == "28": p.SetNet(net("OUT3"))
U1V = (38.4, 12.1); V1 = (18.4, 1.1); V3 = (5.8, 19.83); ENV = (12.84, 20.8)
track("OUT3", pcbnew.F_Cu, [(38.5, 13.06), (38.5, 12.5), U1V]); via("OUT3", *U1V)
via("OUT3", *V1); via("OUT3", *V3)
track("OUT3", pcbnew.F_Cu, [V1, (6.6, 1.1), (5.8, 1.9), V3])                      # F hop under the LoRa module
track("OUT3", pcbnew.B_Cu, [V3, padpos("U4", 28)])
via("EN_B", *ENV); track("EN_B", pcbnew.B_Cu, [ENV, padpos("U4", 20)], 0.25)
for t in list(b.GetTracks()):          # GND stitching vias in the way of the tab lanes
    if t.GetClass() == "PCB_VIA" and t.GetNetname() == "GND" and abs(T(t.GetPosition().y) - 1.5) < 0.05 and 3 < T(t.GetPosition().x) < 18: b.Remove(t); TRASH.append(t)

# ---- 4. tab bus on In2: maze router (0.1 mm grid, 8 directions) ----
STEP = 0.1; GW, GH = 581, 531
SLOTS = ["VOUT", "ADC_CS", "EN_B", "VDRV_EXT", "TS_IO2", "TS_IO1", "SDO", "SDI", "SCLK", "NCS", "OUT3", "VBUS"]
SLOTX = {n: round(2.4 + 1.6 * i, 2) for i, n in enumerate(SLOTS)}
ORDER = sys.argv[3].split(",") if len(sys.argv) > 3 else ["NCS", "SCLK", "SDI", "SDO", "TS_IO1", "TS_IO2", "OUT3", "VBUS", "VDRV_EXT", "EN_B", "ADC_CS", "VOUT"]
obst = []      # (x, y, r, net)
for t in b.GetTracks():
    if t.GetClass() == "PCB_VIA": obst.append((T(t.GetPosition().x), T(t.GetPosition().y), T(t.GetWidth()) / 2, t.GetNetname()))
for f in b.GetFootprints():
    for p in f.Pads():
        if p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
            r = max(T(p.GetSize().x), T(p.GetSize().y), T(p.GetDrillSize().x), T(p.GetDrillSize().y)) / 2
            obst.append((T(p.GetPosition().x), T(p.GetPosition().y), r, p.GetNetname() or "~" + f.GetReference()))
def disk(grid, x, y, r):
    ir = int(r / STEP) + 1; cx, cy = round(x / STEP), round(y / STEP)
    for j in range(max(0, cy - ir), min(GH, cy + ir + 1)):
        for i in range(max(0, cx - ir), min(GW, cx + ir + 1)):
            if (i * STEP - x) ** 2 + (j * STEP - y) ** 2 <= r * r: grid[j * GW + i] = 1
routed = []    # (net, [(x, y) cells])
DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]
WIDTH = {"VBUS": 0.3}
def route(n, sources, target):
    w = WIDTH.get(n, 0.2)
    g = bytearray(GW * GH)
    for j in range(GH):
        for i in range(GW):
            if i < 6 or i > GW - 7 or j < 5 or j > GH - 7: g[j * GW + i] = 1
    for (x, y, r, on) in obst:
        if on != n: disk(g, x, y, r + 0.2 + w / 2 + 0.03)
    for (on, cells) in routed:
        if on != n:
            for (x, y) in cells: disk(g, x, y, 0.22 + w / 2 + WIDTH.get(on, 0.2) / 2)
    for o, sx in SLOTX.items():        # other nets' lanes at the edge stay free
        if o != n:
            for k in range(5, 16): disk(g, sx, k * STEP, 0.22 + w / 2 + WIDTH.get(o, 0.2) / 2)
    tx, ty = round(target[0] / STEP), round(target[1] / STEP)
    pq = []; best = {}
    for (sx, sy) in sources:
        i, j = round(sx / STEP), round(sy / STEP); g[j * GW + i] = 0
        for d in range(8): best[(i, j, d)] = 0; heapq.heappush(pq, (math.hypot(i - tx, j - ty), 0, i, j, d, None))
    g[ty * GW + tx] = 0
    par = {}
    while pq:
        f, c, i, j, d, pr = heapq.heappop(pq)
        if best.get((i, j, d), 1e18) < c: continue
        par[(i, j, d)] = pr
        if (i, j) == (tx, ty):
            path = []; k = (i, j, d)
            while k is not None: path.append((k[0] * STEP, k[1] * STEP)); k = par[k]
            return path[::-1]
        for nd, (dx, dy) in enumerate(DIRS):
            turn = min((nd - d) % 8, (d - nd) % 8)
            if turn > 2: continue
            ni, nj = i + dx, j + dy
            if g[nj * GW + ni]: continue
            if dx and dy and (g[j * GW + ni] or g[nj * GW + i]): continue
            nc = c + (1.4142 if dx and dy else 1.0) + (0 if turn == 0 else 3.0 * turn)
            if nc < best.get((ni, nj, nd), 1e18):
                best[(ni, nj, nd)] = nc; heapq.heappush(pq, (nc + math.hypot(ni - tx, nj - ty), nc, ni, nj, nd, (i, j, d)))
    return None
def simplify(path):
    out = [path[0]]
    for a, c_, d_ in zip(path, path[1:], path[2:]):
        if abs((c_[0] - a[0]) * (d_[1] - c_[1]) - (c_[1] - a[1]) * (d_[0] - c_[0])) > 1e-9: out.append(c_)
    out.append(path[-1]); return out
fail = []
for n in ORDER:
    srcs = [(x, y) for (x, y, r, on) in obst if on == n and r < 0.35]          # this net's vias
    if n == "OUT3": srcs = [U1V]; tgt = V1
    else: tgt = (SLOTX[n], 0.5)
    p = route(n, srcs, tgt)
    if p is None: fail.append(n); print("FAILED", n); continue
    routed.append((n, p)); pts = simplify(p)
    if n == "OUT3": pts = pts + [(SLOTX[n], 0.5)]
    track(n, pcbnew.In2_Cu, pts, WIDTH.get(n, 0.2))
    L = sum(math.hypot(x1 - x0, y1 - y0) for (x0, y0), (x1, y1) in zip(pts, pts[1:])); print("%-9s %5.1f mm  slot x %.1f" % (n, L, SLOTX[n]))
json.dump({"slots": SLOTX, "placed": PLACED, "fail": fail}, open(dst.replace(".kicad_pcb", ".json"), "w"), indent=1)
pcbnew.SaveBoard(dst, b); print("saved", dst, "failed:", fail)
