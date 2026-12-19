"""Route the controller strip with a small two-layer maze router (F.Cu and B.Cu, vias allowed, In2 left alone): every
lane via is connected to its Pico pin, whose plated hole joins the three pieces. Pieces and tabs are not touched.
usage: route_strip2.py panel_u.kicad_pcb out.kicad_pcb"""
import pcbnew, sys, os, math, heapq, json
from pcbnew import FromMM as mm, ToMM as T, VECTOR2I
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design as D
src, dst = sys.argv[1], sys.argv[2]
b = pcbnew.LoadBoard(src)
for z in b.Zones():
    if not z.GetIsRuleArea(): z.UnFill()
for f in b.GetFootprints():          # strip parts: no designator on the silkscreen except the three resistors
    if f.GetReference().startswith(("MB", "H4", "U401", "J40")): f.Reference().SetVisible(False); f.Value().SetVisible(False)
    if f.GetReference().startswith("R40"): f.Value().SetVisible(False)
    if f.GetReference() in ("R404", "R405", "R406", "R407"): f.Reference().SetVisible(False)       # 2.54 mm apart: one common label instead (panel.py)
Hb = T(b.GetBoardEdgesBoundingBox().GetBottom()); SH = Hb - 55.0; VIA_Y = SH - 1.4; Wb = 178.0
STEP = 0.1; GW = int(Wb / STEP) + 1; GH = int(SH / STEP) + 1
LAY = {"F": pcbnew.F_Cu, "B": pcbnew.B_Cu, "2": pcbnew.In2_Cu}
def net(n): return b.GetNetInfo().GetNetItem(n)
def track(n, layer, pts, w):
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b); t.SetStart(VECTOR2I(mm(x0), mm(y0))); t.SetEnd(VECTOR2I(mm(x1), mm(y1))); t.SetWidth(mm(w)); t.SetLayer(layer); t.SetNet(net(n)); b.Add(t)
def via(n, x, y):
    v = pcbnew.PCB_VIA(b); v.SetPosition(VECTOR2I(mm(x), mm(y))); v.SetWidth(mm(0.6)); v.SetDrill(mm(0.3)); v.SetViaType(pcbnew.VIATYPE_THROUGH); v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); v.SetNet(net(n)); b.Add(v)
def padxy(ref, num, tht=None):
    for p in b.FindFootprintByReference(ref).Pads():
        if p.GetNumber() == str(num) and (tht is None or (p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH) == tht): return (T(p.GetPosition().x), T(p.GetPosition().y))

# ================= structured part: lanes (In2) -> trunks (B.Cu rows under the Pico) -> Pico pins (F.Cu drops) =================
S = json.load(open(os.path.join(os.path.dirname(os.path.abspath(src)), "strip_parts.json"))); PICO = {int(k): v for k, v in S["U401"]["pins"].items() if v}
PIN = {}
for n_, v in PICO.items(): PIN.setdefault(v, []).append(n_)
SHARED = {"SCLK", "SDI", "ADC_CS", "TS_IO1", "TS_IO2", "EN_B", "VDRV_EXT", "VBUS"}
ROWS = ["VBUS", "A/VOUT", "B/VOUT", "C/VOUT", "EN_B", "VDRV_EXT", "SCLK", "SDI", "TS_IO1", "TS_IO2", "OUT3R_A", "OUT3R_B", "OUT3R_C", "ADC_CS",
        "A/SDO", "B/SDO", "C/SDO", "A/NCS", "B/NCS", "C/NCS"]
ROWY = {n: round(5.0 + 0.7 * i, 2) for i, n in enumerate(ROWS)}
PX0 = padxy("U401", 1, tht=True)[0]; YB = padxy("U401", 1, tht=True)[1]; YT = padxy("U401", 40, tht=True)[1]
GAPS = [round(PX0 - 1.57, 2)] + [round(PX0 + 1.27 + 2.54 * j, 2) for j in range(11)]          # between the pins of the bottom row
PY = SH + 2.0; SLOT = list(D.TAB_SLOTS.items()); taps = {}                                   # net -> x of every junction on its trunk
def W_(n): return 0.3 if n == "VBUS" else 0.2
for k, L in enumerate("ABC"):
    for i, (n, sx) in enumerate(SLOT):
        nn = n if n in SHARED else L + "/" + n; x = round(60.0 * k + sx, 2); tn = ("OUT3R_" + L) if n == "OUT3" else nn; yr = ROWY[tn]; rp = None
        if n == "OUT3":                                        # lane -> via -> series resistor (F) -> F riser -> trunk
            r = "R40%d" % (k + 1); p1 = padxy(r, 1); p2 = padxy(r, 2); va = (x, round(p1[1] + 1.6, 2))
            track(nn, pcbnew.In2_Cu, [(x, PY + 0.5), va], 0.2); via(nn, *va); track(nn, pcbnew.F_Cu, [va, p1], 0.25)
            if L == "B": xg = GAPS[i]; track(tn, pcbnew.F_Cu, [p2, (x, 24.6), (xg, 24.6), (xg, yr)], 0.25); x = xg
            else: track(tn, pcbnew.F_Cu, [p2, (x, yr)], 0.25)
        elif L == "B":                                         # under the Pico: jog on In2 to a gap between two pins, then straight up
            xg = GAPS[i]; yl = round(23.2 + 0.45 * i, 2); track(nn, pcbnew.In2_Cu, [(x, PY + 0.5), (x, yl), (xg, yl), (xg, yr)], W_(n)); x = xg
        else: track(nn, pcbnew.In2_Cu, [(x, PY + 0.5), (x, yr)], W_(n))
        via(tn, x, yr); taps.setdefault(tn, []).append(x)
SER = {v["pins"]["2"]: r for r, v in S.items() if r.startswith("R40") and v["pins"]["1"].endswith("_P")}      # v1.2: trunk net -> series resistor at the Pico pin
for tn, yr in ROWY.items():                                    # Pico pin -> F drop (through its series resistor, if it has one) -> via on the trunk
    if tn in SER:
        pin = PIN[tn + "_P"][0]; px, py = padxy("U401", pin, tht=True); p1 = padxy(SER[tn], 1); p2 = padxy(SER[tn], 2)
        assert abs(p1[0] - px) < 0.01 and abs(p2[0] - px) < 0.01 and yr < p2[1] < p1[1] < py, (tn, p1, p2, px, py, yr)
        track(tn + "_P", pcbnew.F_Cu, [(px, py), p1], 0.25); track(tn, pcbnew.F_Cu, [p2, (px, yr)], 0.25); via(tn, px, yr); taps[tn].append(px)
    else:
        pin = PIN[tn][0]; px, py = padxy("U401", pin, tht=True); track(tn, pcbnew.F_Cu, [(px, py), (px, yr)], 0.4 if tn == "VBUS" else 0.25); via(tn, px, yr); taps[tn].append(px)
    track(tn, pcbnew.B_Cu, [(min(taps[tn]), yr), (max(taps[tn]), yr)], 0.4 if tn == "VBUS" else 0.25)
print("structured: %d trunks, lanes %d" % (len(ROWY), sum(len(v) - 1 for v in taps.values())))

def obstacles(layer):
    """(kind, geometry, net) of everything on this layer inside the strip"""
    o = []
    for f in b.GetFootprints():
        for p in f.Pads():
            y = T(p.GetPosition().y)
            if y > SH + 1: continue
            a = p.GetAttribute()
            if a == pcbnew.PAD_ATTRIB_SMD and not p.IsOnLayer(layer): continue
            q = p.GetBoundingBox(); o.append(("r", (T(q.GetLeft()), T(q.GetTop()), T(q.GetRight()), T(q.GetBottom())), p.GetNetname() or "~"))
    for t in b.GetTracks():
        if t.GetClass() == "PCB_VIA":
            if T(t.GetPosition().y) < SH + 1: o.append(("c", (T(t.GetPosition().x), T(t.GetPosition().y), T(t.GetWidth()) / 2), t.GetNetname()))
        elif t.GetLayer() == layer and min(T(t.GetStart().y), T(t.GetEnd().y)) < SH:
            a, e = t.GetStart(), t.GetEnd(); n = max(2, int(math.hypot(T(e.x - a.x), T(e.y - a.y)) / 0.1) + 1)
            for k in range(n + 1): o.append(("c", (T(a.x) + T(e.x - a.x) * k / n, T(a.y) + T(e.y - a.y) * k / n, T(t.GetWidth()) / 2), t.GetNetname()))
    return o
OB = {k: obstacles(l) for k, l in LAY.items()}
import numpy as np
YY, XX = np.mgrid[0:GH, 0:GW]
def grid(layer, n, half):
    g = np.zeros((GH, GW), dtype=np.uint8); m = 0.2 + half + 0.03
    g[:, :7] = 1; g[:, GW - 7:] = 1; g[:7, :] = 1; g[GH - 8:, :] = 1          # 0.5 mm edge keep-out + margin; bottom: the tab side
    for kind, geo, on in OB[layer]:
        if on == n: continue
        if kind == "r":
            x0, y0, x1, y1 = geo
            g[max(0, int(math.ceil((y0 - m) / STEP))):max(0, int((y1 + m) / STEP) + 1), max(0, int(math.ceil((x0 - m) / STEP))):max(0, int((x1 + m) / STEP) + 1)] = 1
        else:
            x, y, r = geo; rr = r + m; ir = int(rr / STEP) + 1; cx, cy = round(x / STEP), round(y / STEP)
            j0, j1, i0, i1 = max(0, cy - ir), min(GH, cy + ir + 1), max(0, cx - ir), min(GW, cx + ir + 1)
            if j0 >= j1 or i0 >= i1: continue
            sub = ((XX[j0:j1, i0:i1] * STEP - x) ** 2 + (YY[j0:j1, i0:i1] * STEP - y) ** 2) <= rr * rr
            g[j0:j1, i0:i1][sub] = 1
    return bytearray(g.tobytes())
DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]
VIA_COST = 14.0
def astar(gt, gv, srcs, tgt):
    """A* over (cell, layer) for the two outer layers; a layer change is a via (allowed where gv is free on both layers)"""
    tx, ty = round(tgt[0] / STEP), round(tgt[1] / STEP); pq = []; best = {}; par = {}; adir = {}
    for l in (0, 1):
        for dx in range(-3, 4):
            for dy in range(-3, 4): gt[l][(ty + dy) * GW + tx + dx] = 0
    def h(i, j):
        dx, dy = abs(i - tx), abs(j - ty); return max(dx, dy) + 0.4142 * min(dx, dy)
    for (sx, sy) in srcs:
        i, j = round(sx / STEP), round(sy / STEP)
        for l in (0, 1): gt[l][j * GW + i] = 0; best[(i, j, l)] = 0; adir[(i, j, l)] = -1; par[(i, j, l)] = None; heapq.heappush(pq, (h(i, j), 0, i, j, l))
    while pq:
        f, c, i, j, l = heapq.heappop(pq)
        if best.get((i, j, l), 1e18) < c: continue
        if (i, j) == (tx, ty):
            path = []; k = (i, j, l)
            while k is not None: path.append((round(k[0] * STEP, 2), round(k[1] * STEP, 2), k[2])); k = par[k]
            return path[::-1]
        d = adir[(i, j, l)]; g = gt[l]
        for nd, (dx, dy) in enumerate(DIRS):
            ni, nj = i + dx, j + dy
            if not (0 <= ni < GW and 0 <= nj < GH) or g[nj * GW + ni]: continue
            if dx and dy and (g[j * GW + ni] or g[nj * GW + i]): continue
            turn = 0 if d < 0 else min((nd - d) % 8, (d - nd) % 8)
            if turn > 2: continue
            nc = c + (1.4142 if dx and dy else 1.0) + 0.6 * turn
            if nc < best.get((ni, nj, l), 1e18) - 1e-9:
                best[(ni, nj, l)] = nc; adir[(ni, nj, l)] = nd; par[(ni, nj, l)] = (i, j, l); heapq.heappush(pq, (nc + h(ni, nj), nc, ni, nj, l))
        o = 1 - l; k = j * GW + i
        if not gv[0][k] and not gv[1][k] and not gt[o][k]:
            nc = c + VIA_COST
            if nc < best.get((i, j, o), 1e18) - 1e-9:
                best[(i, j, o)] = nc; adir[(i, j, o)] = -1; par[(i, j, o)] = (i, j, l); heapq.heappush(pq, (nc + h(i, j), nc, i, j, o))
    return None
def simplify(path):
    out = [path[0]]
    for a, c_, d_ in zip(path, path[1:], path[2:]):
        if abs((c_[0] - a[0]) * (d_[1] - c_[1]) - (c_[1] - a[1]) * (d_[0] - c_[0])) > 1e-9: out.append(c_)
    out.append(path[-1]); return out
LOG = []; LL = ("F", "B")
def connect(n, a, t, layers=None, w=0.25):
    gt = [grid(k, n, w / 2) for k in LL]; gv = [grid(k, n, 0.3) for k in LL]
    g2 = grid("2", n, 0.3)                                   # a via also crosses In2: stay clear of the lanes there
    for k in range(len(gv[0])):
        if g2[k]: gv[0][k] = 1
    p = astar(gt, gv, [a], t)
    if not p: LOG.append((n, "FAILED", 0, 0)); print(LOG[-1], flush=True); return None
    runs = []; cur = [p[0]]
    for q in p[1:]:
        if q[2] != cur[-1][2]: runs.append(cur); cur = [q]
        else: cur.append(q)
    runs.append(cur); length = 0; nv = 0
    for r_i, run in enumerate(runs):
        k = LL[run[0][2]]; pts = simplify([(x, y) for x, y, l in run]) if len(run) > 1 else [(run[0][0], run[0][1])]
        if len(pts) > 1:
            track(n, LAY[k], pts, w)
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                m_ = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.1) + 1); length += math.hypot(x1 - x0, y1 - y0)
                for q in range(m_ + 1): OB[k].append(("c", (x0 + (x1 - x0) * q / m_, y0 + (y1 - y0) * q / m_, w / 2), n))
        if r_i < len(runs) - 1:
            vx, vy = run[-1][0], run[-1][1]; via(n, vx, vy); nv += 1
            for kk in LAY: OB[kk].append(("c", (vx, vy, 0.3), n))
    LOG.append((n, "ok", round(length, 1), nv)); print(LOG[-1], flush=True); return True

JOBS = []
for nn, ref, pin in (("GPS_RX", "J404", 4), ("GPS_TX", "J404", 5), ("IMU_SDA", "J403", 3), ("IMU_SCL", "J403", 4), ("GPS_PPS", "J404", 6), ("P3V3", "J403", 1), ("P3V3", "J404", 2), ("VBUS", "J404", 1)):
    JOBS.append((nn, padxy(ref, pin), (max(taps["VBUS"]), ROWY["VBUS"]) if nn == "VBUS" else padxy("U401", PIN[nn][0], tht=True), 0.4 if nn in ("VBUS", "P3V3") else 0.25))
SEED = int(os.environ.get("SEED", "0"))
if SEED:                                   # the router has no rip-up: the order decides; try several and keep a complete one
    import random; random.Random(SEED).shuffle(JOBS)
for nn, a_, t_, w_ in JOBS:
    if connect(nn, a_, t_, None, w_) is None and SEED: print("failed: early stop"); sys.exit(1)
print("failed:", [x[0] for x in LOG if x[1] == "FAILED"], " tracks %.0f mm, vias %d" % (sum(x[2] for x in LOG), sum(x[3] for x in LOG)))
pcbnew.ZONE_FILLER(b).Fill(b.Zones()); pcbnew.SaveBoard(dst, b)
