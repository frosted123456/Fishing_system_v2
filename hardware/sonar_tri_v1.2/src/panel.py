"""Three-piece board v1.2: 3 x piece v1.1 + controller strip (Pico sockets, motion-sensor and GPS headers), joined by perforated tabs.
Panel frame (mm): strip y 0..30, slot y 30..32, pieces y 32..85; piece k at x = 60 k (k = 0, 1, 2). 178 x 85 mm.
The Pico / Pico W is soldered on pin headers in the middle of the strip (flat mounting would block the USB plug there).
usage: panel.py piece.kicad_pcb out_unrouted.kicad_pcb"""
import pcbnew, sys, re, os, json
from pcbnew import FromMM as mm, ToMM as T, VECTOR2I
from shapely.geometry import box
from shapely.ops import unary_union
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design as D
src, dst = sys.argv[1], sys.argv[2]; work = os.path.dirname(os.path.abspath(dst))
LIB = "/usr/share/kicad/footprints"
SH, GAP, PW, PH, PITCH = 30.0, 2.0, 58.0, 53.0, 60.0
PY = SH + GAP; W = 2 * PITCH + PW; H = PY + PH
SHARED = {"GND", "SCLK", "SDI", "ADC_CS", "TS_IO1", "TS_IO2", "EN_B", "VDRV_EXT", "VBUS"}
LET = "ABC"
BUS_TAB = (0.8, 21.6); MECH_TAB = (35.4, 41.8)
BUS_HOLES = [1.6 + 1.6 * j for j in range(13)]; MECH_HOLES = [36.2 + 1.6 * j for j in range(4)]
VIA_Y = SH - 1.4

# ---------- 1. one renamed, shifted copy of the piece per position ----------
def renum(ref, k):
    m = re.match(r'^([A-Z]+)(\d+)(.*)$', ref); return "%s%d%s" % (m.group(1), int(m.group(2)) + 100 * (k + 1), m.group(3)) if m else ref + LET[k]
for k in range(3):
    b = pcbnew.LoadBoard(src); dx, dy = mm(PITCH * k), mm(PY); trash = []
    for z in b.Zones():
        if not z.GetIsRuleArea(): z.UnFill()
    for code, ni in b.GetNetsByNetcode().items():
        n = ni.GetNetname()
        if n and n not in SHARED: ni.SetNetname(LET[k] + "/" + n)
    for d in list(b.GetDrawings()):
        if d.GetLayer() == pcbnew.Edge_Cuts: b.Remove(d); trash.append(d)
    for f in b.GetFootprints():
        r = f.Reference(); old = f.GetReference()
        if r.IsVisible() and r.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS):       # the printed name stays the plain one
            t = pcbnew.PCB_TEXT(b); t.SetText(old); t.SetLayer(r.GetLayer()); t.SetPosition(r.GetPosition())
            t.SetTextSize(r.GetTextSize()); t.SetTextThickness(r.GetTextThickness()); t.SetTextAngle(r.GetTextAngle())
            t.SetMirrored(r.IsMirrored()); b.Add(t)
        r.SetVisible(False); f.SetReference(renum(old, k))
    for it in list(b.GetFootprints()) + list(b.GetTracks()) + list(b.Zones()) + list(b.GetDrawings()): it.Move(VECTOR2I(dx, dy))
    pcbnew.SaveBoard(os.path.join(work, "_piece%s.kicad_pcb" % LET[k]), b)

# ---------- 2. panel board ----------
p = pcbnew.LoadBoard(os.path.join(work, "_pieceA.kicad_pcb"))
io = pcbnew.IO_MGR.PluginFind(pcbnew.IO_MGR.KICAD_SEXP)
for L in "BC": io.Load(os.path.join(work, "_piece%s.kicad_pcb" % L), p)
def net(name):
    ni = p.GetNetInfo().GetNetItem(name)
    if ni is None or (ni.GetNetCode() <= 0 and name):
        ni = pcbnew.NETINFO_ITEM(p, name); p.Add(ni); ni = p.GetNetInfo().GetNetItem(name)
    return ni
def seg(x0, y0, x1, y1, layer=pcbnew.Edge_Cuts, w=0.1):
    s = pcbnew.PCB_SHAPE(p); s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetStart(VECTOR2I(mm(x0), mm(y0))); s.SetEnd(VECTOR2I(mm(x1), mm(y1))); s.SetLayer(layer); s.SetWidth(mm(w)); p.Add(s)
def text(s_, x, y, size=1.0, layer=pcbnew.F_SilkS, ang=0):
    t = pcbnew.PCB_TEXT(p); t.SetText(s_); t.SetPosition(VECTOR2I(mm(x), mm(y))); t.SetLayer(layer)
    t.SetTextSize(VECTOR2I(mm(size), mm(size))); t.SetTextThickness(mm(0.15 * size)); t.SetTextAngle(pcbnew.EDA_ANGLE(ang, pcbnew.DEGREES_T)); p.Add(t)
def track(n, layer, pts, w=0.2):
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(p); t.SetStart(VECTOR2I(mm(x0), mm(y0))); t.SetEnd(VECTOR2I(mm(x1), mm(y1))); t.SetWidth(mm(w)); t.SetLayer(layer); t.SetNet(net(n)); p.Add(t)
def via(n, x, y):
    v = pcbnew.PCB_VIA(p); v.SetPosition(VECTOR2I(mm(x), mm(y))); v.SetWidth(mm(0.6)); v.SetDrill(mm(0.3)); v.SetViaType(pcbnew.VIATYPE_THROUGH)
    v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); v.SetNet(net(n)); p.Add(v)
def zone(netname, layer, pts, clearance=0.25):
    z = pcbnew.ZONE(p); z.SetNet(net(netname)); z.SetLayerSet(pcbnew.LSET(layer)); z.Outline().NewOutline()
    for (x, y) in pts: z.Outline().Append(mm(x), mm(y))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS); z.SetLocalClearance(mm(clearance)); z.SetMinThickness(mm(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL); z.SetThermalReliefGap(mm(0.3)); z.SetThermalReliefSpokeWidth(mm(0.4)); p.Add(z)
def keepout(layers, pts, vias=False):
    z = pcbnew.ZONE(p); z.SetIsRuleArea(True); ls = pcbnew.LSET()
    for l in layers: ls.AddLayer(l)
    z.SetLayerSet(ls); z.Outline().NewOutline()
    for (x, y) in pts: z.Outline().Append(mm(x), mm(y))
    z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(vias); z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False); z.SetDoNotAllowCopperPour(False); p.Add(z)
def rect(x0, y0, x1, y1): return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

# outline = strip + pieces + tab bridges
shapes = [box(0, 0, W, SH)]
for k in range(3):
    x0 = PITCH * k; shapes += [box(x0, PY, x0 + PW, H), box(x0 + BUS_TAB[0], SH - 0.01, x0 + BUS_TAB[1], PY + 0.01), box(x0 + MECH_TAB[0], SH - 0.01, x0 + MECH_TAB[1], PY + 0.01)]
poly = unary_union(shapes); assert poly.geom_type == "Polygon"
for ring in [poly.exterior] + list(poly.interiors):       # the slot between the two tabs of a piece is a closed cut-out
    co = [(round(x, 3), round(SH if abs(y - (SH - 0.01)) < 0.02 else PY if abs(y - (PY + 0.01)) < 0.02 else y, 3)) for x, y in ring.coords]
    for a, c in zip(co, co[1:]):
        if a != c: seg(a[0], a[1], c[0], c[1])

# perforation holes (NPTH 0.6) on both sides of every tab, one footprint per tab
def holes(ref, xs, x0):
    fp = pcbnew.FOOTPRINT(p); fp.SetFPID(pcbnew.LIB_ID("SonarPod", "TabPerforation")); fp.SetAttributes(pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    for x in xs:
        for y in (SH - 0.15, PY + 0.15):
            pd = pcbnew.PAD(fp); pd.SetNumber(""); pd.SetShape(pcbnew.PAD_SHAPE_CIRCLE); pd.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
            pd.SetSize(VECTOR2I(mm(0.6), mm(0.6))); pd.SetDrillSize(VECTOR2I(mm(0.6), mm(0.6)))
            pd.SetPos0(VECTOR2I(mm(x0 + x), mm(y))); pd.SetPosition(VECTOR2I(mm(x0 + x), mm(y))); pd.SetLayerSet(pcbnew.PAD.UnplatedHoleMask()); fp.Add(pd)
    fp.SetReference(ref); fp.SetValue("perforation"); fp.SetPosition(VECTOR2I(0, 0)); p.Add(fp)
for k in range(3):
    holes("MB%d" % (2 * k + 1), BUS_HOLES, PITCH * k); holes("MB%d" % (2 * k + 2), MECH_HOLES, PITCH * k)

# strip parts
S = {}      # ref -> dict(fp, pos, rot, pins, value, lcsc, desc, hand)
def spart(ref, fp, pos, rot, pins, value, lcsc="", desc="", hand=True):
    S[ref] = dict(fp=fp, pos=pos, rot=rot, pins=pins, value=value, lcsc=lcsc, desc=desc, handsolder=hand, side="F")
YC = 12.5; PX0 = W / 2 - 24.13; ROWB = YC + 8.89; ROWT = YC - 8.89
GP = {0: 1, 1: 2, 2: 4, 3: 5, 4: 6, 5: 7, 6: 9, 7: 10, 8: 11, 9: 12, 10: 14, 11: 15, 12: 16, 13: 17, 14: 19, 15: 20, 16: 21, 17: 22, 18: 24, 19: 25,
      20: 26, 21: 27, 22: 29, 26: 31, 27: 32, 28: 34}
PICO = {n: "GND" for n in (3, 8, 13, 18, 23, 28, 33, 38)}; PICO.update({40: "VBUS", 36: "P3V3"})
SERIES = {"SCLK": ("R404", 2), "SDI": ("R405", 3), "TS_IO1": ("R406", 4), "TS_IO2": ("R407", 5)}      # v1.2: net -> (series resistor at the Pico pin, GP number)
USE = {0: "EN_B", 1: "VDRV_EXT", 2: "SCLK_P", 3: "SDI_P", 4: "TS_IO1_P", 5: "TS_IO2_P", 6: "OUT3R_A", 7: "OUT3R_B", 8: "OUT3R_C", 9: "ADC_CS",
       10: "A/SDO", 11: "B/SDO", 12: "C/SDO", 13: "A/NCS", 14: "B/NCS", 15: "C/NCS", 16: "GPS_RX", 17: "GPS_TX", 18: "IMU_SDA", 19: "IMU_SCL", 20: "GPS_PPS",
       26: "A/VOUT", 27: "B/VOUT", 28: "C/VOUT"}       # GP16 / GP17 = UART0 TX / RX, GP18 / GP19 = I2C1 SDA / SCL
for g, n in USE.items(): PICO[GP[g]] = n
spart("U401", "SonarPod:RPi_Pico_SMD_TH", (PX0, ROWB), 0, {i: PICO.get(i, "") for i in range(1, 41)}, "Pico / Pico W",
      desc="Raspberry Pi Pico or Pico W soldered on two 1x20 pin headers (USB end at the left, pin 1 bottom-left). Not flat: in this position the USB plug would hit the board")
RPOS = {"A": (18.4, 24.2), "B": (78.4, 26.0), "C": (138.4, 24.2)}        # in series in each piece's OUT3 lane, outside the Pico
for i, L in enumerate(LET):
    spart("R40%d" % (i + 1), "Resistor_SMD:R_0603_1608Metric", RPOS[L], 90, {1: L + "/OUT3", 2: "OUT3R_" + L}, "100R", "C22775",
          "zero-cross line of piece %s, series resistor" % L, hand=False)
for n_, (r_, g_) in SERIES.items():        # v1.2: 47 ohm at the source of the clock, data-in and burst lines (139 mm to the farthest chip, three loads each).
    # In the pin's own drop, 3.4 mm above the pin row: under the Pico (it stands on pin headers), clear of the header's plastic strip.
    spart(r_, "Resistor_SMD:R_0603_1608Metric", (round(PX0 + 2.54 * (GP[g_] - 1), 3), round(ROWB - 3.4, 3)), 90, {1: n_ + "_P", 2: n_}, "47R", "C23182",
          "series resistor at Pico GP%d, line %s to the three pieces" % (g_, n_), hand=False)
spart("J403", "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical", (148.0, 5.0), 90, {1: "P3V3", 2: "GND", 3: "IMU_SDA", 4: "IMU_SCL"}, "MOTION", desc="motion sensor (I2C1: SDA GP18, SCL GP19)")
spart("J404", "Connector_PinHeader_2.54mm:PinHeader_1x06_P2.54mm_Vertical", (148.0, 13.0), 90, {1: "VBUS", 2: "P3V3", 3: "GND", 4: "GPS_RX", 5: "GPS_TX", 6: "GPS_PPS"}, "GPS",
      desc="GPS: 5 V, 3.3 V, GND, to GPS RX (Pico GP16, UART0 TX), from GPS TX (Pico GP17, UART0 RX), PPS (GP20)")
spart("H401", "MountingHole:MountingHole_3.2mm_M3", (40.0, 24.5), 0, {}, "M3"); spart("H402", "MountingHole:MountingHole_3.2mm_M3", (118.0, 24.5), 0, {}, "M3")
def make_pico():
    """Pico land pattern, long side along x, origin = pin 1 hole. Castellated pad 1.6 x 3.2 centred 0.8 mm outside the hole row
    (Raspberry Pi Pico data sheet, recommended footprint), plus a plated hole 1.0 / 1.7 mm on every pin for pin headers."""
    fp = pcbnew.FOOTPRINT(p); fp.SetFPID(pcbnew.LIB_ID("SonarPod", "RPi_Pico_SMD_TH")); fp.SetAttributes(pcbnew.FP_SMD | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    for n in range(1, 41):
        x = (n - 1) * 2.54 if n <= 20 else (40 - n) * 2.54; row = 0.0 if n <= 20 else -17.78; out_ = 0.8 if n <= 20 else -0.8
        a = pcbnew.PAD(fp); a.SetNumber(str(n)); a.SetShape(pcbnew.PAD_SHAPE_ROUNDRECT); a.SetRoundRectRadiusRatio(0.15); a.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        a.SetSize(VECTOR2I(mm(1.6), mm(3.2))); a.SetPos0(VECTOR2I(mm(x), mm(row + out_))); a.SetPosition(VECTOR2I(mm(x), mm(row + out_))); a.SetLayerSet(pcbnew.PAD.SMDMask()); fp.Add(a)
        h = pcbnew.PAD(fp); h.SetNumber(str(n)); h.SetShape(pcbnew.PAD_SHAPE_CIRCLE); h.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
        h.SetSize(VECTOR2I(mm(1.7), mm(1.7))); h.SetDrillSize(VECTOR2I(mm(1.0), mm(1.0))); h.SetPos0(VECTOR2I(mm(x), mm(row))); h.SetPosition(VECTOR2I(mm(x), mm(row)))
        h.SetLayerSet(pcbnew.PAD.PTHMask()); fp.Add(h)
    return fp
for ref, s in S.items():
    lib_, name = s["fp"].split(":"); fp = make_pico() if lib_ == "SonarPod" else pcbnew.FootprintLoad(os.path.join(LIB, lib_ + ".pretty"), name)
    fp.SetReference(ref); fp.SetValue(s["value"]); fp.SetPosition(VECTOR2I(mm(s["pos"][0]), mm(s["pos"][1]))); fp.SetOrientationDegrees(s["rot"]); fp.SetProperty("LCSC", s["lcsc"])
    for pd in fp.Pads():
        n = s["pins"].get(int(pd.GetNumber())) if pd.GetNumber().isdigit() else None
        if n: pd.SetNet(net(n))
    p.Add(fp)
json.dump(S, open(os.path.join(work, "strip_parts.json"), "w"), indent=1)

# copper zones: strip GND on four layers, In1 GND across every tab (return path next to the lanes)
full = rect(0.4, 0.4, W - 0.4, SH - 0.4)
for lay in (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu): zone("GND", lay, full)
for k in range(3):
    x0 = PITCH * k
    zone("GND", pcbnew.In1_Cu, rect(x0 + BUS_TAB[0] + 0.3, SH - 0.6, x0 + BUS_TAB[1] - 0.3, PY + 0.6))
    zone("GND", pcbnew.In1_Cu, rect(x0 + MECH_TAB[0] + 0.3, SH - 0.6, x0 + MECH_TAB[1] - 0.3, PY + 0.6))
for lay in (pcbnew.F_Cu, pcbnew.B_Cu):       # 0.5 mm track keep-out along the strip edges
    for r_ in (rect(0, 0, W, 0.5), rect(0, 0, 0.5, SH), rect(W - 0.5, 0, W, SH), rect(0, SH - 0.5, W, SH)): keepout([lay], r_)

# silkscreen of the strip
bx0, bx1, by0, by1 = PX0 - 1.37, PX0 + 49.63, YC - 10.5, YC + 10.5          # Pico body 51 x 21
for a in ((bx0, by0, bx1, by0), (bx1, by0, bx1, by1), (bx1, by1, bx0, by1), (bx0, by1, bx0, by0)): seg(*a, layer=pcbnew.F_SilkS, w=0.15)
text("PICO W on soldered pin headers", PX0 + 22.0, YC - 1.5, 1.2); text("< USB this end        antenna this end >", PX0 + 24.0, YC + 1.5, 1.0)
text("1", bx0 - 1.2, ROWB, 1.0); text("40", bx0 - 1.6, ROWT, 1.0)
text("R404-R407 47R", PX0 + 11.43, ROWB - 1.5, 0.8)        # between the resistors and the pin row; R404 is the left one (GP2)
# no copper pour under the Pico W antenna (last 6.7 mm, far end from the USB), all layers; tracks to the four pins there are allowed
za = pcbnew.ZONE(p); za.SetIsRuleArea(True); ls_ = pcbnew.LSET()
for l_ in (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu): ls_.AddLayer(l_)
za.SetLayerSet(ls_); za.Outline().NewOutline()
for (x, y) in rect(PX0 + 44.3, by0 - 0.5, bx1 + 1.4, by1 + 0.5): za.Outline().Append(mm(x), mm(y))
za.SetDoNotAllowTracks(False); za.SetDoNotAllowVias(False); za.SetDoNotAllowPads(False); za.SetDoNotAllowFootprints(False); za.SetDoNotAllowCopperPour(True); p.Add(za)
text("3-PUCK TEST STRIP v1.2", 42.0, 2.6, 1.2); text("cut the tabs for pod use - power: Pico USB", 42.0, 4.6, 0.9)       # v1.2: was at y 27.9, across the "PIECE A" label
text("MOTION  3V3 GND SDA SCL", 152.0, 7.6, 0.8); text("GPS  5V 3V3 GND RX TX PPS", 154.5, 15.6, 0.8)
for k, L in enumerate(LET): text("PIECE " + L, PITCH * k + 29.0, SH - 1.2, 1.2)
p.GetDesignSettings().m_CopperEdgeClearance = mm(0.3)
pcbnew.SaveBoard(dst, p); print("panel saved", dst, "footprints", len(p.GetFootprints()), "")
