"""Autoroute the strip only: every existing track is locked (exported as fixed), the pieces and the tabs are closed to
new tracks and vias, freerouting connects the lane vias to the Pico sockets and headers. usage: route_strip.py panel_u.kicad_pcb out.kicad_pcb"""
import pcbnew, sys, os, re, subprocess
from pcbnew import FromMM as mm, ToMM as T, VECTOR2I
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import import_ses
src, dst = sys.argv[1], sys.argv[2]; work = os.path.dirname(os.path.abspath(dst)); FR = os.environ.get("FR", "/home/claude/pcb10/tools/freerouting.jar")
b = pcbnew.LoadBoard(src)
for t in b.GetTracks(): t.SetLocked(True)
for z in b.Zones():
    if not z.GetIsRuleArea(): z.UnFill()
z = pcbnew.ZONE(b); z.SetIsRuleArea(True); ls = pcbnew.LSET(); ls.AddLayer(pcbnew.F_Cu); ls.AddLayer(pcbnew.B_Cu); z.SetLayerSet(ls); z.Outline().NewOutline()
_H = T(b.GetBoardEdgesBoundingBox().GetBottom()); _Y = _H - 55.0 - 0.8          # 0.8 mm above the strip's lower edge: below the lane vias
for (x, y) in ((-1, _Y), (179, _Y), (179, _H + 1), (-1, _H + 1)): z.Outline().Append(mm(x), mm(y))
z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True); z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False); z.SetDoNotAllowCopperPour(False); b.Add(z)
# In2 carries the lanes: export it as a signal layer so the router follows them (as a "power" layer its wires are ignored
# and the lane vias look like loose items), but close it to any new track
b.SetLayerType(pcbnew.In2_Cu, pcbnew.LT_SIGNAL); keep = []
for z in list(b.Zones()):
    if not z.GetIsRuleArea() and z.GetLayer() == pcbnew.In2_Cu: b.Remove(z); keep.append(z)
z2 = pcbnew.ZONE(b); z2.SetIsRuleArea(True); z2.SetLayerSet(pcbnew.LSET(pcbnew.In2_Cu)); z2.Outline().NewOutline()
for (x, y) in ((-1, -1), (179, -1), (179, _H + 1), (-1, _H + 1)): z2.Outline().Append(mm(x), mm(y))
z2.SetDoNotAllowTracks(True); z2.SetDoNotAllowVias(False); z2.SetDoNotAllowPads(False); z2.SetDoNotAllowFootprints(False); z2.SetDoNotAllowCopperPour(False); b.Add(z2)
tmp = os.path.join(work, "_rt.kicad_pcb"); pcbnew.SaveBoard(tmp, b)
b = pcbnew.LoadBoard(tmp); dsn = os.path.join(work, "strip.dsn"); assert pcbnew.ExportSpecctraDSN(b, dsn)
s = open(dsn).read()
m = re.search(r'\(class kicad_default ("" )?(.*?)\(circuit', s, re.S); nets = m.group(2).split()
WIDE = ["VBUS", "P3V3"]; rest = [n for n in nets if n not in WIDE]
cls = ('(class kicad_default "" %s\n      (circuit\n        (use_via Via[0-3]_600:300_um)\n      )\n      (rule\n        (width 250)\n        (clearance 200.1)\n      )\n    )\n'
       '    (class wide %s\n      (circuit\n        (use_via Via[0-3]_600:300_um)\n      )\n      (rule\n        (width 400)\n        (clearance 200.1)\n      )\n    )') % (" ".join(rest), " ".join(WIDE))
s = re.sub(r'\(class kicad_default .*?\n    \)', lambda _: cls, s, count=1, flags=re.S); open(dsn, "w").write(s)
print("dsn", len(nets), "nets, fixed wires", s.count("(type fix)"))
if "--no-fr" not in sys.argv:
    subprocess.run("cd %s && timeout %s xvfb-run -a java -jar %s -de strip.dsn -do strip.ses -mp %s -mt 0 > fr_strip.log 2>&1" % (work, os.environ.get("FRT", "900"), FR, os.environ.get("MP", "30")), shell=True)
# import only what freerouting added (the session repeats the fixed wires)
b = pcbnew.LoadBoard(src)
key = lambda l, a, e: (l,) + tuple(sorted(((round(T(a.x), 2), round(T(a.y), 2)), (round(T(e.x), 2), round(T(e.y), 2)))))
have = {key(t.GetLayer(), t.GetStart(), t.GetEnd()) for t in b.GetTracks() if t.GetClass() != "PCB_VIA"}
hv = {(round(T(t.GetPosition().x), 2), round(T(t.GetPosition().y), 2)) for t in b.GetTracks() if t.GetClass() == "PCB_VIA"}
tree = import_ses.parse(open(os.path.join(work, "strip.ses")).read()); routes = next(import_ses.find(tree[0], "routes"))
scale = 1000.0 / float(next(import_ses.find(routes, "resolution"))[2])
layers = {"F.Cu": pcbnew.F_Cu, "B.Cu": pcbnew.B_Cu, "In1.Cu": pcbnew.In1_Cu, "In2.Cu": pcbnew.In2_Cu}; nt = nv = 0
for nn in import_ses.find(next(import_ses.find(routes, "network_out")), "net"):
    ni = b.GetNetInfo().GetNetItem(nn[1])
    for w in import_ses.find(nn, "wire"):
        path = next(import_ses.find(w, "path")); layer = layers[path[1]]; width = int(float(path[2]) * scale)
        pts = [float(v) for v in path[3:] if re.match(r'^-?[\d.]+$', v)]
        for i in range(0, len(pts) - 2, 2):
            a = VECTOR2I(int(pts[i] * scale), int(-pts[i + 1] * scale)); e = VECTOR2I(int(pts[i + 2] * scale), int(-pts[i + 3] * scale))
            if key(layer, a, e) in have: continue
            t = pcbnew.PCB_TRACK(b); t.SetStart(a); t.SetEnd(e); t.SetWidth(width); t.SetLayer(layer); t.SetNet(ni); b.Add(t); nt += 1
    for v in import_ses.find(nn, "via"):
        pos = VECTOR2I(int(float(v[2]) * scale), int(-float(v[3]) * scale))
        if (round(T(pos.x), 2), round(T(pos.y), 2)) in hv: continue
        vv = pcbnew.PCB_VIA(b); vv.SetPosition(pos); vv.SetWidth(mm(0.6)); vv.SetDrill(mm(0.3)); vv.SetViaType(pcbnew.VIATYPE_THROUGH); vv.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); vv.SetNet(ni); b.Add(vv); nv += 1
pcbnew.ZONE_FILLER(b).Fill(b.Zones()); pcbnew.SaveBoard(dst, b); print("added tracks", nt, "vias", nv)
