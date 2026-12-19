"""Fabrication files of the three-piece board: 4-layer gerbers + drill, JLC BOM and CPL (one build: every piece DIRECT drive), Excel BOM.
usage: export_panel.py panel.kicad_pcb outdir"""
import pcbnew, csv, subprocess, sys, os, collections, shutil, json, re
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design as D
SRC, OUT = sys.argv[1], sys.argv[2]; os.makedirs(OUT, exist_ok=True); NAME = "sonar_tri_v11"
S = json.load(open(os.path.join(os.path.dirname(os.path.abspath(SRC)), "strip_parts.json")))
b = pcbnew.LoadBoard(SRC); bb = b.GetBoardEdgesBoundingBox()
b.GetDesignSettings().SetAuxOrigin(pcbnew.VECTOR2I(bb.GetLeft(), bb.GetBottom()))
fixed = os.path.join(OUT, "_board_jlc.kicad_pcb"); pcbnew.SaveBoard(fixed, b)
g = os.path.join(OUT, "gerbers"); shutil.rmtree(g, ignore_errors=True); os.makedirs(g)
run = lambda *a: subprocess.run(["kicad-cli", "pcb", "export", *a], check=True, capture_output=True)
run("gerbers", "-o", g + "/", "--layers", "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts", "--subtract-soldermask", "--no-x2", "--use-drill-file-origin", fixed)
run("drill", "-o", g + "/", "--format", "excellon", "--excellon-units", "mm", "--drill-origin", "plot", fixed)
raw = os.path.join(OUT, "pos_raw.csv"); run("pos", "-o", raw, "--format", "csv", "--units", "mm", "--side", "front", "--use-drill-file-origin", fixed)
shutil.make_archive(os.path.join(OUT, NAME + "_gerbers"), "zip", g); shutil.rmtree(g); os.remove(fixed)
for f in os.listdir(OUT):
    if f.startswith("_board_jlc"): os.remove(os.path.join(OUT, f))
ROT = {"Package_TO_SOT_SMD:SOT-23-6": -90, "Package_TO_SOT_SMD:SOT-23": 180, "Package_SO:VSSOP-8_2.3x2mm_P0.5mm": 180,
       "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm": -90, "SonarPod:Texas_DSJ0014A": -90}      # from the v1.0 JLC preview of 21 Nov (see the v1.0 README)
def base(ref):
    """panel reference -> (piece letter or '', design entry)"""
    if ref in S: return "", S[ref]
    m = re.match(r'^([A-Z]+)(\d+)(.*)$', ref)
    if not m: return None, None
    n = int(m.group(2)); k = n // 100; r0 = "%s%d%s" % (m.group(1), n - 100 * k, m.group(3))
    return ("ABC"[k - 1], D.P[r0]) if 1 <= k <= 3 and r0 in D.P else (None, None)
def b0(ref):
    m = re.match(r'^([A-Z]+)(\d+)(.*)$', ref); n = int(m.group(2)); return "%s%d%s" % (m.group(1), n % 100 if ref not in S else n, m.group(3))
def inc(ref):
    L, p = base(ref)
    if p is None or p.get("handsolder") or p.get("dnp"): return False
    if ref not in S and not D.fitted(b0(ref)): return False
    return bool(p.get("lcsc") or p.get("mpn"))
OFF = {}
for f in b.GetFootprints():
    if f.GetFPID().GetLibItemName().wx_str().startswith("USB_C_Receptacle_HRO"):
        xs = []; ys = []
        for pd in f.Pads():
            q = pd.GetBoundingBox(); xs += [q.GetLeft(), q.GetRight()]; ys += [q.GetTop(), q.GetBottom()]
        c = f.GetPosition(); OFF[f.GetReference()] = (round(((min(xs) + max(xs)) / 2 - c.x) / 1e6, 3), round(-((min(ys) + max(ys)) / 2 - c.y) / 1e6, 3))
rows = list(csv.DictReader(open(raw))); placed = 0
with open(os.path.join(OUT, NAME + "_cpl_jlcpcb.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
    for r in rows:
        if not inc(r["Ref"]): continue
        L, p = base(r["Ref"]); rot = (float(r["Rot"]) + ROT.get(p["fp"], 0)) % 360; ox, oy = OFF.get(r["Ref"], (0.0, 0.0))
        w.writerow([r["Ref"], "%.3fmm" % (float(r["PosX"]) + ox), "%.3fmm" % (float(r["PosY"]) + oy), "Top", "%.0f" % rot]); placed += 1
grp = collections.OrderedDict(); onboard = {f.GetReference() for f in b.GetFootprints()}
for ref in sorted(onboard, key=lambda r: (re.sub(r'\d+', '', r), int(re.search(r'\d+', r).group()) % 100 if re.search(r'\d+', r) else 0, r)):
    if not inc(ref): continue
    L, p = base(ref)
    grp.setdefault((p.get("lcsc", ""), p.get("jlc_comment", p["value"]), p["fp"].split(":")[1], p.get("mfr", ""), p.get("mpn", "")), []).append(ref)
with open(os.path.join(OUT, NAME + "_bom_jlcpcb.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #", "Manufacturer", "Manufacturer Part #"])
    for (l, v, fp, mfr, mpn), refs in grp.items(): w.writerow([v, ",".join(refs), fp, l, mfr, mpn])
hand = collections.OrderedDict()
for ref in sorted(onboard):
    L, p = base(ref)
    if p is None or inc(ref) or ref.startswith(("MB", "H")): continue
    if b0(ref).startswith(("SJ", "TP")) : continue
    hand.setdefault((b0(ref) if ref not in S else ref, p["value"], p.get("desc", "")[:90]), []).append(L or "strip")
try:
    import openpyxl
    from openpyxl.styles import Font
    wb = openpyxl.Workbook(); ws = wb.active; ws.title = "JLC BOM"; ws.append(["Comment", "Qty", "Designators", "Footprint", "LCSC Part #", "Manufacturer", "Manufacturer Part #"])
    for (l, v, fp, mfr, mpn), refs in grp.items(): ws.append([v, len(refs), ",".join(refs), fp, l, mfr, mpn])
    ws2 = wb.create_sheet("Not fitted by JLC"); ws2.append(["Part (name on each piece)", "Value", "Where", "Note"])
    for (r0, v, d), where in hand.items(): ws2.append([r0, v, ",".join(sorted(set(where))), d])
    for s_ in (ws, ws2):
        for c in s_[1]: c.font = Font(bold=True)
        for col, wd in zip("ABCDEFG", (26, 6, 60, 34, 14, 18, 24)): s_.column_dimensions[col].width = wd
    wb.save(os.path.join(OUT, NAME + "_bom.xlsx"))
except ImportError: print("openpyxl missing: no xlsx")
ext = sum(1 for k in grp)
print("BOM lines %d, parts placed %d (pieces %d + strip %d)" % (len(grp), placed, sum(1 for r in rows if inc(r["Ref"]) and r["Ref"] not in S), sum(1 for r in rows if inc(r["Ref"]) and r["Ref"] in S)))
print("not fitted by JLC:", "; ".join("%s x%d" % (k[0], len(v)) for k, v in hand.items()))
