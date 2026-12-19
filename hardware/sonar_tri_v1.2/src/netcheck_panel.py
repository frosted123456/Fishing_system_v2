"""Panel netlist check: every pad of every piece carries the design.py net (shared nets as is, the others with the piece prefix),
every strip pad carries its strip_parts.json net; nothing missing, nothing extra."""
import pcbnew, sys, os, re, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design as D
b = pcbnew.LoadBoard(sys.argv[1]); S = json.load(open(os.path.join(os.path.dirname(os.path.abspath(sys.argv[1])), "strip_parts.json")))
SHARED = {"GND", "SCLK", "SDI", "ADC_CS", "TS_IO1", "TS_IO2", "EN_B", "VDRV_EXT", "VBUS"}; bad = 0; n = 0; seen = set()
for f in b.GetFootprints():
    r = f.GetReference()
    if r.startswith("MB"): continue
    if r in S: pins = {str(k): v for k, v in S[r]["pins"].items()}; L = None
    else:
        m = re.match(r'^([A-Z]+)(\d+)(.*)$', r); k = int(m.group(2)) // 100; r0 = "%s%d%s" % (m.group(1), int(m.group(2)) % 100, m.group(3))
        if r0 not in D.P or not 1 <= k <= 3: print("unknown footprint", r); bad += 1; continue
        L = "ABC"[k - 1]; pins = {str(a): (v if v in SHARED or not v else L + "/" + v) for a, v in D.P[r0]["pins"].items()}; seen.add((L, r0))
    for p in f.Pads():
        num = p.GetNumber(); n += 1
        if not num: continue
        if pins.get(num, "") != p.GetNetname(): print("pad mismatch %s.%s: board %r, design %r" % (r, num, p.GetNetname(), pins.get(num, ""))); bad += 1
for L in "ABC":
    for r0 in D.P:
        if (L, r0) not in seen: print("missing on the board:", L, r0); bad += 1
print("panel netcheck: %d pads checked, %d mismatches" % (n, bad)); sys.exit(1 if bad else 0)
