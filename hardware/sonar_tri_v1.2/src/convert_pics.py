"""Conversion pictures (drawn from the real board files): how to turn a piece into each mode.
usage: convert_pics.py piece.kicad_pcb panel.kicad_pcb outdir"""
import pcbnew, sys, os
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyBboxPatch
piece, panel, out = sys.argv[1], sys.argv[2], sys.argv[3]; os.makedirs(out, exist_ok=True)
T = pcbnew.ToMM
INK = "#1a1a1a"; MUTE = "#6b6b6b"; PAD = "#c9c9c9"; BODY = "#efefef"
REM = "#c8102e"; CLOSE = "#1a7f37"; ADD = "#1f5fbf"; KEEP = "#8a8a8a"
BIG = {"U1": "TUSS4470", "U2": "3.3 V", "U3": "", "U5": "LoRa module\n(by hand, hubs only)", "U8": "ADC", "Q1": "Q1", "T1": "T1\n(empty)", "C49": "C49\n1000 uF",
       "J1": "BAT", "J2": "transducer", "J3": "HALL", "J4": "HEAD", "J5": "USB-C", "L1": "L1", "L2": "L2", "Q3": "Q3", "D7": "D7"}

def load(path): return pcbnew.LoadBoard(path)
def fp_box(f):
    xs = []; ys = []
    for p in f.Pads():
        q = p.GetBoundingBox(); xs += [T(q.GetLeft()), T(q.GetRight())]; ys += [T(q.GetTop()), T(q.GetBottom())]
    return (min(xs), min(ys), max(xs), max(ys)) if xs else None
def draw(ax, b, region, hl, side="F", labels=True, dx=0, dy=0):
    x0, y0, x1, y1 = region; lay = pcbnew.F_Cu if side == "F" else pcbnew.B_Cu
    for f in b.GetFootprints():
        r = f.GetReference(); bx = fp_box(f)
        if bx is None or bx[2] < x0 or bx[0] > x1 or bx[3] < y0 or bx[1] > y1: continue
        on = (f.GetLayer() == lay) or any(p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for p in f.Pads())
        if not on: continue
        col = hl.get(r, (None,))[0]
        if r in BIG or col:
            ax.add_patch(Rectangle((bx[0] - dx - 0.15, bx[1] - dy - 0.15), bx[2] - bx[0] + 0.3, bx[3] - bx[1] + 0.3, fc=BODY if not col else "none", ec=col or "#bdbdbd", lw=2.2 if col else 0.8, zorder=2 if not col else 6))
        for p in f.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH: continue
            q = p.GetBoundingBox()
            ax.add_patch(Rectangle((T(q.GetLeft()) - dx, T(q.GetTop()) - dy), T(q.GetWidth()), T(q.GetHeight()), fc=col or PAD, ec="none", zorder=5 if col else 3, alpha=0.95))
        if labels and r in BIG and not col:
            ax.text((bx[0] + bx[2]) / 2 - dx, (bx[1] + bx[3]) / 2 - dy, BIG[r], fontsize=7, color=MUTE, ha="center", va="center", zorder=4)
    for d in b.GetDrawings():
        if d.GetLayer() == pcbnew.Edge_Cuts and d.GetClass() == "PCB_SHAPE":
            a, e = d.GetStart(), d.GetEnd(); ax.plot([T(a.x) - dx, T(e.x) - dx], [T(a.y) - dy, T(e.y) - dy], color=INK, lw=1.2, zorder=7)
    ax.set_xlim(x0 - dx, x1 - dx); ax.set_ylim(y1 - dy, y0 - dy); ax.set_aspect("equal"); ax.axis("off")
def centre(b, ref):
    bx = fp_box(b.FindFootprintByReference(ref)); return ((bx[0] + bx[2]) / 2, (bx[1] + bx[3]) / 2)
def tag(ax, b, ref, text, col, off, mark=None, fs=9):
    cx, cy = centre(b, ref)
    ax.annotate(text, (cx, cy), xytext=(cx + off[0], cy + off[1]), fontsize=fs, color=INK, ha="center", va="center", zorder=12,
                bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=col, lw=1.5), arrowprops=dict(arrowstyle="-", color=col, lw=1.3, shrinkA=0, shrinkB=2))
    if mark: ax.text(cx, cy, mark, fontsize=11, color="white", ha="center", va="center", zorder=13, fontweight="bold")
def legend(ax, items, x, y, dyl=0.045):
    for i, (col, mark, txt) in enumerate(items):
        ax.text(x, y - i * dyl, mark, transform=ax.transAxes, fontsize=11, color="white", ha="center", va="center", fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.25", fc=col, ec="none"), zorder=20)
        ax.text(x + 0.03, y - i * dyl, txt, transform=ax.transAxes, fontsize=9.5, color=INK, ha="left", va="center", zorder=20)

b = load(piece)
# ---------------- picture 2: transformer drive ----------------
REMOVE = ["R40", "R41", "R52", "R56"]; BRIDGE = ["SJ42", "SJ43", "SJ46", "SJ48", "SJ53", "SJ54", "SJ59"]
hl = {r: (REM,) for r in REMOVE}; hl.update({r: (CLOSE,) for r in BRIDGE}); hl.update({"R51": (ADD,), "T1": (ADD,)})
WHAT = {**{r: ("x  " + r + "  remove", REM) for r in REMOVE}, **{r: ("o  " + r + "  close with solder", CLOSE) for r in BRIDGE},
        "R51": ("+  R51  fit a removed 1206 link", ADD), "T1": ("+  T1  solder the transformer", ADD)}
def columns(ax, b, refs, xl, xr, ytop, ybot, split):
    """labels in two columns outside the drawing, sorted by height so the leader lines do not cross"""
    for side, xs in (("L", xl), ("R", xr)):
        rs = sorted([r for r in refs if (centre(b, r)[0] < split) == (side == "L")], key=lambda r: centre(b, r)[1])
        for i, r in enumerate(rs):
            y = ytop + (ybot - ytop) * (i + 0.5) / len(rs); cx, cy = centre(b, r); txt, col = WHAT[r]
            ax.annotate(txt, (cx, cy), xytext=(xs, y), fontsize=9.5, color=INK, ha="right" if side == "L" else "left", va="center", zorder=12, annotation_clip=False,
                        bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=col, lw=1.6), arrowprops=dict(arrowstyle="-", color=col, lw=1.2, shrinkA=0, shrinkB=1))
fig = plt.figure(figsize=(16, 9.6)); fig.patch.set_facecolor("white")
ax = fig.add_axes([0.01, 0.16, 0.36, 0.66]); draw(ax, b, (-1, -1, 59, 54), hl, labels=False)
ax.add_patch(Rectangle((32, 11), 23, 29, fill=False, ec=MUTE, lw=1, ls="--", zorder=9))
ax.text(32, 10.2, "enlarged on the right", fontsize=8.5, color=INK, ha="left", va="bottom", bbox=dict(fc="white", ec="none", pad=1), zorder=12)
for r, (xt, yt) in (("R56", (30, -3.5)), ("SJ59", (9, 44))):
    cx, cy = centre(b, r); txt, col = WHAT[r]
    ax.annotate(txt, (cx, cy), xytext=(xt, yt), fontsize=9.5, color=INK, ha="center", va="center", zorder=12, annotation_clip=False,
                bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=col, lw=1.6), arrowprops=dict(arrowstyle="-", color=col, lw=1.2))
for r, t_ in (("U5", "LoRa\nmodule"), ("J5", "USB-C"), ("U1", "TUSS"), ("J2", "trans-\nducer"), ("C49", "C49"), ("J1", "BAT"), ("J3", "HALL"), ("J4", "HEAD")):
    cx, cy = centre(b, r); ax.text(cx, cy, t_, fontsize=7, color=MUTE, ha="center", va="center", zorder=4)
ax.text(-1, -6.5, "One piece, top side (USB-C at the top)", fontsize=11, color=INK, ha="left")
ax2 = fig.add_axes([0.40, 0.16, 0.59, 0.66]); draw(ax2, b, (32, 11, 55, 40), hl, labels=False); ax2.set_xlim(18, 69)
for r, t_ in (("U1", "TUSS4470"), ("J2", "transducer\nplug"), ("C49", "C49"), ("Q1", "Q1"), ("D7", "D7"), ("U8", "ADC")):
    cx, cy = centre(b, r)
    if 32 < cx < 55 and 11 < cy < 40: ax2.text(cx, cy, t_, fontsize=7.5, color=MUTE, ha="center", va="center", zorder=4)
columns(ax2, b, [r for r in WHAT if r not in ("R56", "SJ59")], 30.5, 56.5, 13, 38, 43.9)
ax2.text(18, 9.3, "Transformer area, enlarged", fontsize=11, color=INK, ha="left")
fig.text(0.01, 0.95, "Direct drive  ->  transformer drive (about 200 V p-p)", fontsize=17, color=INK, fontweight="bold")
fig.text(0.01, 0.905, "Every piece comes from JLCPCB as DIRECT drive. To convert ONE piece do all three steps. To go back, do the reverse.", fontsize=11, color=INK)
for i, (col, txt) in enumerate(((REM, "x   Step 1.  Remove 4 links: R40, R41, R52, R56.  Keep one of the two big ones (R40 or R52) for step 3."),
                                (CLOSE, "o   Step 2.  Close 7 solder bridges with a blob of solder: SJ42, SJ43, SJ46, SJ48, SJ53, SJ54, SJ59."),
                                (ADD, "+   Step 3.  Solder the kept link on R51, then the transformer T1 (its pin-1 mark is printed on the board)."))):
    fig.text(0.012, 0.115 - i * 0.034, txt, fontsize=10.5, color=INK, va="center", bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=col, lw=1.6))
fig.text(0.012, 0.012, "On a transformer piece the 33 V drive cannot switch on (R56 is out) and the boost gives 9.6 V. Never leave parts of both sets on one piece.", fontsize=10, color=INK)
fig.savefig(os.path.join(out, "convert_2_transformer.png"), dpi=125); plt.close(fig)

# ---------------- picture 3: carrier link ----------------
fig = plt.figure(figsize=(12, 6.6)); fig.patch.set_facecolor("white")
ax = fig.add_axes([0.01, 0.03, 0.40, 0.70]); hl3 = {"R62": (REM,), "C17": (KEEP,)}; draw(ax, b, (-1, -1, 59, 54), hl3)
ax.add_patch(Rectangle((35, 8.5), 13, 10, fill=False, ec=MUTE, lw=1, ls="--", zorder=9)); ax.set_title("One piece, top side", fontsize=11, color=INK, loc="left")
ax2 = fig.add_axes([0.43, 0.03, 0.56, 0.70]); draw(ax2, b, (35, 8.5, 48, 18.5), hl3)
tag(ax2, b, "R62", "R62 (0 ohm, size 0402)\nremove = carrier passes", REM, (2.6, -3.0), "x", fs=10); tag(ax2, b, "C17", "C17  filter capacitor\n3.3 nF (leave it)", KEEP, (-3.2, -3.2), fs=10)
ax2.set_title("Next to the TUSS4470, enlarged", fontsize=11, color=INK, loc="left")
fig.text(0.01, 0.95, "Envelope output  ->  carrier through to the ADC", fontsize=16, color=INK, fontweight="bold")
fig.text(0.01, 0.905, "As delivered, C17 smooths the echo into an envelope. Remove R62 and C17 is out of circuit: the 200 kHz ripple reaches VOUT and the ADS7042.\n"
                     "To go back: a solder blob across the R62 pads. A small capacitor (for example 100 pF, size 0402) can go on the R62 pads instead of the blob.", fontsize=10, color=INK, va="top")
fig.savefig(os.path.join(out, "convert_3_carrier.png"), dpi=130); plt.close(fig)

# ---------------- picture 4: pod use (after cutting) ----------------
fig = plt.figure(figsize=(14, 7.6)); fig.patch.set_facecolor("white")
hlF = {"U5": (ADD,), "J1": (ADD,), "J2": (ADD,), "J3": (ADD,), "J4": (ADD,)}
ax = fig.add_axes([0.01, 0.02, 0.48, 0.76]); draw(ax, b, (-1, -3, 59, 54), hlF)
tag(ax, b, "U5", "LoRa module Ra-01SH\nonly on a hub piece", ADD, (9, -9.5)); tag(ax, b, "J2", "transducer plug", ADD, (-9, -4)); tag(ax, b, "J1", "battery plug", ADD, (4, -5.5))
tag(ax, b, "J3", "Hall plug", ADD, (-2, -6.5)); tag(ax, b, "J4", "head plug\n(button, LED)", ADD, (2, -8))
ax.plot([0.8, 21.6], [-0.9, -0.9], color=REM, lw=3); ax.plot([35.4, 41.8], [-0.9, -0.9], color=REM, lw=3)
ax.text(11.2, -2.1, "cut tab (file flush)", fontsize=8.5, color=INK, ha="center"); ax.text(38.6, -2.1, "cut tab", fontsize=8.5, color=INK, ha="center")
ax.set_title("Top side", fontsize=11, color=INK, loc="left")
axb = fig.add_axes([0.51, 0.02, 0.48, 0.76]); hlB = {"U4": (ADD,)}
draw(axb, b, (-1, -3, 59, 54), hlB, side="B"); axb.invert_xaxis()
cx, cy = centre(b, "U4"); axb.annotate("ESP32-S3-WROOM-1U\nsoldered here (back side)", (cx, cy), xytext=(cx + 22, cy + 14), fontsize=9, color=INK, ha="center",
                                       bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=ADD, lw=1.5), arrowprops=dict(arrowstyle="-", color=ADD, lw=1.3), zorder=12)
axb.set_title("Back side (seen from the back)", fontsize=11, color=INK, loc="left")
fig.text(0.01, 0.95, "A piece as an ice-fishing pod board", fontsize=16, color=INK, fontweight="bold")
fig.text(0.01, 0.91, "Cut the two tabs of the piece, then solder by hand: the ESP32 on the back, the plugs, and the LoRa module if this piece is a hub.\n"
                     "Everything else is already fitted. Drive is DIRECT (20 V, or 33 V from the firmware). Never fit an ESP32 while the Pico strip is still attached and in use.", fontsize=10, color=INK, va="top")
fig.savefig(os.path.join(out, "convert_4_pod.png"), dpi=130); plt.close(fig)

# ---------------- picture 1: the whole board ----------------
pb = load(panel); fig = plt.figure(figsize=(16, 8.6)); fig.patch.set_facecolor("white")
ax = fig.add_axes([0.01, 0.02, 0.98, 0.84]); hlp = {"U401": (ADD,), "J403": (ADD,), "J404": (ADD,)}
draw(ax, pb, (-2, -2, 180, 87), hlp, labels=False)
for k, L in enumerate("ABC"):
    x0 = 60 * k; ax.text(x0 + 29, 60, "PIECE " + L, fontsize=20, color="#9a9a9a", ha="center", va="center", zorder=8, fontweight="bold")
    ax.plot([x0 + 0.8, x0 + 21.6], [31, 31], color=REM, lw=5, zorder=11, solid_capstyle="butt"); ax.plot([x0 + 35.4, x0 + 41.8], [31, 31], color=REM, lw=5, zorder=11, solid_capstyle="butt")
ax.text(89, 12.5, "Pico W soldered here on pin headers\n(3-puck test only)", fontsize=10, color=INK, ha="center", va="center", zorder=12, bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=ADD, lw=1.5))
tag(ax, pb, "J403", "motion sensor\n3V3 GND SDA SCL", ADD, (-20, 2), fs=8.5); tag(ax, pb, "J404", "GPS\n5V 3V3 GND RX TX PPS", ADD, (6, 9), fs=8.5)
ax.annotate("12 signal lines per piece cross this wide tab\non an inner layer (cut = lines cut)", (11, 31), xytext=(24, 42.5), fontsize=9, color=INK, ha="center",
            bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=REM, lw=1.5), arrowprops=dict(arrowstyle="-", color=REM, lw=1.3), zorder=12)
ax.annotate("small tab: holds the piece only", (98.6, 31), xytext=(104, 42.5), fontsize=9, color=INK, ha="center",
            bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=REM, lw=1.5), arrowprops=dict(arrowstyle="-", color=REM, lw=1.3), zorder=12)
fig.text(0.01, 0.95, "The three-piece board: two ways to use it", fontsize=16, color=INK, fontweight="bold")
fig.text(0.01, 0.895, "WHOLE = 3-puck phase test: Pico on the strip runs the three pieces, no ESP32 fitted, power from the Pico's USB.      "
                     "CUT (red tabs) = three separate pod boards, each with its own ESP32; the strip is no longer used.", fontsize=10.5, color=INK, va="top")
fig.savefig(os.path.join(out, "convert_1_whole_board.png"), dpi=120); plt.close(fig)
print("pictures ok")
