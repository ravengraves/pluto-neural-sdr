#!/usr/bin/env python3
"""Overview diagram of the pilot-history refinement and the neural soft demapper.
Counts follow rtl/ofdm/kbnn_pilot_history.v, rtl/xnor/kbnn_rich_demod.v and kbnn_rich_features.vh.
Run: python3 docs/figures/draw_history_demapper.py"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
INK, MUTED = "#1f2933", "#52606d"
C_IO, C_FIX, C_HIST, C_L1, C_L2, C_OUT = "#eef1f4", "#fdf3d7", "#fde8c8", "#dcefe3", "#e6e0f3", "#dbe8f6"
EDGE = {C_IO: "#7b8794", C_FIX: "#b7791f", C_HIST: "#c05621", C_L1: "#267555", C_L2: "#5a4a9c", C_OUT: "#2b6cb0"}
FS = 6.6
W, H = 100.0, 74.0

fig = plt.figure(figsize=(7.16, 7.16 * H / W))
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")
Y = lambda y: H - y


def box(x, y, w, h, title, sub="", fill=C_IO):
    ax.add_patch(FancyBboxPatch((x, Y(y + h)), w, h, boxstyle="round,pad=0,rounding_size=0.6", fc=fill, ec=EDGE[fill], lw=0.8))
    ax.text(x + w / 2, Y(y + (h / 2 if not sub else h / 2 - 1.2)), title, fontsize=FS, fontweight="bold", color=INK, ha="center", va="center")
    if sub:
        ax.text(x + w / 2, Y(y + h / 2 + 1.4), sub, fontsize=FS - 0.8, color=INK, ha="center", va="center")


def arrow(p, q):
    ax.annotate("", xy=(q[0], Y(q[1])), xytext=(p[0], Y(p[1])),
                arrowprops=dict(arrowstyle="-|>", color=MUTED, lw=0.9, shrinkA=0, shrinkB=0, mutation_scale=7))


def head(y, s):
    ax.text(1, Y(y), s, fontsize=7.2, fontweight="bold", color=INK, va="center")


# ---------------------------------------------------------------- (a) pilot history
head(2, "(a) Pilot-history refinement (fixed arithmetic, every OFDM symbol)")
ya, ha = 4.5, 7
steps = [(1, 17, "Pilot estimates", "208 comb positions", C_IO),
         (21, 17, "1  Half change", "new vs. rotated previous", C_HIST),
         (41, 17, "2  Adjust", "add change, rotate by age", C_HIST),
         (61, 17, "3  Filter", "[1, 2, 1] / 4 across comb", C_HIST)]
for x, w, t, s, c in steps:
    box(x, ya, w, ha, t, s, c)
for x in (18, 38, 58):
    arrow((x, ya + ha / 2), (x + 3, ya + ha / 2))
box(82, ya - 1.3, 17, 4.4, "Refined estimate", "", C_OUT)
box(82, ya + 3.9, 17, 4.4, "Context record", "", C_OUT)
arrow((78, ya + 2.2), (82, ya + 0.9)); arrow((78, ya + 4.8), (82, ya + 6.1))
ax.text(90.5, Y(ya + 9.6), "to equalizer / to network", fontsize=FS - 1.0, color=MUTED, ha="center", va="center")

# ---------------------------------------------------------------- (b) network
head(17.5, "(b) Neural soft demapper (per subcarrier, run for the I axis and for the Q axis)")
XI, XH, XO, XL = 36, 58, 78, 92


def node(x, y, fc, ec, r=0.95):
    ax.add_patch(Circle((x, Y(y)), r, fc=fc, ec=ec, lw=0.7, zorder=3))


def edges(src, dst, color, alpha):
    for x0, y0 in src:
        for x1, y1 in dst:
            ax.plot([x0, x1], [Y(y0), Y(y1)], color=color, lw=0.35, alpha=alpha, zorder=1)


feats = [("axis magnitude", 5), ("other-axis magnitude", 5), ("reliability weight", 3), ("I/Q sign agreement", 1),
         ("axis tag", 1), ("pilot change, Re", 3), ("pilot change, Im", 3), ("pilot age", 3), ("history valid", 1),
         ("phase drift", 4), ("neighbor change, Re", 3), ("neighbor change, Im", 3), ("filter residual, Re", 4),
         ("filter residual, Im", 3), ("weight change", 3)]
assert sum(b for _, b in feats) == 45 and len(feats) == 15
th = [(XI, y) for y in (23.5, 26.0, 28.5, 32.5, 35.0)]
cxn = [(XI, 39.5 + 2.15 * k) for k in range(15)]
hid = [(XH, 43.0 + 3.1 * k) for k in range(8)]
outs = [(XO, 29.0), (XO, 34.5), (XO, 40.0)]
edges(cxn, hid, EDGE[C_L1], 0.55); edges(hid, outs, EDGE[C_L2], 0.6); edges(th, outs, EDGE[C_L2], 0.45)
for x, y in th:
    node(x, y, C_FIX, EDGE[C_FIX])
ax.text(XI, Y(30.5), "⋮", fontsize=8, ha="center", va="center", color=MUTED)
for (x, y), (name, bits) in zip(cxn, feats):
    node(x, y, C_FIX, EDGE[C_FIX])
    ax.text(XI - 1.8, Y(y), name, fontsize=FS - 0.8, ha="right", va="center", color=INK)
    ax.text(XI - 16.5, Y(y), f"{bits}", fontsize=FS - 0.8, ha="right", va="center", color=MUTED)
for x, y in hid:
    node(x, y, C_L1, EDGE[C_L1], 1.1)
for k, (x, y) in enumerate(outs):
    node(x, y, C_L2, EDGE[C_L2], 1.1)
    arrow((x + 1.4, y), (XL - 4.5, y))
    ax.text(XL, Y(y), ["bits 0, 1", "bits 2, 3", "bits 4, 5"][k], fontsize=FS - 0.8, ha="center", va="center", color=INK)

# braces / group labels on the left
ax.text(1, Y(29.2), "Equalized sample\n(one axis, 8 bits)", fontsize=FS, fontweight="bold", color=INK, va="center")
ax.text(XI - 1.8, Y(29.2), "thermometer code", fontsize=FS - 0.8, ha="right", va="center", color=INK)
ax.text(1, Y(54.5), "Context\nfrom (a) and\nthe equalizer", fontsize=FS, fontweight="bold", color=INK, va="center")
ax.text(XI - 16.5, Y(37.4), "bits", fontsize=FS - 1.0, ha="right", va="center", color=MUTED)
# column captions
cap = dict(fontsize=FS, fontweight="bold", ha="center", va="center")
ax.text(XI, Y(20.6), "Inputs\n48 + 45 bits", color=EDGE[C_FIX], **cap)
ax.text(XH, Y(38.6), "Layer 1\n8 binary neurons", color=EDGE[C_L1], **cap)
ax.text(XO, Y(24.2), "Layer 2\n8-bit weights", color=EDGE[C_L2], **cap)
ax.text(XL, Y(24.2), "Output\n6-bit LLRs", color=EDGE[C_OUT], **cap)
ax.text(XO + 7, Y(46.5), "1, 2 or 3 outputs\n(QPSK, 16-QAM, 64-QAM),\none LLR pair each", fontsize=FS - 0.8, ha="center", va="center", color=MUTED)
ax.text(XH + 11, Y(62), "thermometer and hidden\nbits feed layer 2", fontsize=FS - 0.8, ha="center", va="center", color=MUTED)

# legend
ly = 72.3
for i, (c, s) in enumerate(((C_HIST, "fixed pilot-history arithmetic"), (C_FIX, "fixed input encoding"),
                            (C_L1, "learned, binary weights"), (C_L2, "learned, 8-bit weights"))):
    x = 1 + [0, 27, 49, 73][i]
    ax.add_patch(FancyBboxPatch((x, Y(ly) - 0.9), 2.0, 1.8, boxstyle="round,pad=0,rounding_size=0.3", fc=c, ec=EDGE[c], lw=0.7))
    ax.text(x + 2.8, Y(ly), s, fontsize=FS - 0.6, color=INK, va="center")

for out in (os.path.join(ROOT, "reports/conference/figures/history_demapper.pdf"), os.path.join(HERE, "history_demapper.png")):
    fig.savefig(out, dpi=220)
    print("wrote", out)
