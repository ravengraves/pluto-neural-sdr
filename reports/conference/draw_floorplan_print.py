#!/usr/bin/env python3
"""Print-size floorplans for the paper: no title or description (those go in the LaTeX caption),
die cropped tight, short legend labels at 6 pt. Each figure is drawn at its printed width (3.5 in).
Reuses the site geometry and block classification of vivado/floorplan/floorplan_plot.py.
Usage: draw_floorplan_print.py [--dump floorplan_dump] [--out figures]
"""
import argparse, collections, os, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PatchCollection
from matplotlib.patches import Patch, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "vivado", "floorplan"))
import floorplan_plot as fp

INK, INK2, EMPTY_FILL, EMPTY_EDGE = "#0b0b0b", "#52514e", "#ecebe7", "#d2d1cb"
SHORT = {  # print labels; colours and keys come from floorplan_plot
    "analog": "AD9363 interface", "host": "Host interface (AXI, DMA, SPI)", "regs": "Control registers + AGC",
    "sync": "Sync, CFO, TDD control", "fft": "Shared FFT / IFFT", "eq": "Channel est. / equalizer",
    "llr": "LLR demapper + RX buffers", "ldpc": "LDPC codec, CRC, framing", "bnn": "Neural soft demapper",
    "hist": "Pilot history + smoothing", "tx": "TX framer / grid / CP",
    "ad9361": "axi_ad9361", "pack": "cpack / upack", "dma": "AXI DMA (ADC + DAC)", "ic": "AXI interconnect, PS7",
    "spi": "AXI SPI", "agc": "Fabric AGC", "mix": "NCO mixer / CP removal", "boot": "Bootstrap profile RX",
    "tdd": "TDD slot controller", "fftbank": "FFT data banks", "eqsub": "Equalizer CORDIC / recip.",
    "rxbuf": "RX buffers / FIFO", "ldpc_dec": "LDPC decoder", "defr": "Deframer + CRC", "ldpc_enc": "LDPC encoder",
    "bnn_eng": "Neural demapper engine", "bnn_pop": "XNOR/popcount lanes", "txgrid": "TX grid / QAM / CP",
}
DETAIL_SHORT = {"regs": "AXI-Lite registers", "sync": "Schmidl-Cox sync", "fft": "FFT core", "eq": "Channel equalizer",
                "llr": "Max-log LLR demapper", "tx": "TX framer + CRC"}
WIDTH_IN, FONT = 3.5, 6.0


def draw(cells, sites, groups, classify, labels, out, rows):
    geo = fp.site_geometry(sites)
    occ = collections.defaultdict(collections.Counter)
    for c in cells:
        occ[c["site"]][classify(c["name"])] += 1
    xs = [g[0] for g in geo.values()] + [g[0] + g[2] for g in geo.values()]
    ys = [g[1] for g in geo.values()] + [g[1] + g[3] for g in geo.values()]
    x0, x1, y0, y1 = min(xs) - 1.5, max(xs) + 1.5, min(ys) - 1.5, max(ys) + 1.5
    die_h = WIDTH_IN * (y1 - y0) / (x1 - x0)
    leg_h = rows * (FONT * 1.55 / 72) + 0.06
    fig = plt.figure(figsize=(WIDTH_IN, die_h + leg_h))
    ax = fig.add_axes([0, leg_h / (die_h + leg_h), 1, die_h / (die_h + leg_h)])
    ax.add_collection(PatchCollection([Rectangle(g[:2], g[2], g[3]) for g in geo.values() if g[4] != "ram18"],
                                      facecolor=EMPTY_FILL, edgecolor=EMPTY_EDGE, linewidth=0.1))
    per = collections.defaultdict(list)
    for site, cnt in occ.items():
        if site in geo:
            per[cnt.most_common(1)[0][0]].append(Rectangle(geo[site][:2], geo[site][2], geo[site][3]))
    for key, _, col in groups:
        if per.get(key):
            ax.add_collection(PatchCollection(per[key], facecolor=col, edgecolor="white", linewidth=0.12))
    cr = collections.defaultdict(lambda: [1e9, 1e9, -1e9, -1e9])
    for s in sites:
        g = geo.get(s["site"])
        if g is None or not s["clock_region"]:
            continue
        b = cr[s["clock_region"]]
        b[0], b[1], b[2], b[3] = min(b[0], g[0]), min(b[1], g[1]), max(b[2], g[0] + g[2]), max(b[3], g[1] + g[3])
    for x_0, y_0, x_1, y_1 in cr.values():
        ax.add_patch(Rectangle((x_0 - 0.8, y_0 - 0.8), x_1 - x_0 + 1.6, y_1 - y_0 + 1.6, fill=False, edgecolor=INK2,
                               linewidth=0.4, linestyle=(0, (4, 3)), alpha=0.7))
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect("equal"); ax.axis("off")
    counts = collections.Counter(classify(c["name"]) for c in cells)
    handles = [Patch(facecolor=col, edgecolor="none", label=f"{labels[key]} ({counts[key]:,})") for key, _, col in groups]
    handles.append(Patch(facecolor=EMPTY_FILL, edgecolor=EMPTY_EDGE, linewidth=0.4, label="Unused site"))
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, (leg_h - 0.03) / (die_h + leg_h)), ncol=2, frameon=False, fontsize=FONT,
               labelcolor=INK, handlelength=1.0, handleheight=0.8, handletextpad=0.5, columnspacing=1.0,
               labelspacing=0.3, borderpad=0.1, borderaxespad=0.0)
    fig.savefig(out, facecolor="white", bbox_inches="tight", pad_inches=0.02); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dump", default=os.path.join(HERE, "floorplan_dump"))
    ap.add_argument("--out", default=os.path.join(HERE, "figures"))
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    cells = fp.read_tsv(os.path.join(a.dump, "cells.tsv")); sites = fp.read_tsv(os.path.join(a.dump, "sites.tsv"))
    rows = (len(fp.DETAIL) + 2) // 2   # same canvas height for both so the dies align side by side
    draw(cells, sites, fp.MAJOR, fp.major_group, SHORT, os.path.join(a.out, "floorplan_modules.pdf"), rows)
    draw(cells, sites, fp.DETAIL, fp.detail_group, {**SHORT, **DETAIL_SHORT}, os.path.join(a.out, "floorplan_detail.pdf"), rows)
    print(len(cells), "placed cells")


if __name__ == "__main__":
    main()
