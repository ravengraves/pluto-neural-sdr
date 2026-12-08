#!/usr/bin/env python3
"""Module-coloured floorplan of the Pluto (xc7z010) bitstream from the floorplan_dump.tcl TSVs.

Two figures: `pluto_floorplan_modules.png` (major functional blocks) and `pluto_floorplan_detail.png` (the same
with the receiver, transmitter and shell split further; related parts share one hue in different shades).
Every slice / BRAM / DSP site is coloured by the block owning most of the leaf cells placed in it. The legend
counts placed leaf cells (LUTs, FFs, carry chains, RAM/DSP primitives), not LUTs alone.
Usage: floorplan_plot.py --dump <dir with cells.tsv sites.tsv info.tsv> --out <dir>
(after robodogoo tools/default_chip/floorplan_plot.py)
"""
import argparse, collections, csv, os, re
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PatchCollection
from matplotlib.patches import Patch, Rectangle

SURFACE, INK, INK2, EMPTY_FILL, EMPTY_EDGE = "#fcfcfb", "#0b0b0b", "#52514e", "#ecebe7", "#dcdbd5"
CORE = "i_system_wrapper/system_i/kbnn_modem/inst/g_modem.u_core/"
MODEM = "i_system_wrapper/system_i/kbnn_modem/"
SYS = "i_system_wrapper/system_i/"

# (key, legend label, colour).  Hue families: analog = teal, host = grey/pink, sync/TDD = green, FFT = purple,
# RX datapath = orange/red, LDPC = blue shades, BNN = yellow/gold, TX = brown.
MAJOR = [
    ("analog", "AD9363 analog interface (axi_ad9361, cpack/upack)", "#1b9e9e"),
    ("host", "Host interface (ARM AXI, DMAs, SPI, interconnect, resets)", "#9a9891"),
    ("regs", "Modem control registers + AGC", "#d6408f"),
    ("sync", "Time sync: Schmidl-Cox detector, NCO/CFO, TDD slot control", "#1baf7a"),
    ("fft", "FFT / IFFT (shared memory radix-2, TX and RX)", "#7b4fd1"),
    ("eq", "Channel estimation / equaliser", "#eb6834"),
    ("llr", "LLR demapper + RX symbol buffers", "#f2a35c"),
    ("ldpc", "LDPC (encoder + decoder, CRC, framing)", "#2a78d6"),
    ("bnn", "BNN engine + symbol-correction wrapper", "#e2b100"),
    ("nllr", "Neural LLR (compiled thermometer BNN + int8 head ROM)", "#9c7a00"),
    ("tx", "TX framer / grid / CP insert", "#8d5a3b"),
]
DETAIL = [
    ("ad9361", "axi_ad9361 (ADC/DAC interface, delay control)", "#1b9e9e"),
    ("pack", "cpack / upack (DMA sample packing)", "#7dd3d3"),
    ("dma", "AXI DMA controllers (ADC + DAC)", "#6f6e68"),
    ("ic", "AXI interconnect, PS7 glue, resets", "#b3b1aa"),
    ("spi", "AXI SPI (AD9363 control)", "#d9d7d0"),
    ("regs", "Modem AXI-Lite registers", "#d6408f"),
    ("agc", "Fabric AGC (CTRL_IN gain stepping)", "#f08cc0"),
    ("sync", "Schmidl-Cox sync + CORDIC", "#1baf7a"),
    ("mix", "NCO mixer / CP removal (CFO correction)", "#7fd9b4"),
    ("boot", "Bootstrap profile receiver (sync-symbol differential decode)", "#4cc48f"),
    ("tdd", "TDD slot controller (ENSM, frame release)", "#0d6b48"),
    ("fft", "FFT core (butterfly, twiddle, sequencer)", "#7b4fd1"),
    ("fftbank", "FFT data banks / CP buffer", "#b89ae8"),
    ("eq", "Channel equaliser (LS, interpolation, MMSE)", "#eb6834"),
    ("eqsub", "Equaliser CORDIC / reciprocal / Gold sequence", "#f6b094"),
    ("llr", "LLR demapper", "#c93d1f"),
    ("rxbuf", "RX symbol buffers / FIFO to DMA", "#f7cfa5"),
    ("ldpc_dec", "LDPC decoder (layered min-sum, Z=64)", "#2a78d6"),
    ("defr", "Deframer (hard decisions, segments, CRC)", "#86b6ef"),
    ("ldpc_enc", "LDPC encoder", "#104281"),
    ("bnn_eng", "BNN engine (256-wide XNOR/popcount, weight RAM)", "#e2b100"),
    ("bnn_wrap", "BNN symbol-correction wrapper (features, tanh, table)", "#f5dc78"),
    ("nllr", "Neural LLR (compiled thermometer BNN + int8 head ROM)", "#9c7a00"),
    ("tx", "TX framer + CRC", "#8d5a3b"),
    ("txgrid", "TX grid / QAM map / CP insert", "#c9957a"),
]


def detail_group(name):
    if name.startswith(CORE):
        r = name[len(CORE):]
        if r.startswith("u_fft/"):
            return "fftbank" if ("u_bank" in r or "/u_cp/" in r) else "fft"
        if r.startswith("u_rx/u_bnn/"):
            return "bnn_eng" if r.startswith("u_rx/u_bnn/u_eng/") else "bnn_wrap"
        if r.startswith("u_rx/u_defr/"):
            return "ldpc_dec" if r.startswith("u_rx/u_defr/u_dec/") else "defr"
        if r.startswith("u_rx/u_ce/"):
            return "eqsub" if re.match(r"u_rx/u_ce/u_(atan|rc|gold|sc)/", r) else "eq"
        if r.startswith("u_rx/u_sync/"):
            return "sync"
        if r.startswith("u_rx/u_mix/") or r.startswith("u_rx/u_cp/"):
            return "mix"
        if r.startswith("u_rx/u_boot_rx/"):
            return "boot"
        if r.startswith("u_rx/u_llr/"):
            return "llr"
        if r.startswith("u_rx/u_neural_llr/"):
            return "nllr"
        if r.startswith("u_rx/"):
            return "rxbuf"
        if r.startswith("u_tx/u_fr/u_enc/"):
            return "ldpc_enc"
        if r.startswith("u_tx/u_fr/"):
            return "tx"
        if r.startswith("u_tx/"):
            return "txgrid"
        return "regs"
    if name.startswith(MODEM):
        r = name[len(MODEM):]
        if "u_tdd" in r:
            return "tdd"
        if "u_agc" in r:
            return "agc"
        return "regs"
    if name.startswith(SYS):
        r = name[len(SYS):]
        if r.startswith("axi_ad9361/"):
            return "ad9361"
        if r.startswith("cpack") or r.startswith("tx_upack"):
            return "pack"
        if "dma" in r.split("/")[0]:
            return "dma"
        if r.startswith("axi_spi"):
            return "spi"
        return "ic"
    return "ic"   # IO buffers and top-level glue


MAJOR_OF = {"ad9361": "analog", "pack": "analog", "dma": "host", "ic": "host", "spi": "host", "regs": "regs", "agc": "regs",
            "sync": "sync", "mix": "sync", "boot": "sync", "tdd": "sync", "fft": "fft", "fftbank": "fft", "eq": "eq", "eqsub": "eq",
            "llr": "llr", "rxbuf": "llr", "ldpc_dec": "ldpc", "defr": "ldpc", "ldpc_enc": "ldpc", "bnn_eng": "bnn",
            "bnn_wrap": "bnn", "nllr": "nllr", "tx": "tx", "txgrid": "tx"}


def major_group(name):
    return MAJOR_OF[detail_group(name)]


def read_tsv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def site_geometry(sites):
    geo, r18_base = {}, {}
    for s in sites:
        m = re.match(r"RAMB18_X(\d+)Y(\d+)", s["site"])
        if m and int(m.group(2)) % 2 == 0:
            r18_base[(int(m.group(1)), int(m.group(2)))] = int(s["rpm_y"])
    for s in sites:
        n, x, y = s["site"], int(s["rpm_x"]), int(s["rpm_y"])
        if n.startswith("SLICE_"):
            geo[n] = (x - 0.85, y - 0.85, 1.7, 1.7, "slice")
        elif n.startswith("RAMB36_"):
            geo[n] = (x - 1.6, y - 0.8, 3.2, 9.6, "ram36")
        elif n.startswith("RAMB18_"):
            m = re.match(r"RAMB18_X(\d+)Y(\d+)", n)
            bx, by = int(m.group(1)), int(m.group(2))
            geo[n] = (x - 2.6, r18_base.get((bx, by - by % 2), y) - 0.8 + (by % 2) * 5, 3.2, 4.6, "ram18")
        elif n.startswith("DSP48_"):
            geo[n] = (x - 1.6, y - 0.8, 3.2, 4.6, "dsp")
    return geo


def floorplan(cells, sites, groups, classify, title, out, info, fw):
    geo = site_geometry(sites)
    occ = collections.defaultdict(collections.Counter)
    for c in cells:
        occ[c["site"]][classify(c["name"])] += 1
    fig, ax = plt.subplots(figsize=(10.5, 11.5), dpi=200)
    fig.patch.set_facecolor(SURFACE); ax.set_facecolor(SURFACE)
    bg = [Rectangle(g[:2], g[2], g[3]) for g in geo.values() if g[4] in ("slice", "ram36", "dsp")]
    ax.add_collection(PatchCollection(bg, facecolor=EMPTY_FILL, edgecolor=EMPTY_EDGE, linewidth=0.15))
    per = collections.defaultdict(list)
    for site, cnt in occ.items():
        if site in geo:
            per[cnt.most_common(1)[0][0]].append(Rectangle(geo[site][:2], geo[site][2], geo[site][3]))
    for key, _, col in groups:
        if per.get(key):
            ax.add_collection(PatchCollection(per[key], facecolor=col, edgecolor=SURFACE, linewidth=0.25))
    xs = [g[0] for g in geo.values()] + [g[0] + g[2] for g in geo.values()]
    ys = [g[1] for g in geo.values()] + [g[1] + g[3] for g in geo.values()]
    ax.set_xlim(min(xs) - 2, max(xs) + 2); ax.set_ylim(min(ys) - 2, max(ys) + 2)
    ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)
    cr = collections.defaultdict(lambda: [1e9, 1e9, -1e9, -1e9])
    for s in sites:
        g = geo.get(s["site"])
        if g is None or not s["clock_region"]:
            continue
        b = cr[s["clock_region"]]
        b[0], b[1], b[2], b[3] = min(b[0], g[0]), min(b[1], g[1]), max(b[2], g[0] + g[2]), max(b[3], g[1] + g[3])
    for name, (x0, y0, x1, y1) in cr.items():
        ax.add_patch(Rectangle((x0 - 0.8, y0 - 0.8), x1 - x0 + 1.6, y1 - y0 + 1.6, fill=False, edgecolor=INK2,
                               linewidth=0.5, linestyle=(0, (4, 3)), alpha=0.6))
        ax.text(x0 + 0.5, y1 - 0.5, name, fontsize=6.5, color=INK2, va="top", ha="left", alpha=0.9)
    counts = collections.Counter(classify(c["name"]) for c in cells)
    handles = [Patch(facecolor=col, edgecolor="none", label=f"{label}  ({counts[key]:,})") for key, label, col in groups]
    handles.append(Patch(facecolor=EMPTY_FILL, edgecolor=EMPTY_EDGE, label="Unused site"))
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.005), ncol=2, frameon=False, fontsize=7.8,
              labelcolor=INK, handlelength=1.2, columnspacing=1.2)
    fig.suptitle(title, fontsize=13, color=INK, x=0.02, ha="left", y=0.99)
    fig.text(0.02, 0.955, f"{info.get('part', '')} routed placement of {os.path.basename(info.get('checkpoint', ''))} "
             "(the " + fw + " firmware), Vivado 2025.2, 100 MHz processing clock. Each slice / BRAM / DSP "
             "site is coloured by the block owning most of its placed cells; legend counts are placed leaf cells; dashed boxes are clock regions.",
             fontsize=7.6, color=INK2, ha="left", va="top", wrap=True)
    rows = (len(handles) + 1) // 2
    fig.subplots_adjust(left=0.01, right=0.99, top=0.91, bottom=0.015 + 0.0165 * rows)
    fig.savefig(out, facecolor=SURFACE); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dump", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--fw", default="pluto_tdd_dma_valid")
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    cells = read_tsv(os.path.join(a.dump, "cells.tsv")); sites = read_tsv(os.path.join(a.dump, "sites.tsv"))
    info = {r[0]: r[1] for r in csv.reader(open(os.path.join(a.dump, "info.tsv")), delimiter="\t")}
    floorplan(cells, sites, MAJOR, major_group, "Pluto xc7z010: OFDM modem bitstream by functional block",
              os.path.join(a.out, "pluto_floorplan_modules.png"), info, a.fw)
    floorplan(cells, sites, DETAIL, detail_group, "Pluto xc7z010: functional blocks in detail",
              os.path.join(a.out, "pluto_floorplan_detail.png"), info, a.fw)
    tot = collections.Counter(detail_group(c["name"]) for c in cells)
    for k, lab, _ in DETAIL:
        print(f"{tot[k]:7d}  {lab}")
    print(f"{sum(tot.values()):7d}  total placed cells")


if __name__ == "__main__":
    main()
