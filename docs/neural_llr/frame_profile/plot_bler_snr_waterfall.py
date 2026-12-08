#!/usr/bin/env python3
"""BLER waterfall against measured pilot SNR for the four receiver modes, from bler_snr_phases.csv.

Two-second windows are grouped by mean pilot SNR into half-open 0.5 dB bins per modulation and mode.
Each point is pooled BLER (bad blocks / observed blocks) at the mean SNR of its bin. Red whiskers are
plus and minus one bootstrap standard error of the pooled BLER (10,000 resamples of whole windows,
fixed seed); pass --ci95 for the 95% percentile interval. An open triangle marks a bin with no block
errors, drawn at one block in the observed total. Bins with fewer than --min-windows windows are skipped.
Usage: plot_bler_snr_waterfall.py [--ci95] [--min-windows 3]  ->  bler_snr_waterfall.svg / .pdf
"""
import argparse, csv, math
from collections import defaultdict
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

HERE = Path(__file__).resolve().parent
MODES = [("both_off", "Both off", "#555555", "o"), ("decoder_only", "Soft demapper only", "#336996", "s"),
         ("plane_only", "Plane only", "#b8651a", "^"), ("both_on", "Both on", "#267555", "D")]
MODS = ["QPSK", "16-QAM", "64-QAM"]
CI_COLOR, RESAMPLES, SEED, BIN_DB = "#d62728", 10000, 20261207, 0.5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ci95", action="store_true"); ap.add_argument("--min-windows", type=int, default=3)
    a = ap.parse_args()
    bins = defaultdict(list)
    for r in csv.DictReader(open(HERE / "bler_snr_phases.csv")):
        if r["mean_snr_db"]:
            snr = float(r["mean_snr_db"])
            bins[(r["modulation"], r["receiver_mode"], math.floor(snr / BIN_DB))].append(
                (snr, int(r["bad_blocks"]), int(r["observed_blocks"])))
    rng = np.random.default_rng(SEED)
    plt.rcParams.update({"pdf.fonttype": 42})
    fig, axes = plt.subplots(1, 3, figsize=(7.16, 2.9), sharey=True)
    fig.subplots_adjust(left=0.085, right=0.995, bottom=0.2, top=0.8, wspace=0.08)
    windows = 0
    for ax, mod in zip(axes, MODS):
        for off, (key, label, color, marker) in enumerate(MODES):
            xs, ys, prev = [], [], None
            for (m, k, idx), w in sorted(bins.items()):
                if m != mod or k != key or len(w) < a.min_windows:
                    continue
                w = np.array(w, dtype=float); windows += len(w)
                x, bad, obs = w[:, 0].mean(), w[:, 1].sum(), w[:, 2].sum()
                if prev is not None and idx != prev + 1:        # break the line at empty bins
                    xs.append(np.nan); ys.append(np.nan)
                prev = idx
                if bad == 0:                                    # no errors: mark the resolution limit
                    ax.plot(x, 1 / obs, marker="v", ms=3.5, mec=color, mfc="white", mew=0.7, ls="none", zorder=3)
                    xs.append(np.nan); ys.append(np.nan)
                    continue
                pick = rng.integers(0, len(w), size=(RESAMPLES, len(w)))
                boot = w[pick, 1].sum(axis=1) / w[pick, 2].sum(axis=1)
                p = bad / obs
                lo, hi = np.percentile(boot, [2.5, 97.5]) if a.ci95 else (p - boot.std(ddof=1), p + boot.std(ddof=1))
                lo = max(lo, 0.5 / obs)                         # keep the lower whisker on the log axis
                ax.plot([x, x], [lo, hi], color=CI_COLOR, lw=0.6, alpha=0.75, zorder=1)
                xs.append(x); ys.append(p)
            ax.plot(xs, ys, color=color, marker=marker, ms=3, lw=0.95, mec="#222222", mew=0.3, zorder=2)
        ax.set_yscale("log"); ax.set_ylim(1e-6, 1.6)
        ax.set_xlabel(f"{mod}: pilot SNR (dB)", fontsize=8)
        ax.tick_params(labelsize=7); ax.grid(axis="y", which="major", lw=0.45, color="0.85"); ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
    axes[0].set_ylabel("Block error rate", fontsize=8)
    handles = [Line2D([], [], color=c, marker=m, ms=4, lw=1, mec="#222222", mew=0.3, label=l) for _, l, c, m in MODES]
    what = "95% bootstrap confidence interval" if a.ci95 else "±1 bootstrap standard error"
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, 1.0), ncol=4, frameon=False, fontsize=8,
               title=f"Pooled BLER per 0.5 dB bin; red whiskers: {what}; open triangle: no block errors", title_fontsize=7.5)
    for ext in ("svg", "pdf"):
        fig.savefig(HERE / f"bler_snr_waterfall.{ext}", facecolor="white")
    print("windows plotted:", windows, "of", sum(len(v) for v in bins.values()))


if __name__ == "__main__":
    main()
