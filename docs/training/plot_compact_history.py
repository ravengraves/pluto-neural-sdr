#!/usr/bin/env python3
"""Training and validation of the compact pilot-history soft demapper (nn/models/compact_history).

Top row: decoded block error rate on the fixed training and validation probes (48 blocks per capture, 2,304 blocks)
at the three recorded checkpoints; the circled checkpoint is the one kept. Bottom row: block error rate on the full
validation split at each of the eight transmit-gain levels for the three receiver settings.
Data: compact_history_validation.json. Run: python3 plot_compact_history.py -> ../figures/compact_history_training_validation.png
"""
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
D = json.loads((HERE / "compact_history_validation.json").read_text())
INK, GRID = "#24354a", "#d9dee4"
TRAIN, VAL = "#336996", "#b8651a"
ARMS = [("conventional", "Conventional", "#555555", "o"), ("history_maxlog", "Pilot history, max-log", "#b8651a", "s"),
        ("history_neural", "Pilot history, neural demapper", "#267555", "D")]


def main():
    plt.rcParams.update({"font.size": 8, "axes.edgecolor": INK, "axes.labelcolor": INK, "xtick.color": INK,
                         "ytick.color": INK, "axes.spines.top": False, "axes.spines.right": False})
    fig, axes = plt.subplots(2, 3, figsize=(7.16, 4.3))
    n = D["probe_blocks"]
    for j, (name, m) in enumerate(D["modulations"].items()):
        ax = axes[0, j]
        steps = [c["step"] for c in m["checkpoints"]]
        tr = [100 * c["train_probe_errors"] / n for c in m["checkpoints"]]
        va = [100 * c["validation_probe_errors"] / n for c in m["checkpoints"]]
        ax.plot(steps, tr, "-o", color=TRAIN, lw=1.5, ms=4, label="Training probe")
        ax.plot(steps, va, "-s", color=VAL, lw=1.5, ms=4, label="Validation probe")
        kept = int(m["selected"].rsplit("bce", 1)[1])
        i = steps.index(kept)
        ax.plot([kept], [va[i]], "o", ms=11, mfc="none", mec=INK, mew=1.2, label="Checkpoint kept")
        lo, hi = min(tr + va), max(tr + va)
        pad = max(0.6, 0.6 * (hi - lo))
        ax.set_ylim(lo - pad, hi + pad)
        ax.set_xscale("log", base=2); ax.set_xticks(steps); ax.set_xticklabels([str(s) for s in steps]); ax.minorticks_off()
        ax.set_xlim(100, 660)
        ax.text(0, 1.05, name, transform=ax.transAxes, fontsize=9, color=INK, fontweight="bold")
        ax.set_xlabel("Training step")
        ax.grid(axis="y", color=GRID, lw=0.6)
        if j == 0:
            ax.set_ylabel("Probe BLER (%)")
            fig.legend(*ax.get_legend_handles_labels(), frameon=False, fontsize=7.5, ncol=3, loc="upper center",
                       bbox_to_anchor=(0.5, 1.0))
        ax = axes[1, j]
        for key, label, col, mk in ARMS:
            lv = m["full"][key]["validation"]["by_level"]
            x = [int(k) for k in lv]
            y = [100 * v["errors"] / v["blocks"] for v in lv.values()]
            ax.plot(x, [b if b > 0 else float("nan") for b in y], "-" + mk, color=col, lw=1.5, ms=3.5, label=label)
            for a, b, v in zip(x, y, lv.values()):
                if b == 0:   # no failed block: open triangle at one block in the level total
                    ax.plot([a], [100 / v["blocks"]], "v", ms=4.5, mfc="none", mec=col, mew=1.0)
        ax.set_yscale("log"); ax.set_ylim(0.01, 150); ax.set_yticks([0.01, 0.1, 1, 10, 100]); ax.set_yticklabels(["0.01", "0.1", "1", "10", "100"]); ax.minorticks_off()
        ax.set_xticks(range(1, 9))
        ax.set_xlabel("Gain level (1 = highest gain)")
        ax.grid(axis="y", color=GRID, lw=0.6)
        if j == 0:
            ax.set_ylabel("Validation BLER (%)")
            fig.legend(*ax.get_legend_handles_labels(), frameon=False, fontsize=7.5, ncol=3, loc="upper center",
                       bbox_to_anchor=(0.5, 0.475))
    fig.tight_layout(rect=(0, 0, 1, 0.95), h_pad=4.2)
    fig.savefig(HERE.parent / "figures" / "compact_history_training_validation.png", dpi=200, facecolor="white")


if __name__ == "__main__":
    main()
