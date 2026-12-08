"""Draw the capture-balanced training/validation probes and model-selection curves."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D


HERE = Path(__file__).resolve().parent
STYLES = {
    "ref_lr020": ("Head 0.20", "#757575", "o"),
    "head_lr005": ("Head 0.05", "#2b6491", "s"),
    "binary_lr010": ("Binary 0.10", "#bb671e", "^"),
    "binary_lr030": ("Binary 0.30", "#077b70", "D"),
    "identity_lr005": ("Identity 0.05", "#a14479", "v"),
    "identity_lr010": ("Identity 0.10", "#616921", "P"),
}


def main():
    with (HERE / "three_radio_curves.csv").open() as f:
        rows = list(csv.DictReader(f))
    with (HERE / "three_radio_selection.csv").open() as f:
        winners = {row["modulation"]: row for row in csv.DictReader(f)}
    fig, axes = plt.subplots(2, 3, figsize=(7.16, 3.7), sharex=True)
    for col, mod in enumerate(("QPSK", "16-QAM", "64-QAM")):
        selected = winners[mod]
        def series(trial, split):
            return sorted(
                (r for r in rows if (r["modulation"], r["trial"], r["split"])
                 == (mod, trial, split)),
                key=lambda r: int(r["step"]),
            )
        top, bottom = axes[:, col]
        for split, color, marker in (("train", "#393939", "o"), ("validation", "#8262a3", "s")):
            pts = series(selected["display_trial"], split)
            top.plot([int(r["step"]) for r in pts], [float(r["loss"]) for r in pts],
                     color=color, marker=marker, ms=2.6, lw=1.1, label=split.capitalize())
        for trial, (label, color, marker) in STYLES.items():
            pts = series(trial, "validation")
            if not pts:
                continue
            bottom.plot([int(r["step"]) for r in pts], [100*float(r["bler"]) for r in pts],
                        label=label, color=color, marker=marker, ms=2.6, lw=.9)
        sel_step = int(selected["selected_step"])
        trace = series(selected["display_trial"], "validation")
        y = next(100*float(r["bler"]) for r in trace if int(r["step"]) == sel_step)
        bottom.plot(sel_step, y, marker="o", ms=7, fillstyle="none", mec="black",
                    mew=1.1, clip_on=False)
        top.set_title(mod, fontsize=9)
        bottom.set_xlabel("Optimizer step", fontsize=8)
        bottom.set_xticks([0, 32, 64, 96, 128])
        for ax in (top, bottom):
            ax.spines[["top", "right"]].set_visible(False)
            ax.grid(axis="y", lw=.4, color=".85")
            ax.tick_params(labelsize=7)
    axes[0, 0].set_ylabel("Smooth block loss", fontsize=8)
    axes[1, 0].set_ylabel("Validation BLER (%)", fontsize=8)
    handles = [*axes[0, 0].get_legend_handles_labels()[0], *axes[1, 2].get_legend_handles_labels()[0]]
    handles.append(Line2D([], [], color="black", marker="o", linestyle="", fillstyle="none",
                          markersize=6, label="Kept"))
    fig.legend(handles=handles, loc="upper center", ncol=5, frameon=False,
               handlelength=1.1, columnspacing=1.05, fontsize=7)
    fig.subplots_adjust(left=.10, right=.985, bottom=.11, top=.80, wspace=.32, hspace=.23)
    dest = HERE.parents[1] / "reports/conference/figures"
    fig.savefig(dest / "three_radio_tuning.pdf")
    plt.close(fig)


if __name__ == "__main__":
    main()
