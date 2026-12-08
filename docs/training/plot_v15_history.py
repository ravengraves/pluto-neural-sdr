"""Render the recorded v15 optimizer and checkpoint-selection metrics."""
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    source = Path(__file__).resolve().parent
    history = json.loads((source / "v15-curve-history.json").read_text())
    rows = history["epochs"]
    best = history["best_epoch"]
    epoch = [row["epoch"] for row in rows]
    loss = [row["train_curve_loss"] for row in rows]
    bler = [100 * row["validation_macro_bler"] for row in rows]
    fig, (train, val) = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True,
                                      constrained_layout=True)
    fig.suptitle("Pluto v15 reliability model: training and validation")
    for ax, series, color, title, label in [
        (train, loss, "#19758b", "Training: regularized interpolated objective",
         "Objective (unitless)"),
        (val, bler, "#8c4a18", "Validation: exact-decoder macro BLER",
         "Macro BLER (%)"),
    ]:
        ax.plot(epoch, series, "o-", color=color, linewidth=1.6, markersize=4)
        ax.axvline(best, color="#666666", linestyle="--", linewidth=1)
        ax.set_title(title, loc="left", fontsize=10)
        ax.set_ylabel(label)
        ax.grid(axis="y", alpha=0.25)
        ax.spines[["top", "right"]].set_visible(False)
        ax.ticklabel_format(useOffset=False, axis="y")
    val.annotate(f"Selected: epoch {best}\n{bler[epoch.index(best)]:.4f}%",
                 (best, bler[epoch.index(best)]), xytext=(14, 46),
                 textcoords="offset points", fontsize=9,
                 arrowprops={"arrowstyle": "-", "color": "#666666"})
    val.set_xticks(epoch)
    val.set_xlabel("Epoch (recorded every 10 epochs)")
    fig.savefig(source.parent / "figures" / "pluto_v15_training_validation.png",
                dpi=220, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    main()
