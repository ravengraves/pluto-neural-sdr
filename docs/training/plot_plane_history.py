"""Plot the recorded Keras training and validation loss of the symbol-correction plane (dec_all_heads4_v9_tdd)."""
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    source = Path(__file__).resolve().parent
    hist = json.loads((source / "plane_v9_history.json").read_text())
    rows, best = hist["epochs"], hist["best_epoch"]
    epoch = [r["epoch"] for r in rows]
    fig, ax = plt.subplots(figsize=(8, 4.2), constrained_layout=True)
    ax.plot(epoch, [r["loss"] for r in rows], "o-", color="#19758b", linewidth=1.8, markersize=5, label="Training loss")
    ax.plot(epoch, [r["val_loss"] for r in rows], "s-", color="#8c4a18", linewidth=1.8, markersize=5, label="Validation loss")
    ax.axvline(best, color="#666666", linestyle="--", linewidth=1)
    bv = rows[best - 1]["val_loss"]
    ax.annotate(f"Checkpoint kept: epoch {best}\nvalidation {bv:.4f}", (best, bv), xytext=(18, 26),
                textcoords="offset points", fontsize=9, arrowprops={"arrowstyle": "-", "color": "#666666"})
    for r in rows:
        if r["epoch"] > 1 and r["learning_rate"] != rows[r["epoch"] - 2]["learning_rate"]:
            ax.annotate(f"lr {r['learning_rate']:.1e}", (r["epoch"], r["loss"]), xytext=(0, 9),
                        textcoords="offset points", ha="center", fontsize=8, color="#555555")
    ax.set_title("Symbol-correction plane (BNN): training and validation loss", loc="left", fontsize=11)
    ax.set_xlabel("Epoch")
    ax.set_ylabel("Loss (MSE + 8 × bit cross-entropy)")
    ax.set_xticks(epoch)
    ax.grid(axis="y", alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False, loc="center right")
    fig.savefig(source.parent / "figures" / "plane_training_validation.png", dpi=220, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    main()
