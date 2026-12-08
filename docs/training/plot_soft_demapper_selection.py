"""Plot the recorded validation checkpoints of the neural soft demapper (nn/models/bidirectional_waterfall).

nn/train_waterfall_receiver.py fine-tunes the demapper for 64 steps per modulation and scores exact
LDPC block errors on the validation captures at steps 0, 4, 16, 32 and 64. No training loss was
recorded. The curve is validation BLER with both neural stages on, the quantity used to pick the
checkpoint, shown as the change from the starting model (step 0).
"""
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

SERIES = [("0", "QPSK", "#19758b", "o"), ("1", "16-QAM", "#8c4a18", "s"), ("2", "64-QAM", "#5b4a9c", "^")]


def main():
    source = Path(__file__).resolve().parent
    mods = json.loads((source / "soft_demapper_selection.json").read_text())["mods"]
    fig, ax = plt.subplots(figsize=(8, 4.2), constrained_layout=True)
    ax.axhline(0, color="#666666", linewidth=0.8)
    steps = []
    for (key, name, color, marker), offset in zip(SERIES, ((16, 26), (16, -30), (34, 30))):
        m = mods[key]
        blocks = sum(c["blocks"] for c in m["validation"])
        steps = [c["step"] for c in m["checkpoints"]]
        bler = [100 * c["errors"][2] / blocks for c in m["checkpoints"]]        # errors[2]: both stages on
        delta = [b - bler[0] for b in bler]
        kept = steps.index(m["selected_step"])
        ax.plot(range(len(steps)), delta, marker + "-", color=color, linewidth=1.8, markersize=5,
                label=f"{name} (starts at {bler[0]:.2f}%, {blocks:,} blocks)")
        ax.plot(kept, delta[kept], marker, color=color, markersize=11, markerfacecolor="none", markeredgewidth=1.6)
        ax.annotate(f"Checkpoint kept: step {m['selected_step']}\nvalidation {bler[kept]:.2f}%", (kept, delta[kept]),
                    xytext=offset, textcoords="offset points", fontsize=9,
                    arrowprops={"arrowstyle": "-", "color": "#666666"})
    ax.set_title("Neural soft demapper: validation BLER at the recorded checkpoints", loc="left", fontsize=11)
    ax.set_xticks(range(len(steps))); ax.set_xticklabels(steps)
    ax.set_xlabel("Training step (validation scored at steps 0, 4, 16, 32 and 64)")
    ax.set_ylabel("Validation BLER change from step 0 (pp)")
    ax.grid(axis="y", alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False, loc="lower left", fontsize=9)
    fig.savefig(source.parent / "figures" / "soft_demapper_training_validation.png", dpi=220, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    main()
