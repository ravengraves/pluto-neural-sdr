#!/usr/bin/env python3
"""Bar chart of on-air BLER by receiver mode at the nine fixed transmit gains.

Bars are mean BLER over every two-second run at that gain in docs/results.csv: the 31 fixed-gain
repetitions plus the 20 or 21 repetitions that the pilot-SNR sweeps made at the same gain (n = 52 for
QPSK, 51 for 16-QAM and 64-QAM). Red whiskers are plus and minus one bootstrap standard error of the
mean (10,000 resamples, fixed seed); one standard error is about a 68% interval, not a 95% one. Pass
--ci95 for the 95% percentile interval and --fixed-only for the 31 fixed-gain repetitions alone.
The fixed-gain part is checked against the fixed_31 rows of bler_confidence.csv.
--write-confidence replaces the merged_51_52 rows of bler_confidence.csv (paired Student t intervals).
Usage: plot_bler_fixed_gain.py  ->  bler_fixed_gain_replication.svg / .pdf
"""
import csv, sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
MODES = [("both_off", "Both off", "#cccccc"), ("decoder_only", "Soft demapper only", "#559ac1"),
         ("plane_only", "Plane only", "#efb869"), ("both_on", "Both on", "#297966")]
MODS = ["QPSK", "16-QAM", "64-QAM"]
POWERS = [("low", "Low TX power"), ("medium", "Medium TX power"), ("high", "High TX power")]
CI_COLOR, RESAMPLES, SEED = "#d62728", 10000, 20261207


def load_runs(by, campaigns):
    """Per-run BLER (%) at the nine fixed gains, keyed by (modulation, power, mode), in repetition order."""
    power = {(m, float(r["gain"])): p for (m, p), r in by.items()}
    runs = {}
    for campaign in campaigns:
        for r in csv.DictReader(open(HERE.parents[1] / "results.csv")):
            key = (r["modulation"], float(r["tx_gain_db"]))
            if r["campaign"] != campaign or key not in power:
                continue
            vals = [float(r[f"run{i}_bler_pct"]) for i in range(1, 11) if r.get(f"run{i}_bler_pct")]
            assert len(vals) == int(r["runs"]), r
            runs.setdefault((r["modulation"], power[key], r["receiver_mode"]), []).extend(vals)
    return {k: np.array(v) for k, v in runs.items()}


def write_confidence(by, runs):
    """Replace the merged_51_52 rows of bler_confidence.csv with means, sample SDs and paired t intervals."""
    from scipy import stats
    path = HERE / "bler_confidence.csv"
    rows = list(csv.DictReader(open(path))); fields = list(rows[0])
    rows = [r for r in rows if r["subset"] != "merged_51_52"]
    for (m, p), src in by.items():
        d = runs[(m, p, "both_on")] - runs[(m, p, "both_off")]; n = len(d)
        half = stats.t.ppf(0.975, n - 1) * d.std(ddof=1) / np.sqrt(n)
        row = dict(subset="merged_51_52", modulation=m, power=p, gain=src["gain"], n=n,
                   on_minus_off_pp=round(d.mean(), 4), paired_ci95_low=round(d.mean() - half, 4),
                   paired_ci95_high=round(d.mean() + half, 4))
        for key, _, _ in MODES:
            row[key + "_mean"] = round(runs[(m, p, key)].mean(), 4); row[key + "_sd"] = round(runs[(m, p, key)].std(ddof=1), 4)
        rows.append(row)
    with open(path, "w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=fields, lineterminator="\n"); w.writeheader(); w.writerows(rows)


CI95 = "--ci95" in sys.argv


def boot_ci(x, rng):
    """Mean +/- one bootstrap standard error, or the 95% percentile interval with --ci95."""
    means = x[rng.integers(0, len(x), size=(RESAMPLES, len(x)))].mean(axis=1)
    if CI95:
        return np.percentile(means, [2.5, 97.5])
    se = means.std(ddof=1)
    return max(x.mean() - se, 0.0), x.mean() + se


def main():
    rows = [r for r in csv.DictReader(open(HERE / "bler_confidence.csv")) if r["subset"] == "fixed_31"]
    by = {(r["modulation"], r["power"]): r for r in rows}
    fixed = load_runs(by, ["fixed_gain"])
    runs = fixed if "--fixed-only" in sys.argv else load_runs(by, ["fixed_gain", "pilot_snr"])
    assert len(rows) == 9 and len(runs) == 36, (len(rows), len(runs))
    for (m, pkey, key), v in fixed.items():                          # same data as the published table
        assert abs(v.mean() - float(by[(m, pkey)][key + "_mean"])) < 1e-3, (m, pkey, key, v.mean())
    for m in MODS:                                                   # modes are paired by repetition
        assert len({len(runs[(m, p, k)]) for p, _ in POWERS for k, _, _ in MODES}) == 1, m
    ns = sorted({len(v) for v in runs.values()})
    n = str(ns[0]) if len(ns) == 1 else f"{ns[0]}\u2013{ns[-1]}"
    if "--write-confidence" in sys.argv:
        write_confidence(by, runs)
    rng = np.random.default_rng(SEED)
    fig, axes = plt.subplots(1, 3, figsize=(7.16, 2.9))
    fig.subplots_adjust(left=0.07, right=0.995, bottom=0.2, top=0.8, wspace=0.22)
    width = 0.2
    for ax, (pkey, ptitle) in zip(axes, POWERS):
        for j, (key, label, color) in enumerate(MODES):
            means = [runs[(m, pkey, key)].mean() for m in MODS]
            cis = [boot_ci(runs[(m, pkey, key)], rng) for m in MODS]
            xs = [i + (j - 1.5) * width for i in range(3)]
            err = [[mean - lo for mean, (lo, hi) in zip(means, cis)], [hi - mean for mean, (lo, hi) in zip(means, cis)]]
            ax.bar(xs, means, width * 0.92, color=color, edgecolor="#333333", linewidth=0.5, label=label,
                   yerr=err, error_kw={"elinewidth": 0.9, "capsize": 1.8, "capthick": 0.9, "ecolor": CI_COLOR})
            for m, mean, (lo, hi) in zip(MODS, means, cis):
                print(f"{pkey:6s} {m:6s} n={len(runs[(m, pkey, key)])} {key:12s} mean {mean:6.2f}  {'95% CI' if CI95 else '+/-1 SE'} [{lo:6.2f}, {hi:6.2f}]")
        gains = [by[(m, pkey)]["gain"] for m in MODS]
        ax.set_xticks(range(3)); ax.set_xticklabels([f"{m}\n{g} dB" for m, g in zip(MODS, gains)], fontsize=7)
        ax.set_xlabel(ptitle, fontsize=8); ax.set_ylim(bottom=0)
        ax.tick_params(axis="y", labelsize=7); ax.grid(axis="y", alpha=0.3, linewidth=0.5); ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
    axes[0].set_ylabel("BLER (%)", fontsize=8)
    h, l = axes[0].get_legend_handles_labels()
    fig.legend(h, l, loc="upper center", bbox_to_anchor=(0.5, 1.0), ncol=4, frameon=False, fontsize=8, title=f"Mean of n = {n} runs per bar; red whiskers: " + ("95% bootstrap confidence interval of the mean" if CI95 else "\u00b11 bootstrap standard error of the mean"),
               title_fontsize=7.5)
    for ext in ("svg", "pdf"):
        fig.savefig(HERE / f"bler_fixed_gain_replication.{ext}", facecolor="white")
    print("n =", n)


if __name__ == "__main__":
    main()
