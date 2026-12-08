"""Summarize paired hard-decision BLER and end-to-end packet loss by direction."""
import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
from statistics import mean, stdev

from scipy.stats import t


def summarize(records):
    groups = defaultdict(dict)
    for row in records:
        group = groups[row["direction"], row["modulation"]]
        key = int(row["run"]), float(row["gain_db"]), int(row["bits"])
        if key in group:
            raise ValueError(f"Duplicate phase {key}")
        group[key] = row

    for (direction, modulation), group in groups.items():
        paired = defaultdict(list)
        udp = defaultdict(list)
        for (run, gain, bits), off in group.items():
            if bits != 0:
                continue
            both = group[run, gain, 5]
            if off["seed"] != both["seed"]:
                raise ValueError(f"Payload seed mismatch for {direction}, {modulation}, {run}, {gain}")
            for mode, arm in [(0, off), (5, both)]:
                udp[run, mode].append(100 * (1 - int(arm["udp_received"]) / int(arm["udp_offered"])))
            if off["bler"] and both["bler"]:
                paired[run].append((100 * float(off["bler"]), 100 * float(both["bler"])))

        runs = sorted(paired)
        off_means = [mean(x[0] for x in paired[run]) for run in runs]
        both_means = [mean(x[1] for x in paired[run]) for run in runs]
        changes = [b - a for a, b in zip(off_means, both_means)]
        delta = mean(changes) if runs else None
        sd = stdev(changes) if len(runs) > 1 else None
        half = t.ppf(.975, len(runs) - 1) * sd / math.sqrt(len(runs)) if sd is not None else None
        yield dict(
            direction=direction, modulation=modulation, runs=len(runs),
            paired_gains=sum(len(x) for x in paired.values()),
            off_bler_pct=mean(off_means) if runs else None,
            off_sd_pp=stdev(off_means) if len(runs) > 1 else None,
            both_bler_pct=mean(both_means) if runs else None,
            both_sd_pp=stdev(both_means) if len(runs) > 1 else None,
            delta_pp=delta, delta_sd_pp=sd,
            low95_pp=delta-half if half is not None else None,
            high95_pp=delta+half if half is not None else None,
            off_udp_loss_pct=mean(mean(v) for (_, mode), v in udp.items() if mode == 0),
            both_udp_loss_pct=mean(mean(v) for (_, mode), v in udp.items() if mode == 5),
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="Directory containing phases.csv")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with (args.directory / "phases.csv").open() as f:
        rows = list(summarize(csv.DictReader(f)))
    mods = ("QPSK", "16-QAM", "64-QAM")
    rows.sort(key=lambda row: (row["direction"], mods.index(row["modulation"])))
    with args.output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
