#!/usr/bin/env python3
"""Paired on-air BLER-versus-pilot-SNR statistics for the two-radio waterfall campaign.

Reads the campaign directory (read only), copies a compact snapshot (phases.csv restricted to complete
off/on pairs, plan.json, gain_grid.json, COMPLETE.json when present, and a provenance manifest) into this
directory, and computes everything from that snapshot, so the paper numbers can be regenerated from the
repository alone (--snapshot-only). Works on a partial campaign and can be re-run unchanged at completion.

Outputs
  docs/rich_runtime/waterfall/      phases.csv, plan.json, gain_grid.json, manifest.json, summary.json,
                                    bins.csv, pairs_summary.csv, bler_pilot_snr.png
  reports/conference/figures/       bler_pilot_snr.pdf
  reports/conference/generated/     waterfall_stats.tex (one \\newcommand per reported number, plus the
                                    \\ifwfcomplete flag), waterfall_pair_rows.tex and waterfall_crossing_rows.tex
                                    (table bodies as the macros \\WfPairRows and \\WfCrossingRows)

Design (plan.json): 31 rounds x 3 modulations x 2 directions x 12 transmit gains = 2,232 matched pairs.
Each pair is one two-second window with the conventional receiver ("off") and one with the pilot-history
stage and neural soft demapper ("on"), same payload seed, counterbalanced order. Rounds are the independent
unit: every resampling below draws whole rounds with replacement.

Window exclusion rules (applied in this order; every count is reported):
  mode    readback of the history/neural enables disagrees with the requested setting
  fault   receive overrun, transmit underrun or engine FIFO overflow during the window
  reset   a block-counter reset or discontinuity during the window (counter_resets > 0)
  noblk   no block decoded (observed_blocks == 0): BLER is missing, not zero
  nosnr   no valid pilot-SNR sample in the window
A pair enters the BLER statistics only if both of its windows pass all five rules. UDP delivery uses every
window that passes the mode and fault rules (a window without decoded blocks is a valid zero delivery).

Statistics
  * Pooled BLER (sum bad / sum observed) per 0.5 dB bin of the pair-mean pilot SNR, per receiver setting;
    both windows of a pair fall in the same bin, so each bin compares the same pairs. Standard error from
    10,000 bootstrap resamples of whole rounds within the bin (seed 20261207). Bins with fewer than three
    windows are omitted; a bin with no errors is drawn as an open triangle at 1/(observed blocks).
  * SNR at 10% BLER per setting: pool-adjacent-violators makes the binned curve non-increasing in SNR,
    then log10(BLER) is interpolated linearly between bin-mean SNRs. The difference (off - on, positive
    when the neural setting needs less pilot SNR) gets a 95% percentile interval from 10,000 round
    resamples.
  * Within-pair difference per modulation and direction: in each round, the pooled BLER of the "on" windows
    minus the pooled BLER of the "off" windows of the same pairs (block-weighted, so windows with few decoded
    blocks do not dominate); mean over rounds with a 95% t interval over rounds (rounds independent);
    Wilcoxon signed-rank test on the per-round differences (two-sided, Holm-adjusted over the six cells);
    exact sign test on the individual pairs (descriptive: pairs within a round are not independent). The
    unweighted mean of per-window BLER differences is kept in summary.json for reference. The ratio of
    pooled BLERs (on/off) gets a 95% percentile interval from whole-round resamples.
  * Pilot-SNR check: the same paired analysis applied to SNR_on - SNR_off.
  * UDP delivery (received / offered datagrams) per setting, reported separately from block errors.
"""
import argparse
import csv
import hashlib
import json
import math
import shutil
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy import stats

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
PAPER = ROOT / "reports" / "conference"
DEFAULT_CAMPAIGN = Path("/home/dev/data/pluto_compact_tdma_waterfall_20261209")
MODS = ("QPSK", "16-QAM", "64-QAM")
DIRS = ("NR to UE", "UE to NR")
MOD_TAG = {"QPSK": "Qpsk", "16-QAM": "Sixteen", "64-QAM": "SixtyFour"}
DIR_TAG = {"NR to UE": "Down", "UE to NR": "Up"}
DIR_LABEL = {"NR to UE": "Downlink", "UE to NR": "Uplink"}
SETTINGS = (("off", "Conventional receiver", "#555555", "o"),
            ("on", "Pilot-history neural soft demapper", "#267555", "D"))
CI_COLOR, RESAMPLES, SEED, BIN_DB, MIN_WINDOWS = "#d62728", 10000, 20261207, 0.5, 3
TARGETS = (0.10, 0.01)   # BLER targets for the SNR crossing; 10% is the primary one
INT_FIELDS = ("run", "gain_index", "seed", "observed_blocks", "bad_blocks", "udp_offered", "udp_received",
              "snr_samples", "counter_resets", "rx_overruns", "tx_underruns", "engine_overflow",
              "reference_ok", "neural_active", "history_active")
RULES = ("mode", "fault", "reset", "noblk", "nosnr")


# ----------------------------------------------------------------------------------------------- snapshot
def read_complete_pairs(path):
    """Rows of phases.csv that form complete off/on pairs; a partially written last line is ignored."""
    text = path.read_text()
    if text and not text.endswith("\n"):
        text = text[:text.rfind("\n") + 1]
    lines = text.splitlines(keepends=True)
    header, body = lines[0], lines[1:]
    rows = list(csv.DictReader([header] + body))
    by_key = defaultdict(list)
    for line, r in zip(body, rows):
        by_key[(r["run"], r["modulation"], r["direction"], r["gain_index"])].append((line, r))
    keep = []
    for k, v in by_key.items():
        if len(v) == 2 and {r["mode"] for _, r in v} == {"off", "on"} and v[0][1]["seed"] == v[1][1]["seed"]:
            keep += [line for line, _ in v]
    return header, keep


def snapshot(campaign, out):
    src = campaign / "waterfall"
    header, lines = read_complete_pairs(src / "phases.csv")
    tmp = out / "phases.csv.tmp"
    tmp.write_text(header + "".join(lines))
    tmp.replace(out / "phases.csv")
    for name in ("plan.json", "gain_grid.json"):
        shutil.copyfile(src / name, out / name)
    complete = src / "COMPLETE.json"
    if complete.is_file():
        shutil.copyfile(complete, out / "COMPLETE.json")
    elif (out / "COMPLETE.json").exists():
        (out / "COMPLETE.json").unlink()
    journal = src / "pairs.jsonl"
    data = journal.read_bytes() if journal.is_file() else b""
    data = data[:data.rfind(b"\n") + 1]
    manifest = dict(campaign=str(campaign), journal_complete_lines=data.count(b"\n"),
                    journal_sha256_of_complete_lines=hashlib.sha256(data).hexdigest(),
                    snapshot_pairs=len(lines) // 2,
                    phases_sha256=hashlib.sha256((out / "phases.csv").read_bytes()).hexdigest())
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
    return manifest


# ----------------------------------------------------------------------------------------------- loading
def load(out):
    rows = []
    for r in csv.DictReader(open(out / "phases.csv")):
        for k in INT_FIELDS:
            r[k] = int(r[k])
        r["tx_gain_db"] = float(r["tx_gain_db"])
        r["snr"] = float(r["mean_snr_db"]) if r["mean_snr_db"] not in ("", "None") else None
        want = 1 if r["mode"] == "on" else 0
        if r["neural_active"] != want or r["history_active"] != want:
            r["excl"] = "mode"
        elif r["rx_overruns"] or r["tx_underruns"] or r["engine_overflow"]:
            r["excl"] = "fault"
        elif r["counter_resets"]:
            r["excl"] = "reset"
        elif r["observed_blocks"] == 0:
            r["excl"] = "noblk"
        elif r["snr"] is None:
            r["excl"] = "nosnr"
        else:
            r["excl"] = None
        rows.append(r)
    pairs = defaultdict(dict)
    for r in rows:
        pairs[(r["run"], r["modulation"], r["direction"], r["gain_index"])][r["mode"]] = r
    return rows, dict(pairs)


# ----------------------------------------------------------------------------------------------- helpers
def pava_nonincreasing(y, w):
    """Weighted pool-adjacent-violators: the closest non-increasing sequence."""
    blocks = []
    for yi, wi in zip(y, w):
        blocks.append([yi * wi, wi, 1])
        while len(blocks) > 1 and blocks[-2][0] / blocks[-2][1] < blocks[-1][0] / blocks[-1][1]:
            s, ww, n = blocks.pop()
            blocks[-1][0] += s; blocks[-1][1] += ww; blocks[-1][2] += n
    out = []
    for s, ww, n in blocks:
        out += [s / ww] * n
    return np.array(out)


def crossing(x, bad, obs, target):
    """Pilot SNR where the binned, monotonised BLER curve crosses target (log-linear interpolation)."""
    ok = obs > 0
    x, bad, obs = x[ok], bad[ok], obs[ok]
    if len(x) < 2:
        return math.nan
    order = np.argsort(x)
    x, bad, obs = x[order], bad[order], obs[order]
    p = pava_nonincreasing(bad / obs, obs)
    p = np.maximum(p, 0.5 / obs)
    ly, lt = np.log10(p), math.log10(target)
    for i in range(len(x) - 1):
        if ly[i] >= lt > ly[i + 1]:
            return float(x[i] + (lt - ly[i]) * (x[i + 1] - x[i]) / (ly[i + 1] - ly[i]))
    return math.nan


def t_interval(v):
    v = np.asarray(v, float)
    m = v.mean()
    if len(v) < 2:
        return m, math.nan, math.nan
    h = stats.t.ppf(0.975, len(v) - 1) * v.std(ddof=1) / math.sqrt(len(v))
    return m, m - h, m + h


def holm(p):
    p = np.asarray(p, float)
    order = np.argsort(p)
    adj = np.empty_like(p)
    running = 0.0
    for rank, i in enumerate(order):
        running = max(running, min(1.0, (len(p) - rank) * p[i]))
        adj[i] = running
    return adj


def wilcoxon_p(v):
    v = np.asarray(v, float)
    if len(v) < 2 or np.all(v == 0):
        return math.nan
    return float(stats.wilcoxon(v, zero_method="wilcox", alternative="two-sided").pvalue)


# ----------------------------------------------------------------------------------------------- analysis
def censored(x, bad, obs, target):
    """'below' if the monotonised curve stays under target over the measured range, 'above' if it stays over."""
    ok = obs > 0
    if ok.sum() == 0:
        return None
    order = np.argsort(x[ok])
    p = pava_nonincreasing((bad[ok] / obs[ok])[order], obs[ok][order])
    if np.all(p < target):
        return "below"
    if np.all(p >= target):
        return "above"
    return None


def bin_group(sel, mod, d, runs, rix, rng):
    snr = np.array([(p["off"]["snr"] + p["on"]["snr"]) / 2 for p in sel])
    b = np.floor(snr / BIN_DB).astype(int)
    uniq = sorted(set(b))
    nb, nr = len(uniq), len(runs)
    bpos = {v: i for i, v in enumerate(uniq)}
    agg = {s: dict(bad=np.zeros((nr, nb)), obs=np.zeros((nr, nb)), n=np.zeros((nr, nb)), x=np.zeros((nr, nb)))
           for s, *_ in SETTINGS}
    for p, x, bi in zip(sel, snr, b):
        ri, bj = rix[p["off"]["run"]], bpos[bi]
        for s, *_ in SETTINGS:
            a = agg[s]
            a["bad"][ri, bj] += p[s]["bad_blocks"]; a["obs"][ri, bj] += p[s]["observed_blocks"]
            a["n"][ri, bj] += 1; a["x"][ri, bj] += x
    weights = rng.multinomial(nr, [1 / nr] * nr, size=RESAMPLES).astype(float)   # whole-round resamples
    keep = agg["off"]["n"].sum(0) >= MIN_WINDOWS
    rows, out = [], dict(pairs=len(sel))
    boot = {}
    for s, *_ in SETTINGS:
        a = agg[s]
        bad, obs, n, xs = (a[k].sum(0) for k in ("bad", "obs", "n", "x"))
        xm = xs / np.maximum(n, 1)
        for j in range(nb):                       # standard error: resample the rounds present in the bin
            if not keep[j]:
                continue
            present = np.nonzero(a["n"][:, j])[0]
            pick = rng.integers(0, len(present), size=(RESAMPLES, len(present)))
            bb = a["bad"][present, j][pick].sum(1); oo = a["obs"][present, j][pick].sum(1)
            se = float(np.std(bb / oo, ddof=1)) if len(present) > 1 else math.nan
            rows.append(dict(modulation=mod, direction=d or "both", setting=s, bin_lo_db=uniq[j] * BIN_DB,
                             mean_snr_db=float(xm[j]), windows=int(n[j]), rounds=int(len(present)),
                             bad_blocks=int(bad[j]), observed_blocks=int(obs[j]), bler=float(bad[j] / obs[j]),
                             bootstrap_se=se))
        out[f"snr_min_{s}"] = float(xm[keep].min()); out[f"snr_max_{s}"] = float(xm[keep].max())
        wb, wo, wn, wx = (weights @ a[k] for k in ("bad", "obs", "n", "x"))
        for t in TARGETS:
            out[f"snr_{s}_{t:g}"] = crossing(xm[keep], bad[keep], obs[keep], t)
            out[f"censor_{s}_{t:g}"] = censored(xm[keep], bad[keep], obs[keep], t)
            bx = np.full(RESAMPLES, math.nan)
            for i in range(RESAMPLES):
                k2 = keep & (wn[i] > 0)
                bx[i] = crossing(wx[i, k2] / wn[i, k2], wb[i, k2], wo[i, k2], t)
            boot[(s, t)] = bx
    for t in TARGETS:
        delta = boot[("off", t)] - boot[("on", t)]
        fin = np.isfinite(delta)
        out[f"delta_{t:g}"] = out[f"snr_off_{t:g}"] - out[f"snr_on_{t:g}"]
        out[f"delta_ci95_{t:g}"] = tuple(np.percentile(delta[fin], [2.5, 97.5])) if fin.mean() >= 0.95 else (math.nan, math.nan)
        out[f"boot_defined_{t:g}"] = float(fin.mean())
    return rows, out


def analyse(rows, pairs, split_direction):
    rng = np.random.default_rng(SEED)
    runs = sorted({k[0] for k in pairs})
    rix = {r: i for i, r in enumerate(runs)}
    res = dict(rounds_present=len(runs))
    # exclusions
    excl = {rule: sum(r["excl"] == rule for r in rows) for rule in RULES}
    excl["by_setting"] = {m: {rule: sum(r["excl"] == rule and r["mode"] == m for r in rows) for rule in RULES}
                          for m in ("off", "on")}
    excl["reference_lost_windows"] = sum(r["reference_ok"] == 0 for r in rows)
    valid_pairs = {k: p for k, p in pairs.items() if p["off"]["excl"] is None and p["on"]["excl"] is None}
    res.update(windows=len(rows), pairs=len(pairs), valid_pairs=len(valid_pairs), exclusions=excl)
    # binned BLER against pair-mean pilot SNR, pooled over directions and per direction
    bins_out, cross = [], {}
    groups = [(m, None) for m in MODS] + [(m, d) for m in MODS for d in DIRS]
    for mod, d in groups:
        sel = [p for k, p in valid_pairs.items() if k[1] == mod and (d is None or k[2] == d)]
        if sel:
            b_rows, c = bin_group(sel, mod, d, runs, rix, rng)
            bins_out += b_rows
            cross[(mod, d)] = c
    res["bins"], res["crossing"] = bins_out, cross

    # paired within-pair differences per modulation and direction
    cells, pvals = [], []
    for mod in MODS:
        for d in DIRS:
            sel = {k: p for k, p in valid_pairs.items() if k[1] == mod and k[2] == d}
            if not sel:
                continue
            diff = np.array([p["on"]["bad_blocks"] / p["on"]["observed_blocks"]
                             - p["off"]["bad_blocks"] / p["off"]["observed_blocks"] for p in sel.values()])
            dsnr = np.array([p["on"]["snr"] - p["off"]["snr"] for p in sel.values()])
            rounds = np.array([k[0] for k in sel])
            per_round_pair_mean = np.array([diff[rounds == r].mean() for r in sorted(set(rounds))])
            # primary: block-weighted (pooled) BLER difference within each round, over the same pairs
            vals = list(sel.values())
            bo = np.array([p["off"]["bad_blocks"] for p in vals]); oo = np.array([p["off"]["observed_blocks"] for p in vals])
            bn = np.array([p["on"]["bad_blocks"] for p in vals]); on_ = np.array([p["on"]["observed_blocks"] for p in vals])
            per_round = np.array([bn[rounds == r].sum() / on_[rounds == r].sum() - bo[rounds == r].sum() / oo[rounds == r].sum()
                                  for r in sorted(set(rounds))])
            per_round_snr = np.array([dsnr[rounds == r].mean() for r in sorted(set(rounds))])
            m, lo, hi = t_interval(per_round)
            ms, los, his = t_interval(per_round_snr)
            nonzero = diff[diff != 0]
            better = int((nonzero < 0).sum()); worse = int((nonzero > 0).sum())
            sign_p = float(stats.binomtest(better, better + worse, 0.5).pvalue) if better + worse else math.nan
            boff = sum(p["off"]["bad_blocks"] for p in sel.values()); ooff = sum(p["off"]["observed_blocks"] for p in sel.values())
            bon = sum(p["on"]["bad_blocks"] for p in sel.values()); oon = sum(p["on"]["observed_blocks"] for p in sel.values())
            # pooled-BLER ratio on/off with a whole-round bootstrap interval
            rr = sorted(set(rounds)); ri = {r: i for i, r in enumerate(rr)}
            per = np.zeros((len(rr), 4))
            for k, p in sel.items():
                per[ri[k[0]]] += (p["off"]["bad_blocks"], p["off"]["observed_blocks"], p["on"]["bad_blocks"], p["on"]["observed_blocks"])
            w = rng.multinomial(len(rr), [1 / len(rr)] * len(rr), size=RESAMPLES) @ per
            with np.errstate(divide="ignore", invalid="ignore"):
                ratio_b = (w[:, 2] / w[:, 3]) / (w[:, 0] / w[:, 1])
            ratio_b = ratio_b[np.isfinite(ratio_b)]
            cells.append(dict(modulation=mod, direction=d, pairs=len(sel), rounds=len(per_round),
                              bad_off=boff, obs_off=ooff, bad_on=bon, obs_on=oon,
                              bler_off=boff / ooff, bler_on=bon / oon,
                              ratio=(bon / oon) / (boff / ooff) if boff else math.nan,
                              ratio_ci95=tuple(np.percentile(ratio_b, [2.5, 97.5])) if len(ratio_b) > 100 else (math.nan, math.nan),
                              mean_window_diff=float(diff.mean()), round_mean_window_diff=float(per_round_pair_mean.mean()),
                              round_mean_diff=m, diff_ci95=(lo, hi),
                              wilcoxon_p=wilcoxon_p(per_round), pairs_on_better=better, pairs_on_worse=worse,
                              pairs_tied=int((diff == 0).sum()), sign_p=sign_p,
                              snr_diff_mean=ms, snr_diff_ci95=(los, his), snr_diff_wilcoxon_p=wilcoxon_p(per_round_snr)))
            pvals.append(cells[-1]["wilcoxon_p"])
    for c, a in zip(cells, holm([p if np.isfinite(p) else 1.0 for p in pvals])):
        c["wilcoxon_p_holm"] = float(a)
    res["cells"] = cells

    # UDP delivery, separately from block errors
    udp = []
    for mod in MODS:
        for d in DIRS:
            for s, *_ in SETTINGS:
                w = [r for r in rows if r["modulation"] == mod and r["direction"] == d and r["mode"] == s
                     and r["excl"] not in ("mode", "fault")]
                if w:
                    off_ = sum(r["udp_offered"] for r in w); rec = sum(r["udp_received"] for r in w)
                    udp.append(dict(modulation=mod, direction=d, setting=s, windows=len(w), offered=off_,
                                    received=rec, delivery=rec / off_))
    res["udp"] = udp
    # paired UDP difference per modulation (both directions)
    udp_pairs = []
    for mod in MODS:
        for d in DIRS:
            sel = {k: p for k, p in pairs.items() if k[1] == mod and k[2] == d
                   and p["off"]["excl"] not in ("mode", "fault") and p["on"]["excl"] not in ("mode", "fault")}
            if not sel:
                continue
            diff = np.array([(p["on"]["udp_received"] - p["off"]["udp_received"]) / p["off"]["udp_offered"] for p in sel.values()])
            rounds = np.array([k[0] for k in sel])
            per_round = np.array([diff[rounds == r].mean() for r in sorted(set(rounds))])
            m, lo, hi = t_interval(per_round)
            udp_pairs.append(dict(modulation=mod, direction=d, pairs=len(sel), mean_diff=m, ci95=(lo, hi),
                                  wilcoxon_p=wilcoxon_p(per_round)))
    res["udp_pairs"] = udp_pairs
    return res


# ----------------------------------------------------------------------------------------------- figure
def figure(res, split_direction, pdf, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    plt.rcParams.update({"pdf.fonttype": 42, "font.size": 8})
    groups = [(m, None) for m in MODS] if not split_direction else [(m, d) for d in DIRS for m in MODS]
    figbins = [b for b in res["bins"] if (b["direction"] != "both") == split_direction]
    nrow = 2 if split_direction else 1
    fig, axes = plt.subplots(nrow, 3, figsize=(7.16, 2.75 * nrow), sharey=True, squeeze=False)
    fig.subplots_adjust(left=0.085, right=0.995, bottom=0.17 / nrow, top=1 - 0.13 / nrow, wspace=0.08, hspace=0.45)
    floor = min([1 / b["observed_blocks"] for b in figbins] + [1e-5])
    for ax, (mod, d) in zip(axes.ravel(), groups):
        for s, label, color, marker in SETTINGS:
            bins = sorted((b for b in figbins if b["modulation"] == mod and b["direction"] == (d or "both")
                           and b["setting"] == s), key=lambda b: b["mean_snr_db"])
            xs, ys, prev = [], [], None
            for b in bins:
                idx = round(b["bin_lo_db"] / BIN_DB)
                if prev is not None and idx != prev + 1:
                    xs.append(np.nan); ys.append(np.nan)
                prev = idx
                x = b["mean_snr_db"]
                if b["bad_blocks"] == 0:
                    ax.plot(x, 1 / b["observed_blocks"], marker="v", ms=3.5, mec=color, mfc="white", mew=0.7,
                            ls="none", zorder=3)
                    xs.append(np.nan); ys.append(np.nan)
                    continue
                p, se = b["bler"], b["bootstrap_se"]
                if np.isfinite(se):
                    ax.plot([x, x], [max(p - se, 0.5 / b["observed_blocks"]), p + se], color=CI_COLOR, lw=0.6,
                            alpha=0.75, zorder=1)
                xs.append(x); ys.append(p)
            ax.plot(xs, ys, color=color, marker=marker, ms=3, lw=0.95, mec="#222222", mew=0.3, zorder=2)
        ax.set_yscale("log"); ax.set_ylim(floor / 2, 1.6)
        lab = f"{mod}: pilot SNR (dB)" if d is None else f"{mod}, {DIR_LABEL[d].lower()}: pilot SNR (dB)"
        ax.set_xlabel(lab, fontsize=8)
        ax.tick_params(labelsize=7); ax.grid(axis="y", which="major", lw=0.45, color="0.85"); ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
    for row in axes:
        row[0].set_ylabel("Block error rate", fontsize=8)
    handles = [Line2D([], [], color=c, marker=m, ms=4, lw=1, mec="#222222", mew=0.3, label=l) for _, l, c, m in SETTINGS]
    handles += [Line2D([], [], color=CI_COLOR, lw=0.8, label="±1 bootstrap s.e."),
                Line2D([], [], color="#555555", marker="v", ms=4, mfc="white", ls="none", label="No block error")]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, 1.0), ncol=4, frameon=False, fontsize=7.5)
    fig.savefig(pdf, facecolor="white")
    fig.savefig(png, dpi=200, facecolor="white")
    plt.close(fig)


# ----------------------------------------------------------------------------------------------- LaTeX
def fmt(v, nd=2, signed=False):
    if v is None or not np.isfinite(v):
        return "n/a"
    s = f"{abs(v):,.{nd}f}"
    if v < 0 and float(s.replace(",", "")) != 0:
        return "\\ensuremath{-}" + s
    return ("+" + s) if signed and float(s.replace(",", "")) != 0 else s


def fmt_p(p):
    if p is None or not np.isfinite(p):
        return "n/a"
    if p < 0.001:
        return "\\ensuremath{<}0.001"
    return f"{p:.3f}"


def cross_text(c, t):
    """Formatted (off, on, difference, CI) for one crossing; a curve that never crosses is shown as a bound."""
    k = f"{t:g}"
    txt = {}
    for st in ("off", "on"):
        v = c[f"snr_{st}_{k}"]
        if np.isfinite(v):
            txt[st] = fmt(v, 2)
        elif c[f"censor_{st}_{k}"] == "below":
            txt[st] = "\\ensuremath{<}" + fmt(c[f"snr_min_{st}"], 2)
        elif c[f"censor_{st}_{k}"] == "above":
            txt[st] = "\\ensuremath{>}" + fmt(c[f"snr_max_{st}"], 2)
        else:
            txt[st] = "n/a"
    d = c[f"delta_{k}"]
    if np.isfinite(d):
        dl = fmt(d, 2, True)
        lo, hi = (fmt(x, 2, True) for x in c[f"delta_ci95_{k}"])
    elif np.isfinite(c[f"snr_off_{k}"]) and c[f"censor_on_{k}"] == "below":
        dl, lo, hi = "\\ensuremath{>}" + fmt(c[f"snr_off_{k}"] - c["snr_min_on"], 2), "n/a", "n/a"
    else:
        dl, lo, hi = "n/a", "n/a", "n/a"
    return txt["off"], txt["on"], dl, (lo, hi)


def write_tex(res, complete, plan, out_tex, pair_rows, cross_rows, split_direction):
    total = plan["runs"] * plan["levels"] * len(MODS) * len(DIRS)
    m = {}
    m["WfPairsDone"] = f"{res['pairs']:,}"
    m["WfPairsTotal"] = f"{total:,}"
    m["WfWindowsDone"] = f"{res['windows']:,}"
    m["WfRoundsPresent"] = str(res["rounds_present"])
    m["WfRounds"] = str(plan["runs"]); m["WfLevels"] = str(plan["levels"])
    m["WfWindowSeconds"] = f"{plan['seconds']:g}"; m["WfSettleSeconds"] = f"{plan['settle']:g}"
    m["WfReferenceGain"] = fmt(plan["reference_gain"], 0)
    m["WfValidPairs"] = f"{res['valid_pairs']:,}"
    m["WfStatus"] = "complete" if complete else "interim"
    e = res["exclusions"]
    for rule, name in zip(RULES, ("Mode", "Fault", "Reset", "NoBlock", "NoSnr")):
        m["WfExcl" + name] = f"{e[rule]:,}"
    m["WfExclTotal"] = f"{sum(e[r] for r in RULES):,}"
    m["WfReferenceLost"] = str(e["reference_lost_windows"])
    m["WfPairsDropped"] = f"{res['pairs'] - res['valid_pairs']:,}"
    m["WfBinDb"] = f"{BIN_DB:g}"; m["WfMinWindows"] = str(MIN_WINDOWS); m["WfResamples"] = f"{RESAMPLES:,}"
    m["WfSeed"] = str(SEED)
    for (mod, d), c in res["crossing"].items():
        tag = MOD_TAG[mod] + (DIR_TAG[d] if d else "")
        m[f"Wf{tag}CrossPairs"] = str(c["pairs"])
        for t, tn in zip(TARGETS, ("Ten", "One")):
            off, on, dl, (lo, hi) = cross_text(c, t)
            m[f"Wf{tag}SnrOff{tn}"], m[f"Wf{tag}SnrOn{tn}"] = off, on
            m[f"Wf{tag}SnrGain{tn}"], m[f"Wf{tag}SnrGain{tn}Lo"], m[f"Wf{tag}SnrGain{tn}Hi"] = dl, lo, hi
    for c in res["cells"]:
        tag = MOD_TAG[c["modulation"]] + DIR_TAG[c["direction"]]
        m[f"Wf{tag}Pairs"] = str(c["pairs"])
        m[f"Wf{tag}BlerOff"] = fmt(100 * c["bler_off"], 2)
        m[f"Wf{tag}BlerOn"] = fmt(100 * c["bler_on"], 2)
        m[f"Wf{tag}Diff"] = fmt(100 * c["round_mean_diff"], 2, signed=True)
        m[f"Wf{tag}DiffLo"] = fmt(100 * c["diff_ci95"][0], 2, signed=True)
        m[f"Wf{tag}DiffHi"] = fmt(100 * c["diff_ci95"][1], 2, signed=True)
        m[f"Wf{tag}P"] = fmt_p(c["wilcoxon_p_holm"])
        m[f"Wf{tag}Better"] = str(c["pairs_on_better"]); m[f"Wf{tag}Worse"] = str(c["pairs_on_worse"])
        m[f"Wf{tag}Tied"] = str(c["pairs_tied"])
    snr = [c for c in res["cells"]]
    worst = max(snr, key=lambda c: abs(c["snr_diff_mean"]))
    m["WfSnrDiffMaxAbs"] = fmt(abs(worst["snr_diff_mean"]), 2)
    m["WfSnrDiffCellCount"] = str(len(snr))
    m["WfSnrDiffMinP"] = fmt_p(min(c["snr_diff_wilcoxon_p"] for c in snr))
    m["WfSnrDiffLoMin"] = fmt(min(c["snr_diff_ci95"][0] for c in snr), 2, signed=True)
    m["WfSnrDiffHiMax"] = fmt(max(c["snr_diff_ci95"][1] for c in snr), 2, signed=True)
    for u in res["udp"]:
        tag = MOD_TAG[u["modulation"]] + DIR_TAG[u["direction"]] + ("Off" if u["setting"] == "off" else "On")
        m[f"Wf{tag}Udp"] = fmt(100 * u["delivery"], 1)
    for u in res["udp_pairs"]:
        tag = MOD_TAG[u["modulation"]] + DIR_TAG[u["direction"]]
        m[f"Wf{tag}UdpDiff"] = fmt(100 * u["mean_diff"], 1, signed=True)
        m[f"Wf{tag}UdpDiffLo"] = fmt(100 * u["ci95"][0], 1, signed=True)
        m[f"Wf{tag}UdpDiffHi"] = fmt(100 * u["ci95"][1], 1, signed=True)
    lines = ["% Generated by docs/rich_runtime/waterfall/waterfall_stats.py; do not edit by hand.",
             "\\newif\\ifwfcomplete", "\\wfcomplete" + ("true" if complete else "false")]
    lines += [f"\\providecommand{{\\{k}}}{{}}\\renewcommand{{\\{k}}}{{{v}}}" for k, v in sorted(m.items())]
    out_tex.write_text("\n".join(lines) + "\n")
    rows = ["% Generated by waterfall_stats.py: modulation & direction & pairs & pooled BLER off (%) & on (%) & "
            "mean paired BLER difference on - off (pp) [95% CI over rounds] & Holm-adjusted Wilcoxon p & "
            "UDP delivered off (%) & on (%) & mean paired difference (pp) [95% CI]"]
    for c in res["cells"]:
        u = {x["setting"]: x for x in res["udp"] if x["modulation"] == c["modulation"] and x["direction"] == c["direction"]}
        up = next(x for x in res["udp_pairs"] if x["modulation"] == c["modulation"] and x["direction"] == c["direction"])
        rows.append(f"{c['modulation'] if c['direction'] == DIRS[0] else ''} & {DIR_LABEL[c['direction']]} & {c['pairs']} & "
                    f"{fmt(100 * c['bler_off'], 2)} & {fmt(100 * c['bler_on'], 2)} & "
                    f"{fmt(100 * c['round_mean_diff'], 2, True)} [{fmt(100 * c['diff_ci95'][0], 2, True)}, "
                    f"{fmt(100 * c['diff_ci95'][1], 2, True)}] & {fmt_p(c['wilcoxon_p_holm'])} & "
                    f"{fmt(100 * u['off']['delivery'], 1)} & {fmt(100 * u['on']['delivery'], 1)} & "
                    f"{fmt(100 * up['mean_diff'], 1, True)} [{fmt(100 * up['ci95'][0], 1, True)}, {fmt(100 * up['ci95'][1], 1, True)}] \\\\")
    pair_rows.write_text(rows[0] + "\n\\providecommand{\\WfPairRows}{}\\renewcommand{\\WfPairRows}{%\n"
                         + "\n".join(rows[1:]) + "}\n")
    rows = ["% Generated by waterfall_stats.py: modulation & target BLER & pairs & SNR off & SNR on & "
            "difference off - on [95% CI over rounds]; pooled over both directions"]
    for mod in MODS:
        c = res["crossing"].get((mod, None))
        if c is None:
            continue
        for i, t in enumerate(TARGETS):
            off, on, dl, (lo, hi) = cross_text(c, t)
            ci = f" [{lo}, {hi}]" if lo != "n/a" else ""
            rows.append(f"{mod if i == 0 else ''} & {100 * t:g} & {c['pairs'] if i == 0 else ''} & {off} & {on} & {dl}{ci} \\\\")
    cross_rows.write_text(rows[0] + "\n\\providecommand{\\WfCrossingRows}{}\\renewcommand{\\WfCrossingRows}{%\n"
                          + "\n".join(rows[1:]) + "}\n")
    return m


def jsonable(o):
    if isinstance(o, dict):
        return {(" / ".join(x or "both" for x in k) if isinstance(k, tuple) else k): jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [jsonable(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return None if not np.isfinite(o) else float(o)
    if isinstance(o, np.integer):
        return int(o)
    return o


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--campaign", type=Path, default=DEFAULT_CAMPAIGN)
    ap.add_argument("--snapshot-only", action="store_true", help="use the snapshot already in this directory")
    ap.add_argument("--split-direction", action="store_true", help="one figure row and crossing per direction")
    a = ap.parse_args()
    if not a.snapshot_only:
        man = snapshot(a.campaign, HERE)
    else:
        man = json.loads((HERE / "manifest.json").read_text())
    plan = json.loads((HERE / "plan.json").read_text())
    complete = (HERE / "COMPLETE.json").is_file()
    rows, pairs = load(HERE)
    res = analyse(rows, pairs, a.split_direction)
    (PAPER / "generated").mkdir(exist_ok=True); (PAPER / "figures").mkdir(exist_ok=True)
    figure(res, a.split_direction, PAPER / "figures" / "bler_pilot_snr.pdf", HERE / "bler_pilot_snr.png")
    macros = write_tex(res, complete, plan, PAPER / "generated" / "waterfall_stats.tex",
                       PAPER / "generated" / "waterfall_pair_rows.tex", PAPER / "generated" / "waterfall_crossing_rows.tex",
                       a.split_direction)
    with open(HERE / "bins.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(res["bins"][0]), lineterminator="\n"); w.writeheader(); w.writerows(res["bins"])
    with open(HERE / "pairs_summary.csv", "w", newline="") as f:
        keys = [k for k in res["cells"][0] if not k.endswith("ci95")]
        w = csv.DictWriter(f, fieldnames=keys + ["diff_lo", "diff_hi", "snr_diff_lo", "snr_diff_hi"], lineterminator="\n")
        w.writeheader()
        for c in res["cells"]:
            w.writerow({**{k: c[k] for k in keys}, "diff_lo": c["diff_ci95"][0], "diff_hi": c["diff_ci95"][1],
                        "snr_diff_lo": c["snr_diff_ci95"][0], "snr_diff_hi": c["snr_diff_ci95"][1]})
    (HERE / "summary.json").write_text(json.dumps(jsonable(dict(status="complete" if complete else "interim",
                                                                 manifest=man, **res, macros=macros)), indent=1) + "\n")
    # plain-text summary
    total = plan["runs"] * plan["levels"] * len(MODS) * len(DIRS)
    print(f"status {'COMPLETE' if complete else 'INTERIM'}: {res['pairs']}/{total} pairs, {res['windows']} windows, "
          f"{res['rounds_present']} rounds present; {res['valid_pairs']} pairs valid for BLER")
    e = res["exclusions"]
    print("excluded windows: " + ", ".join(f"{r}={e[r]}" for r in RULES) +
          f"; reference lost at window end (kept) = {e['reference_lost_windows']}")
    print("SNR at target BLER (pair-mean pilot SNR, dB): off / on / off-on [95% CI over rounds]")
    for (mod, d), c in res["crossing"].items():
        for t in TARGETS:
            k = f"{t:g}"
            lo, hi = c[f"delta_ci95_{k}"]
            print(f"  {mod:7s} {d or 'both':9s} n={c['pairs']:4d} target {100*t:4g}%  {c[f'snr_off_{k}']:6.2f} / "
                  f"{c[f'snr_on_{k}']:6.2f} / {c[f'delta_{k}']:+.2f} [{lo:+.2f}, {hi:+.2f}]  defined in "
                  f"{100*c[f'boot_defined_{k}']:.1f}% of resamples; censored off/on: {c[f'censor_off_{k}']}/{c[f'censor_on_{k}']}")
    print("Paired BLER (on - off) per modulation and direction:")
    for c in res["cells"]:
        print(f"  {c['modulation']:7s} {c['direction']:9s} pairs={c['pairs']:3d} BLER off {100*c['bler_off']:6.2f}% on {100*c['bler_on']:6.2f}% "
              f"ratio {c['ratio']:.3f} [{c['ratio_ci95'][0]:.3f},{c['ratio_ci95'][1]:.3f}]  "
              f"diff {100*c['round_mean_diff']:+.2f} pp [{100*c['diff_ci95'][0]:+.2f},{100*c['diff_ci95'][1]:+.2f}] "
              f"Wilcoxon p={c['wilcoxon_p']:.4g} (Holm {c['wilcoxon_p_holm']:.4g}); sign {c['pairs_on_better']}<{c['pairs_on_worse']}> "
              f"tied {c['pairs_tied']} p={c['sign_p']:.4g}")
        print(f"           pilot SNR on-off {c['snr_diff_mean']:+.3f} dB [{c['snr_diff_ci95'][0]:+.3f},{c['snr_diff_ci95'][1]:+.3f}] "
              f"Wilcoxon p={c['snr_diff_wilcoxon_p']:.3g}")
    print("UDP delivery (received/offered):")
    for u in res["udp_pairs"]:
        off = next(x for x in res["udp"] if x["modulation"] == u["modulation"] and x["direction"] == u["direction"] and x["setting"] == "off")
        on = next(x for x in res["udp"] if x["modulation"] == u["modulation"] and x["direction"] == u["direction"] and x["setting"] == "on")
        print(f"  {u['modulation']:7s} {u['direction']:9s} off {100*off['delivery']:5.1f}% on {100*on['delivery']:5.1f}%  "
              f"paired diff {100*u['mean_diff']:+.1f} pp [{100*u['ci95'][0]:+.1f},{100*u['ci95'][1]:+.1f}] p={u['wilcoxon_p']:.3g}")


if __name__ == "__main__":
    main()
