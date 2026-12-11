#!/usr/bin/env python3
"""Implementation figures of merit for the paper: power, energy per bit and throughput of the deployed image.

Inputs (all in the repository):
  docs/rich_runtime/power/power_deassert_resets_hier.rpt   primary vectorless estimate (resets held inactive)
  docs/rich_runtime/power/power_default_hier.rpt           Vivado defaults (for comparison)
  docs/rich_runtime/power/power_tr6p25_hier.rpt, power_tr25_hier.rpt   default toggle rate 6.25% / 25%
  docs/rich_runtime/firmware/compact_hierarchy_routed.rpt  per-instance utilization
  docs/rich_runtime/firmware/system_top_timing_summary_routed.rpt
  docs/rich_runtime/throughput/results.csv                 measured three-radio goodput
Frame constants are the RTL parameters (rtl/modem/kbnn_tdd_ctl.v, kbnn_tx_top.v, kbnn_tx_framer.v,
kbnn_tx_grid.v; vivado/pluto_modem/gen_project.py sets NSYM_FRAME = 14) and the profiles recorded with the
measurements (waterfall plan/commands: e20, three slots, one guard symbol; throughput/setup.json: 64-QAM e12,
five slots, one guard symbol).

Outputs: reports/conference/generated/impl_stats.tex (one \\newcommand per number) and a plain-text derivation
on stdout. All power figures are Vivado 2025.2 vectorless estimates, not measurements.
"""
import csv
import math
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUT = ROOT / "reports" / "conference" / "generated" / "impl_stats.tex"
FW = ROOT / "docs" / "rich_runtime" / "firmware"

# ---- air interface and frame constants (RTL parameters)
FS, NFFT, CP = 7.68e6, 1024, 72
NSYM_FRAME, DATA_SYM = 14, 13          # symbol 0 is the sync/bootstrap symbol
USED, PILOTS = 624, 52                 # used subcarriers; comb-4 pilots per data symbol (208 / 4)
DATA_TONES = USED - PILOTS             # 572
K = 640                                # information bits per LDPC block
F_CLK = 100e6
GUARD = 1
BITS = {"QPSK": 2, "16-QAM": 4, "64-QAM": 6}
ENGINE_CLK = {"QPSK": 10, "16-QAM": 14, "64-QAM": 18}   # neural engine clocks per subcarrier
HISTORY_CLK = 1872                     # pilot-history pass per symbol (docs/rich_runtime/README.md)
MAXLOG_CLK = DATA_TONES                # max-log demapper: one subcarrier per clock (7-stage pipeline)
KUD1_CHUNK, UDP_BYTES = 58, 1200       # payload bytes per 78-byte cell (host/udp/kbnn_wire.h); datagram size

INST = {"modem": "i_system_wrapper/system_i/kbnn_modem",
        "core": "i_system_wrapper/system_i/kbnn_modem/inst/g_modem.u_core",
        "fft": "i_system_wrapper/system_i/kbnn_modem/inst/g_modem.u_core/u_fft",
        "rx": "i_system_wrapper/system_i/kbnn_modem/inst/g_modem.u_core/u_rx",
        "ce": "i_system_wrapper/system_i/kbnn_modem/inst/g_modem.u_core/u_rx/u_ce",
        "history": "i_system_wrapper/system_i/kbnn_modem/inst/g_modem.u_core/u_rx/u_ce/hist.u_history",
        "engine": "i_system_wrapper/system_i/kbnn_modem/inst/g_modem.u_core/u_rx/u_rich",
        "maxlog": "i_system_wrapper/system_i/kbnn_modem/inst/g_modem.u_core/u_rx/u_llr",
        "decoder": "i_system_wrapper/system_i/kbnn_modem/inst/g_modem.u_core/u_rx/u_defr/u_dec",
        "ps7": "i_system_wrapper/system_i/sys_ps7"}


def hier_table(path, section):
    """{full instance path: [columns]} from a Vivado hierarchical table (indentation = 2 spaces per level)."""
    text = path.read_text().splitlines()
    start = next(i for i, l in enumerate(text) if l.strip() == section)
    out, stack, seen_header = {}, [], False
    for line in text[start:]:
        if not line.startswith("|"):
            if seen_header and line.startswith("+") and out:
                continue
            if seen_header and out and not line.startswith("+"):
                break
            continue
        cells = [c for c in line.split("|")[1:-1]]
        if cells[0].strip() in ("Name", "Instance"):
            seen_header = True
            continue
        name = cells[0].rstrip()
        depth = (len(name) - len(name.lstrip(" ")) - 1) // 2
        name = name.strip()
        stack = stack[:depth] + [name]
        out["/".join(stack[1:]) if depth else name] = [c.strip() for c in cells[1:]]
    return out


def watts(s):
    return 0.0005 if s.startswith("<") else float(s)


def summary(path):
    t = path.read_text()
    g = lambda k: float(re.search(rf"\| {re.escape(k)}\s*\|\s*([0-9.]+)", t).group(1))
    return dict(total=g("Total On-Chip Power (W)"), dynamic=g("Dynamic (W)"), static=g("Device Static (W)"))


def main():
    rep = {"reset": HERE / "power_deassert_resets_hier.rpt", "default": HERE / "power_default_hier.rpt",
           "tr6": HERE / "power_tr6p25_hier.rpt", "tr25": HERE / "power_tr25_hier.rpt"}
    pw = {}
    for k, p in rep.items():
        h = hier_table(p, "3.1 By Hierarchy")
        pw[k] = {**summary(p), **{n: watts(h[path][0]) for n, path in INST.items()}}
    util = hier_table(FW / "compact_hierarchy_routed.rpt", "1. Utilization by Hierarchy")
    ut = {}
    for n in ("history", "engine", "maxlog", "decoder"):
        r = util[INST[n]]
        cols = r[1:]       # module, total LUTs, logic LUTs, LUTRAMs, SRLs, FFs, RAMB36, RAMB18, DSP
        ut[n] = dict(lut=int(cols[0]), ff=int(cols[4]), bram=int(cols[5]) + int(cols[6]) / 2, dsp=int(cols[7]))
    tim = (FW / "system_top_timing_summary_routed.rpt").read_text()
    row = re.search(r"WNS\(ns\).*?\n\s*-+.*?\n\s*([-0-9.]+)\s+([-0-9.]+)\s+(\d+)\s+(\d+)\s+([-0-9.]+)\s+([-0-9.]+)\s+(\d+)\s+(\d+)\s+([-0-9.]+)", tim)
    wns, whs, wpws = float(row.group(1)), float(row.group(5)), float(row.group(9))
    setup_end, hold_end = int(row.group(4)), int(row.group(8))
    fmax = 1e3 / (10.0 - wns)

    # ---- frame timing
    t_sym = (NFFT + CP) / FS
    clk_sym = t_sym * F_CLK
    sf = lambda p: (2 * NSYM_FRAME + GUARD) + (p - 1) * (NSYM_FRAME + GUARD)
    bpf = lambda mod, e: (DATA_SYM * DATA_TONES * BITS[mod]) // (64 * e)
    # e20 profile (captures and on-air BLER campaign), three slots
    t_sf3 = sf(3) * t_sym
    rate20 = {m: 2 * bpf(m, 20) * K / t_sf3 for m in BITS}
    nb20 = {m: bpf(m, 20) * K / DATA_SYM for m in BITS}
    # throughput profile: 64-QAM e12, five slots, each transmitter owns two frames per superframe
    t_sf5 = sf(5) * t_sym
    b12 = bpf("64-QAM", 12)
    rate12 = 2 * b12 * K / t_sf5
    cells = math.ceil(UDP_BYTES / KUD1_CHUNK)
    cap12 = 2 * b12 / cells * UDP_BYTES * 8 / t_sf5
    rows = list(csv.DictReader(open(ROOT / "docs" / "rich_runtime" / "throughput" / "results.csv")))
    agg = {m: sum(float(r["aggregate_mbps"]) for r in rows if r["neural"] == m) / sum(r["neural"] == m for r in rows)
           for m in ("off", "on")}
    paths = {}
    for lab in ("nr_ue1", "nr_ue2", "ue1_nr", "ue2_nr"):
        paths[lab] = sum(float(r[lab + "_mbps"]) for r in rows if r["neural"] == "on") / sum(r["neural"] == "on" for r in rows)

    # ---- demapper throughput
    tones_needed = DATA_TONES / t_sym
    eng = {m: dict(tones=F_CLK / c, llrs=F_CLK / c * BITS[m], clocks=DATA_TONES * c, margin=clk_sym / (DATA_TONES * c))
           for m, c in ENGINE_CLK.items()}

    # ---- energy
    P = pw["reset"]
    t_act = {"history": HISTORY_CLK / F_CLK, "maxlog": MAXLOG_CLK / F_CLK}
    e_act, e_sym = {}, {}
    for m in BITS:
        t_eng = DATA_TONES * ENGINE_CLK[m] / F_CLK
        for n, t in (("engine", t_eng), ("history", t_act["history"]), ("maxlog", t_act["maxlog"])):
            e_act[(n, m)] = P[n] * t / nb20[m]
        for n in ("engine", "history", "maxlog", "decoder", "modem"):
            e_sym[(n, m)] = P[n] * t_sym / nb20[m]
    e_sys_goodput = 3 * P["total"] / (agg["on"] * 1e6)
    e_sys_phy = 3 * P["total"] / (3 * rate12)
    e_pl_goodput = 3 * P["modem"] / (agg["on"] * 1e6)
    e_pl_phy = 3 * P["modem"] / (3 * rate12)

    # ---- macros
    mw = lambda w: f"{1e3 * w:.0f}"
    M = {}
    tag = {"QPSK": "Qpsk", "16-QAM": "Sixteen", "64-QAM": "SixtyFour"}
    for k, name in (("reset", "Rst"), ("default", "Def")):
        M[f"Pw{name}Total"] = f"{pw[k]['total']:.3f}"; M[f"Pw{name}Dynamic"] = f"{pw[k]['dynamic']:.3f}"
        M[f"Pw{name}Static"] = f"{pw[k]['static']:.3f}"; M[f"Pw{name}Ps"] = f"{pw[k]['ps7']:.3f}"
        for n in ("modem", "fft", "rx", "ce", "history", "engine", "maxlog", "decoder"):
            M[f"Pw{name}{n.capitalize()}"] = mw(pw[k][n])
    for k, name in (("tr6", "TrLow"), ("tr25", "TrHigh")):
        M[f"Pw{name}Total"] = f"{pw[k]['total']:.3f}"
        M[f"Pw{name}Modem"] = mw(pw[k]["modem"])
    span = lambda key: max(abs(pw[k][key] - pw["default"][key]) for k in ("tr6", "tr25"))
    M["PwTrStageSpread"] = mw(max(span(n) for n in ("history", "engine", "maxlog", "decoder")))
    for n in ("history", "engine", "maxlog", "decoder"):
        M[f"Ut{n.capitalize()}Lut"] = f"{ut[n]['lut']:,}"; M[f"Ut{n.capitalize()}Ff"] = f"{ut[n]['ff']:,}"
        M[f"Ut{n.capitalize()}Bram"] = f"{ut[n]['bram']:g}"; M[f"Ut{n.capitalize()}Dsp"] = str(ut[n]["dsp"])
    M["TimWns"] = f"{wns:+.3f}"; M["TimWhs"] = f"{whs:+.3f}"; M["TimWpws"] = f"{wpws:+.3f}"
    M["TimSetupEndpoints"] = f"{setup_end:,}"; M["TimHoldEndpoints"] = f"{hold_end:,}"; M["TimFmax"] = f"{fmax:.1f}"
    M["RateSymUs"] = f"{1e6 * t_sym:.2f}"; M["RateSymClk"] = f"{int(clk_sym):,}"   # whole clocks, as elsewhere in the paper
    M["RateSfThreeMs"] = f"{1e3 * t_sf3:.2f}"; M["RateSfThreeSym"] = str(sf(3))
    M["RateSfFiveMs"] = f"{1e3 * t_sf5:.2f}"; M["RateSfFiveSym"] = str(sf(5))
    M["RateDataTones"] = str(DATA_TONES)
    for m in BITS:
        M[f"Rate{tag[m]}BlocksTwenty"] = str(bpf(m, 20))
        M[f"Rate{tag[m]}InfoTwenty"] = f"{rate20[m] / 1e6:.2f}"
        M[f"Rate{tag[m]}BitsPerSym"] = f"{nb20[m]:.1f}"
        M[f"Eng{tag[m]}Tones"] = f"{eng[m]['tones'] / 1e6:.2f}"
        M[f"Eng{tag[m]}Llrs"] = f"{eng[m]['llrs'] / 1e6:.2f}"
        M[f"Eng{tag[m]}Clocks"] = f"{eng[m]['clocks']:,}"
        M[f"Eng{tag[m]}Margin"] = f"{eng[m]['margin']:.2f}"
        M[f"Eng{tag[m]}LlrsNeeded"] = f"{tones_needed * BITS[m] / 1e6:.2f}"
        for n in ("engine", "history", "maxlog"):
            M[f"En{n.capitalize()}{tag[m]}Act"] = f"{1e9 * e_act[(n, m)]:.2f}"
        for n in ("engine", "history", "maxlog", "decoder", "modem"):
            M[f"En{n.capitalize()}{tag[m]}Sym"] = f"{1e9 * e_sym[(n, m)]:.2f}"
    M["EngTonesNeeded"] = f"{tones_needed / 1e6:.2f}"
    M["RateTputBlocks"] = str(b12); M["RateTputInfo"] = f"{rate12 / 1e6:.2f}"
    M["RateTputInfoAgg"] = f"{3 * rate12 / 1e6:.2f}"; M["RateTputCells"] = str(cells)
    M["RateTputCap"] = f"{cap12 / 1e6:.2f}"; M["RateTputCapAgg"] = f"{3 * cap12 / 1e6:.2f}"
    M["RateTputAggOn"] = f"{agg['on']:.2f}"; M["RateTputAggOff"] = f"{agg['off']:.2f}"
    M["RateTputAggFrac"] = f"{100 * agg['on'] / (3 * cap12 / 1e6):.0f}"
    M["RateTputUplinkMax"] = f"{max(paths['ue1_nr'], paths['ue2_nr']):.2f}"
    M["EnSysGoodput"] = f"{1e9 * e_sys_goodput:.0f}"; M["EnSysPhy"] = f"{1e9 * e_sys_phy:.0f}"
    M["EnPlGoodput"] = f"{1e9 * e_pl_goodput:.1f}"; M["EnPlPhy"] = f"{1e9 * e_pl_phy:.1f}"
    lines = ["% Generated by docs/rich_runtime/power/energy.py; do not edit by hand."]
    lines += [f"\\providecommand{{\\{k}}}{{}}\\renewcommand{{\\{k}}}{{{v}}}" for k, v in sorted(M.items())]
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text("\n".join(lines) + "\n")

    # ---- plain-text derivation
    print(f"T_sym = (1024+72)/7.68 MHz = {1e6*t_sym:.4f} us = {clk_sym:.1f} clocks at 100 MHz")
    print(f"superframe P=3: {sf(3)} symbols = {1e3*t_sf3:.4f} ms; P=5: {sf(5)} symbols = {1e3*t_sf5:.4f} ms")
    for m in BITS:
        print(f"{m}: e20 blocks/frame = floor(13*572*{BITS[m]}/1280) = {bpf(m,20)}; info bits per data symbol "
              f"= {bpf(m,20)}*640/13 = {nb20[m]:.2f}; info rate per direction = 2*{bpf(m,20)}*640/T_sf = {rate20[m]/1e6:.4f} Mbit/s")
    print(f"64-QAM e12: blocks/frame = floor(13*572*6/768) = {b12}; per transmitter 2*{b12}*640/T_sf5 = {rate12/1e6:.4f} Mbit/s;"
          f" aggregate (3 transmitters) {3*rate12/1e6:.4f} Mbit/s")
    print(f"UDP cap: {UDP_BYTES}-byte datagram = {cells} cells of {KUD1_CHUNK} B; per transmitter {cap12/1e6:.4f} Mbit/s, "
          f"aggregate {3*cap12/1e6:.4f}; measured aggregate on {agg['on']:.4f} off {agg['off']:.4f} "
          f"({100*agg['on']/(3*cap12/1e6):.1f}% of cap); per path on {paths}")
    print(f"engine: required {tones_needed/1e6:.4f} M tones/s; " + "; ".join(
        f"{m} {eng[m]['tones']/1e6:.3f} M tones/s, {eng[m]['llrs']/1e6:.3f} M LLR/s, {eng[m]['clocks']} clk/sym, margin {eng[m]['margin']:.3f}x"
        for m in BITS))
    for k in ("reset", "default", "tr6", "tr25"):
        print(f"power[{k}]: " + ", ".join(f"{n}={v:.3f}" for n, v in pw[k].items()))
    print("utilization:", ut)
    print(f"timing: WNS {wns} WHS {whs} WPWS {wpws} setup endpoints {setup_end} hold {hold_end} -> fmax {fmax:.2f} MHz")
    for m in BITS:
        print(f"{m}: E_act engine = {P['engine']:.3f} W * {DATA_TONES*ENGINE_CLK[m]} clk/100 MHz / {nb20[m]:.2f} b = "
              f"{1e9*e_act[('engine',m)]:.3f} nJ/b; history {1e9*e_act[('history',m)]:.3f}; max-log {1e9*e_act[('maxlog',m)]:.3f}; "
              f"E_sym engine {1e9*e_sym[('engine',m)]:.3f}, history {1e9*e_sym[('history',m)]:.3f}, max-log "
              f"{1e9*e_sym[('maxlog',m)]:.3f}, decoder {1e9*e_sym[('decoder',m)]:.3f}, modem {1e9*e_sym[('modem',m)]:.3f} nJ/b")
    print(f"system: 3*{P['total']:.3f} W / {agg['on']:.4f} Mbit/s = {1e9*e_sys_goodput:.1f} nJ/b; "
          f"/ {3*rate12/1e6:.4f} Mbit/s = {1e9*e_sys_phy:.1f} nJ/b; PL modem only {1e9*e_pl_goodput:.2f} / {1e9*e_pl_phy:.2f} nJ/b")


if __name__ == "__main__":
    main()
