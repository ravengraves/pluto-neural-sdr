#!/usr/bin/env python3
"""Golden model for kbnn_qam_map and kbnn_llr_demap (bit-exact) plus a float max-log reference check.

Writes sim/vectors/qam_map_{in,exp}.hex and sim/vectors/llr_{in,exp}.hex.
"""
from __future__ import annotations

import argparse
import math
import os
import random

import numpy as np

AMP = {0: 5793, 1: 2590, 2: 1264}                 # unit amplitude A per modulation
INV_A = {0: 11586, 1: 25911, 2: 53093}           # round(2^26 / A)
LIM = {0: 1, 1: 3, 2: 7}
BITS = {0: 2, 1: 4, 2: 6}


def gray_points(mod: int) -> dict[int, int]:
    """Return {odd integer level: (sign_bit, mag_bit, inner_bit)} per 38.211 component labelling."""
    pts = {}
    for s in (0, 1):
        if mod == 0:
            pts[(1 - 2 * s) * 1] = (s, 0, 0)
        elif mod == 1:
            for b2 in (0, 1):
                pts[(1 - 2 * s) * (2 - (1 - 2 * b2))] = (s, b2, 0)
        else:
            for b2 in (0, 1):
                for b4 in (0, 1):
                    pts[(1 - 2 * s) * (4 - (1 - 2 * b2) * (2 - (1 - 2 * b4)))] = (s, b2, b4)
    return pts


def qam_map(mod: int, bits: list[int]) -> tuple[int, int]:
    pts = gray_points(mod)
    inv = {v: k for k, v in pts.items()}
    bi = bits + [0] * (6 - len(bits))
    li = inv[(bi[0], bi[2] if mod >= 1 else 0, bi[4] if mod == 2 else 0)]
    lq = inv[(bi[1], bi[3] if mod >= 1 else 0, bi[5] if mod == 2 else 0)]
    return li * AMP[mod], lq * AMP[mod]


def sat(v: int, bits: int) -> int:
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return lo if v < lo else hi if v > hi else v


def comp_llr(mod: int, u: int, bitpos: int) -> int:
    """Mirror of the Verilog comp_llr function. u is Q4.11."""
    nr = u >> 12                      # floor(u/2) (arithmetic shift of Q4.11 by 12 = floor(u/2))
    near = nr * 2 + 1
    lim = LIM[mod]
    near = max(-lim, min(lim, near))
    if bitpos == 0:
        if near > 0:
            p0, p1 = near, -1
        else:
            p1, p0 = near, 1
    elif bitpos == 1:
        if mod == 1:
            p0, p1 = (1, 3) if near > 0 else (-1, -3)
        else:
            if near > 0:
                p0, p1 = (near, 5) if near <= 3 else (3, near)
            else:
                p0, p1 = (near, -5) if near >= -3 else (-3, near)
    else:
        table = {1: (3, 1), 3: (3, 1), 5: (5, 7), 7: (5, 7), -1: (-3, -1), -3: (-3, -1), -5: (-5, -7), -7: (-5, -7)}
        p0, p1 = table[near]
    acc = u * 2 * (p0 - p1) + ((p1 * p1 - p0 * p0) << 11)
    return sat(acc, 24)


def llr_demap(mod: int, yr: int, yq: int, w: int, llr_w: int = 8, llr_shift: int = 12) -> list[int]:
    ur = sat((yr * INV_A[mod]) >> 15, 16)
    ui = sat((yq * INV_A[mod]) >> 15, 16)
    raw = [comp_llr(mod, ur, 0), comp_llr(mod, ui, 0),
           comp_llr(mod, ur, 1) if mod >= 1 else 0, comp_llr(mod, ui, 1) if mod >= 1 else 0,
           comp_llr(mod, ur, 2) if mod == 2 else 0, comp_llr(mod, ui, 2) if mod == 2 else 0]
    out = []
    for l in raw:
        p = l * w
        r = (p + (1 << (llr_shift - 1))) >> llr_shift
        out.append(sat(r, llr_w))
    return out


def float_maxlog(mod: int, u: float, bitpos: int) -> float:
    pts = gray_points(mod)
    d0 = min((u - p) ** 2 for p, b in pts.items() if b[bitpos] == 0)
    d1 = min((u - p) ** 2 for p, b in pts.items() if b[bitpos] == 1)
    return d1 - d0


def hexs(v: int, bits: int) -> str:
    return format(v & ((1 << bits) - 1), f"0{bits // 4}x")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "vectors"))
    ap.add_argument("--count", type=int, default=600)
    ap.add_argument("--seed", type=int, default=5)
    args = ap.parse_args()
    rnd = random.Random(args.seed)
    os.makedirs(args.out, exist_ok=True)
    # mapper vectors: {mod[1:0], bits[5:0]} -> {re, im}
    with open(os.path.join(args.out, "qam_map_in.hex"), "w") as fi, open(os.path.join(args.out, "qam_map_exp.hex"), "w") as fe:
        for mod in (0, 1, 2):
            for v in range(1 << BITS[mod]):
                bits = [(v >> i) & 1 for i in range(BITS[mod])]
                re, im = qam_map(mod, bits)
                fi.write(f"{hexs((mod << 6) | v, 8)}\n")
                fe.write(f"{hexs(re, 16)}{hexs(im, 16)}\n")
    # demapper vectors: {mod, re, im, w} -> 6 LLRs
    worst_dev = 0.0
    with open(os.path.join(args.out, "llr_in.hex"), "w") as fi, open(os.path.join(args.out, "llr_exp.hex"), "w") as fe:
        for n in range(args.count):
            mod = rnd.choice([0, 1, 2])
            bits = [rnd.getrandbits(1) for _ in range(BITS[mod])]
            re, im = qam_map(mod, bits)
            noise = rnd.choice([200, 800, 2000, 4000])
            yr = sat(re + int(rnd.gauss(0, noise)), 16)
            yq = sat(im + int(rnd.gauss(0, noise)), 16)
            w = rnd.choice([256, 512, 1024, 2048, 4096, 60000])
            llrs = llr_demap(mod, yr, yq, w)
            fi.write(f"{hexs(mod, 4)}{hexs(yr, 16)}{hexs(yq, 16)}{hexs(w, 16)}\n")
            fe.write("".join(hexs(l, 8) for l in reversed(llrs)) + "\n")
            # sanity: hardware raw LLR vs float max-log (before weighting) on the I component
            ur = (yr * INV_A[mod]) >> 15
            fl = float_maxlog(mod, ur / 2048.0, 0)
            hw = comp_llr(mod, sat(ur, 16), 0) / 2048.0
            if abs(ur) < 16 * 2048:
                worst_dev = max(worst_dev, abs(fl - hw))
    print(f"mod golden: mapper tables + {args.count} LLR vectors written; worst raw-LLR deviation from float max-log {worst_dev:.4f}")


if __name__ == "__main__":
    main()
