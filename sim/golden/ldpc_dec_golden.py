#!/usr/bin/env python3
"""Bit-exact golden model of kbnn_ldpc_dec (layered normalised min-sum, NR BG2, Z=64) + vector generator.

Quantisation (mirrors the RTL, defaults = the shipped decoder):
  channel LLR W=6 signed (-32..31, positive = bit 0); posterior Q stored WQ=8 signed (saturating);
  t = Q - R_old (exact in WQ+1 bits); magnitude for the check node = min(|t|, MCAP=31);
  R_new = sign * cn(min), cn(m) = (m + (m >> 1)) >> 1  (x0.75; 'oms<b>': max(m - b, 0)), sign = product of the
  signs of all other t's; Q_new = sat(t + R_new, WQ).  R magnitude WR=5 bits (NMAX = cn(MCAP) = 23 must fit).
  Early termination when the hard decisions satisfy all check rows during an iteration (syndrome from
  sign(Q) at read time) or when an iteration changed no R value (exact fixed point, RTL 2026-10-24).
Area-study options (rtl/ldpc/LDPC_AREA_STUDY.md): --sms 1 (every edge gets min1, RTL CN_SMS=1), --sms 2 --delta d
  (the minimum edge gets min(min1 + d, NMAX), RTL CN_SMS=2/SMS_DELTA), --abs1c (|t| = -t-1 for t < 0, RTL ABS1C=1),
  --wq/--wr/--mcap (RTL WQ/WR/MCAP). The vector files carry the LLR width W (--w) in their hex digits.
Writes rtl/ldpc/kbnn_ldpc_bg2_z64_edges.hex (layer-ordered edge list) and the test vectors
sim/vectors/ldpc_dec_{in,exp}.hex; prints BLER of the fixed-point decoder vs the float reference.
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "ldpc_tables"))
import nr_ldpc  # noqa: E402

BGN, Z, KB, M, NCOL = 2, 64, 10, 42, 52
W, WQ = 6, 8


def sat(v: int, bits: int) -> int:
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return lo if v < lo else hi if v > hi else v


def edges_by_layer() -> list[list[tuple[int, int]]]:
    P = nr_ldpc.shift_matrix(BGN, Z)
    layers = []
    for i in range(M):
        layers.append([(j, int(P[i, j])) for j in range(NCOL) if P[i, j] >= 0])
    return layers


def norm075(m: int) -> int:
    return (m + (m >> 1)) >> 1


def cn_fn(m: int, cn: str) -> int:
    if cn == "nms":
        return norm075(m)
    if cn == "nms2":
        return m - (m >> 3)
    if cn.startswith("oms"):
        return max(m - int(cn[3:]), 0)
    raise ValueError(cn)


class LayeredMinSum:
    """Element-level mirror (parallelism-independent): Q[j][k], R[e][k]."""

    def __init__(self, max_iter: int = 10, wq: int = WQ, wr: int = 5, mcap: int = 31, cn: str = "nms",
                 sms: int = 0, delta: int = 0, abs1c: bool = False, fp: bool = True):
        self.layers = edges_by_layer()
        self.max_iter = max_iter
        self.wq, self.wr, self.mcap, self.cn, self.sms, self.delta, self.abs1c, self.fp = wq, wr, mcap, cn, sms, delta, abs1c, fp
        self.nmax = cn_fn(mcap, cn)
        if self.nmax >= (1 << wr):
            raise ValueError(f"cn({mcap}) = {self.nmax} does not fit in WR={wr} bits")

    def decode(self, llr: list[int], n_layers: int | None = None) -> tuple[list[int], int, bool]:
        """llr: 50*Z channel LLRs for columns 2..51 (W-bit ints). Returns (info bits, iterations, converged).
        n_layers (RTL input, 2026-10-28): process layers 0 .. n_layers-1 only (the rate matcher passes max(4, e_blocks - 8): the other
        layers' degree-1 parity columns were not transmitted, so they send R = 0 everywhere); None = all 42 layers."""
        wq = self.wq
        Q = [[0] * Z for _ in range(NCOL)]
        for j in range(2, NCOL):
            for k in range(Z):
                Q[j][k] = sat(llr[(j - 2) * Z + k], wq)
        R = [[0] * Z for _ in range(sum(len(l) for l in self.layers))]
        e_base = []
        acc = 0
        for l in self.layers:
            e_base.append(acc)
            acc += len(l)
        it_done = 0
        converged = False
        for it in range(self.max_iter):
            all_sat = True
            changed = False           # fixed-point early termination: an iteration that rewrites no R
            for i, layer in enumerate(self.layers[:n_layers]):
                for k in range(Z):            # row k of layer i
                    ts, signs, mags = [], [], []
                    par = 0
                    for e, (j, s) in enumerate(layer):
                        q = Q[j][(k + s) % Z]
                        par ^= 1 if q < 0 else 0
                        t = sat(q - R[e_base[i] + e][k], wq + 1)
                        ts.append(t)
                        signs.append(1 if t < 0 else 0)
                        a = (-t - 1) if (t < 0 and self.abs1c) else abs(t)
                        mags.append(cn_fn(min(a, self.mcap), self.cn))
                    if par:
                        all_sat = False
                    sprod = 0
                    for sg in signs:
                        sprod ^= sg
                    # min1 / min2 / idx with first-occurrence tie break (as the RTL)
                    min1, min2, idx = 63, 63, 0
                    for e, mg in enumerate(mags):
                        if mg < min1:
                            min2, min1, idx = min1, mg, e
                        elif mg < min2:
                            min2 = mg
                    if self.sms == 1:
                        alt = min1
                    elif self.sms == 2:
                        alt = min(min1 + self.delta, self.nmax)
                    else:
                        alt = min2
                    for e, (j, s) in enumerate(layer):
                        r = alt if e == idx else min1
                        if sprod ^ signs[e]:
                            r = -r
                        if r != R[e_base[i] + e][k]:
                            changed = True
                        R[e_base[i] + e][k] = r
                        Q[j][(k + s) % Z] = sat(ts[e] + r, wq)
            it_done = it + 1
            if all_sat:
                converged = True
                break
            if self.fp and not changed:   # exact fixed point: every further iteration would reproduce Q and R bit for bit
                break
        bits = [1 if Q[j][k] < 0 else 0 for j in range(KB) for k in range(Z)]
        return bits, it_done, converged


def hexs(v: int, bits: int) -> str:
    return format(v & ((1 << bits) - 1), f"0{(bits + 3) // 4}x")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "..", "vectors"))
    ap.add_argument("--rtl-dir", default=os.path.join(HERE, "..", "..", "rtl", "ldpc"))
    ap.add_argument("--count", type=int, default=6)
    ap.add_argument("--snr", type=float, default=3.0, help="Es/N0 in dB for BPSK over the 3200 transmitted bits")
    ap.add_argument("--max-iter", type=int, default=10)
    ap.add_argument("--seed", type=int, default=8)
    ap.add_argument("--w", type=int, default=W)
    ap.add_argument("--wq", type=int, default=WQ)
    ap.add_argument("--wr", type=int, default=5)
    ap.add_argument("--mcap", type=int, default=31)
    ap.add_argument("--cn", default="nms", help="nms | nms2 | oms<beta>")
    ap.add_argument("--sms", type=int, default=0, help="0 two minima, 1 single minimum, 2 single minimum + delta")
    ap.add_argument("--delta", type=int, default=0)
    ap.add_argument("--abs1c", action="store_true")
    ap.add_argument("--llr-scale", type=float, default=4.0, help="LLR quantisation step = 1/scale")
    args = ap.parse_args()
    layers = edges_by_layer()
    os.makedirs(args.rtl_dir, exist_ok=True)
    os.makedirs(args.out, exist_ok=True)
    # edge ROM: {last[1], j[6], shift[6]} per edge, layer order
    with open(os.path.join(args.rtl_dir, "kbnn_ldpc_bg2_z64_edges.hex"), "w") as fh:
        for layer in layers:
            for e, (j, s) in enumerate(layer):
                last = 1 if e == len(layer) - 1 else 0
                fh.write(f"{(last << 12) | (j << 6) | s:04x}\n")
    rng = np.random.default_rng(args.seed)
    dec = LayeredMinSum(args.max_iter, args.wq, args.wr, args.mcap, args.cn, args.sms, args.delta, args.abs1c)
    sigma = math.sqrt(1.0 / (2 * 10 ** (args.snr / 10)))
    fails_fixed = fails_float = 0
    with open(os.path.join(args.out, "ldpc_dec_in.hex"), "w") as fi, open(os.path.join(args.out, "ldpc_dec_exp.hex"), "w") as fe:
        for n in range(args.count):
            info = rng.integers(0, 2, KB * Z).astype(np.uint8)
            cw = nr_ldpc.encode(info, BGN, Z)          # 3200 bits (columns 2..51)
            x = 1.0 - 2.0 * cw
            y = x + sigma * rng.standard_normal(len(x))
            llr_f = 2.0 * y / sigma ** 2
            llr_q = [sat(int(round(v * args.llr_scale)), args.w) for v in llr_f]
            bits, iters, conv = dec.decode(llr_q)
            if not np.array_equal(np.array(bits, dtype=np.uint8), info):
                fails_fixed += 1
            ref = nr_ldpc.decode_minsum(llr_f, BGN, Z, iters=args.max_iter, norm=0.75)
            if not np.array_equal(np.asarray(ref).reshape(-1)[:KB * Z].astype(np.uint8), info):
                fails_float += 1
            for v in llr_q:
                fi.write(f"{hexs(v, args.w)}\n")
            # expected: 640 info bits as 10 x 64-bit words (bit k = column element k) then iterations/converged
            for b in range(KB):
                word = 0
                for k in range(Z):
                    word |= bits[b * Z + k] << k
                fe.write(f"{word:016x}\n")
            fe.write(f"{(iters << 1) | (1 if conv else 0):016x}\n")
            print(f"cw {n}: fixed iters {iters} conv {conv} ok {np.array_equal(np.array(bits, dtype=np.uint8), info)}")
    print(f"ldpc_dec golden: {args.count} codewords at Es/N0 {args.snr} dB: fixed-point block errors {fails_fixed}, "
          f"float min-sum block errors {fails_float}")


if __name__ == "__main__":
    main()
