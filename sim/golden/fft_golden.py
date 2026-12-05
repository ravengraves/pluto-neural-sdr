#!/usr/bin/env python3
"""Bit-exact golden model of kbnn_fft_r22sdf (radix-2^2 single-path delay feedback FFT).

Dataflow (per pair of stages on a block of N' samples, matching the hardware exactly):
    BF2I  : a0[n] = x[n] + x[n+N'/2],  a1[n] = x[n] - x[n+N'/2]          then >> SH[s]   (round, saturate)
    BF2II : y0 = a0[n] + a0[n+N'/4], y1 = a0[n] - a0[n+N'/4]
            y2 = a1[n] + (-j) a1[n+N'/4], y3 = a1[n] - (-j) a1[n+N'/4]  then >> SH[s+1] (round, saturate)
    twiddle (only if N' > 4): y1 *= W^(2n), y2 *= W^(n), y3 *= W^(3n), W = exp(-2*pi*j/N'), Q(WTW-1) fixed point,
            product rounded by >> (WTW-1), saturated to WINT bits.
    recurse on y0, y1, y2, y3 (blocks of N'/4); a trailing block of 2 is a lone BF2I.
The output stream is in bit-reversed order: X[bitrev(pos)] = out[pos].
Also writes the twiddle ROM hex files and test vectors.
"""
from __future__ import annotations

import argparse
import math
import os

import numpy as np

WTW = 16  # twiddle word width (Q1.15)


def sat(v: int, bits: int) -> int:
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return lo if v < lo else hi if v > hi else v


def rshift_round(v: int, sh: int) -> int:
    if sh == 0:
        return v
    return (v + (1 << (sh - 1))) >> sh


def twiddle_table(n: int) -> list[tuple[int, int]]:
    scale = (1 << (WTW - 1)) - 1          # 32767: +1.0 is not representable in Q1.15
    out = []
    for k in range(n):
        ang = -2.0 * math.pi * k / n
        out.append((int(round(math.cos(ang) * scale)), int(round(math.sin(ang) * scale))))
    return out


_TW_CACHE: dict[int, list[tuple[int, int]]] = {}


def tw(n: int) -> list[tuple[int, int]]:
    if n not in _TW_CACHE:
        _TW_CACHE[n] = twiddle_table(n)
    return _TW_CACHE[n]


def cmul_fix(re: int, im: int, wr: int, wi: int, wint: int) -> tuple[int, int]:
    pr = re * wr - im * wi
    pi = re * wi + im * wr
    return sat(rshift_round(pr, WTW - 1), wint), sat(rshift_round(pi, WTW - 1), wint)


def sdf_block(x: list[tuple[int, int]], s: int, shifts: list[int], wint: int) -> list[tuple[int, int]]:
    n = len(x)
    if n == 1:
        return x
    if n == 2:
        sh = shifts[s]
        a = (sat(rshift_round(x[0][0] + x[1][0], sh), wint), sat(rshift_round(x[0][1] + x[1][1], sh), wint))
        b = (sat(rshift_round(x[0][0] - x[1][0], sh), wint), sat(rshift_round(x[0][1] - x[1][1], sh), wint))
        return [a, b]
    h, q = n // 2, n // 4
    sh0, sh1 = shifts[s], shifts[s + 1]
    a0 = [(sat(rshift_round(x[i][0] + x[i + h][0], sh0), wint), sat(rshift_round(x[i][1] + x[i + h][1], sh0), wint)) for i in range(h)]
    a1 = [(sat(rshift_round(x[i][0] - x[i + h][0], sh0), wint), sat(rshift_round(x[i][1] - x[i + h][1], sh0), wint)) for i in range(h)]
    y0, y1, y2, y3 = [], [], [], []
    for i in range(q):
        y0.append((sat(rshift_round(a0[i][0] + a0[i + q][0], sh1), wint), sat(rshift_round(a0[i][1] + a0[i + q][1], sh1), wint)))
        y1.append((sat(rshift_round(a0[i][0] - a0[i + q][0], sh1), wint), sat(rshift_round(a0[i][1] - a0[i + q][1], sh1), wint)))
        # (-j) * (br + j bi) = bi - j br
        mr, mi = a1[i + q][1], -a1[i + q][0]
        y2.append((sat(rshift_round(a1[i][0] + mr, sh1), wint), sat(rshift_round(a1[i][1] + mi, sh1), wint)))
        y3.append((sat(rshift_round(a1[i][0] - mr, sh1), wint), sat(rshift_round(a1[i][1] - mi, sh1), wint)))
    if n > 4:
        w = tw(n)
        y1 = [cmul_fix(y1[i][0], y1[i][1], *w[(2 * i) % n], wint) for i in range(q)]
        y2 = [cmul_fix(y2[i][0], y2[i][1], *w[i % n], wint) for i in range(q)]
        y3 = [cmul_fix(y3[i][0], y3[i][1], *w[(3 * i) % n], wint) for i in range(q)]
    return (sdf_block(y0, s + 2, shifts, wint) + sdf_block(y1, s + 2, shifts, wint)
            + sdf_block(y2, s + 2, shifts, wint) + sdf_block(y3, s + 2, shifts, wint))


def fft_fixed(x: list[tuple[int, int]], shifts: list[int], wint: int, inverse: bool = False,
              in_shift: int = 0) -> list[tuple[int, int]]:
    x = [(re << in_shift, im << in_shift) for re, im in x]
    if inverse:
        x = [(re, -im) for re, im in x]
    out = sdf_block(x, 0, shifts, wint)
    if inverse:
        out = [(re, -im) for re, im in out]
    return out


def fft_mem_fixed(x: list[tuple[int, int]], shifts: list[int], w: int = 18, inverse: bool = False,
                  in_shift: int = 2) -> list[tuple[int, int]]:
    """Bit-exact model of kbnn_fft_mem (in-place radix-2 DIF, one butterfly per clock, W-bit storage).
    Stage s (span = N >> (s+1)), butterfly (i, k = i + span), twiddle t = (i mod span) << s:
        x[i] = sat_w(round(a + b >> sh_s));  d = a - b
        x[k] = sat_w(round(d >> sh_s))                      if t == 0
             = sat_w(round(d * W_N^t >> (15 + sh_s)))        otherwise (one rounding, Q1.15 twiddles)
    Inverse through conjugation at load and unload (saturating negation). Output stream in storage
    order: X[bitrev(pos)] = out[pos] (same convention as fft_fixed)."""
    n = len(x)
    logn = n.bit_length() - 1
    assert 1 << logn == n and len(shifts) == logn
    wt = tw(n)
    v = [(sat(re << in_shift, w), sat(im << in_shift, w)) for re, im in x]
    if inverse:
        v = [(re, sat(-im, w)) for re, im in v]
    for s in range(logn):
        span = n >> (s + 1)
        sh = shifts[s]
        for i in range(n):
            if i & span:
                continue
            k = i + span
            t = (i & (span - 1)) << s
            (ar, ai), (br, bi) = v[i], v[k]
            v[i] = (sat(rshift_round(ar + br, sh), w), sat(rshift_round(ai + bi, sh), w))
            dr, di = ar - br, ai - bi
            if t == 0:
                v[k] = (sat(rshift_round(dr, sh), w), sat(rshift_round(di, sh), w))
            else:
                wr, wi = wt[t]
                v[k] = (sat(rshift_round(dr * wr - di * wi, WTW - 1 + sh), w),
                        sat(rshift_round(dr * wi + di * wr, WTW - 1 + sh), w))
    if inverse:
        v = [(re, sat(-im, w)) for re, im in v]
    return v


def bitrev(v: int, bits: int) -> int:
    r = 0
    for _ in range(bits):
        r = (r << 1) | (v & 1)
        v >>= 1
    return r


def to_natural(stream: list[tuple[int, int]], logn: int) -> np.ndarray:
    n = 1 << logn
    out = np.zeros(n, dtype=complex)
    for pos, (re, im) in enumerate(stream):
        out[bitrev(pos, logn)] = complex(re, im)
    return out


def hexs(v: int, bits: int) -> str:
    return format(v & ((1 << bits) - 1), f"0{-(-bits // 4)}x")


def write_twiddles(tw_dir: str, max_logn: int) -> None:
    os.makedirs(tw_dir, exist_ok=True)
    n = 1 << max_logn
    while n >= 8:
        with open(os.path.join(tw_dir, f"tw_{n}.hex"), "w") as fh:
            for wr, wi in tw(n):
                fh.write(f"{hexs(wr, WTW)}{hexs(wi, WTW)}\n")
        with open(os.path.join(tw_dir, f"twh_{n}.hex"), "w") as fh:      # first half only (kbnn_fft_mem)
            for wr, wi in tw(n)[: n // 2]:
                fh.write(f"{hexs(wr, WTW)}{hexs(wi, WTW)}\n")
        # kbnn_fft_mem ROM: first half, 18-bit fields {re, im}; entry 0 holds +1.0 exactly (+32768) so that the
        # t == 0 butterfly goes through the multiplier bit-exactly ((d * 2^15 + 2^15) >> 16 == round(d >> 1), etc.)
        with open(os.path.join(tw_dir, f"twm_{n}.hex"), "w") as fh:
            for k, (wr, wi) in enumerate(tw(n)[: n // 2]):
                if k == 0:
                    wr, wi = 1 << (WTW - 1), 0
                fh.write(f"{hexs(((wr & 0x3FFFF) << 18) | (wi & 0x3FFFF), 36)}\n")
        n //= 2


def gen_vectors(out_dir: str, logn: int, shifts: list[int], wint: int, win: int, frames: int, seed: int,
                model: str = "sdf") -> float:
    rng = np.random.default_rng(seed)
    n = 1 << logn
    worst_sqnr = 1e9
    tag = "fft" if model == "sdf" else "fftmem"
    with open(os.path.join(out_dir, f"{tag}{n}_in.hex"), "w") as fi, open(os.path.join(out_dir, f"{tag}{n}_exp.hex"), "w") as fe:
        for f in range(frames):
            kind = f % 4
            if kind == 0:      # random full-scale-ish noise
                x = rng.integers(-(1 << (win - 2)), 1 << (win - 2), size=(n, 2))
            elif kind == 1:    # impulse
                x = np.zeros((n, 2), dtype=int); x[rng.integers(n)] = [1 << (win - 2), -(1 << (win - 3))]
            elif kind == 2:    # OFDM-like: random QAM on used bins -> ifft (float) -> quantise
                used = int(n * 0.62)
                grid = np.zeros(n, dtype=complex)
                idx = np.r_[1:used // 2 + 1, n - used // 2:n]
                grid[idx] = (rng.choice([-3, -1, 1, 3], len(idx)) + 1j * rng.choice([-3, -1, 1, 3], len(idx))) / math.sqrt(10)
                t = np.fft.ifft(grid) * n
                t = t / np.max(np.abs(t)) * (1 << (win - 1)) * 0.7
                x = np.stack([np.round(t.real), np.round(t.imag)], axis=1).astype(int)
            else:              # single tone
                k = rng.integers(n)
                ph = np.exp(2j * math.pi * k * np.arange(n) / n) * (1 << (win - 1)) * 0.6
                x = np.stack([np.round(ph.real), np.round(ph.imag)], axis=1).astype(int)
            xs = [(int(a), int(b)) for a, b in x]
            inverse = (f % 3 == 2)
            if model == "sdf":
                y = fft_fixed(xs, shifts, wint, inverse, wint - win)
            else:
                y = fft_mem_fixed(xs, shifts, wint, inverse, wint - win)
            for re, im in xs:
                fi.write(f"{hexs(re, 16)}{hexs(im, 16)}\n")
            for re, im in y:
                if model == "sdf":
                    fe.write(f"{hexs(re, wint)}{hexs(im, wint)}\n")
                else:   # one packed 2*wint-bit word per line (the memory FFT testbench reads 2*W-bit words)
                    fe.write(f"{hexs(((re & ((1 << wint) - 1)) << wint) | (im & ((1 << wint) - 1)), 2 * wint)}\n")
            # accuracy vs numpy
            xn = np.array([complex(a, b) for a, b in xs])
            ref = (np.fft.ifft(xn) * n if inverse else np.fft.fft(xn)) / (2.0 ** sum(shifts)) * (2.0 ** (wint - win))
            got = to_natural(y, logn)
            err = np.sum(np.abs(got - ref) ** 2)
            sig = np.sum(np.abs(ref) ** 2)
            sqnr = 10 * math.log10(sig / max(err, 1e-12))
            if kind in (0, 2):          # impulse/tone are tiny after 1/N scaling; judge noise-like inputs only
                worst_sqnr = min(worst_sqnr, sqnr)
    return worst_sqnr


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "vectors"))
    ap.add_argument("--tw-dir", default=os.path.join(os.path.dirname(__file__), "..", "..", "rtl", "fft", "twiddles"))
    ap.add_argument("--logn", type=int, default=6)
    ap.add_argument("--wint", type=int, default=20)
    ap.add_argument("--shifts", default="", help="comma list of per-stage shifts; default 1 for every stage")
    ap.add_argument("--frames", type=int, default=6)
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--model", choices=["sdf", "mem"], default="sdf", help="sdf: kbnn_fft_r22sdf (WINT=20); mem: kbnn_fft_mem (W=18)")
    args = ap.parse_args()
    if args.model == "mem" and args.wint == 20:
        args.wint = 18
    shifts = [int(v) for v in args.shifts.split(",")] if args.shifts else [1] * args.logn
    assert len(shifts) == args.logn
    os.makedirs(args.out, exist_ok=True)
    write_twiddles(args.tw_dir, 12)
    worst = gen_vectors(args.out, args.logn, shifts, args.wint, 16, args.frames, args.seed, args.model)
    print(f"fft[{args.model}] N={1 << args.logn} W={args.wint} shifts={shifts}: worst SQNR vs numpy = {worst:.1f} dB")
    if worst < 55.0:
        raise SystemExit("SQNR too low")


if __name__ == "__main__":
    main()
