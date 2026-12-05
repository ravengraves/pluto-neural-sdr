#!/usr/bin/env python3
"""Golden model for the CP-OFDM transmitter, the frame sync symbol and a baseband channel.

Frame conventions (see PLAN.md 1.3/1.4):
  N = 2^logn subcarriers at 15 kHz, CP samples per symbol, `used` active subcarriers centred on DC
  (DC itself unused), 14 symbols per slot. Symbol 0 of the frame is the sync symbol: a Zadoff-Chu
  root-25 length-63 sequence on even subcarriers only (two identical time-domain halves).
  Reference signals (docs/TDD.md section 2): FrameParams(rs, ts) -- RS comb4 / comb2 / comb1 scattered pilots, ts[0] the
  sync symbol is used as a TS (it is always the Gold sync below), ts[1] data symbol 1 is a full TS. rs = ts = 0 is the FDD
  comb (u mod 12 == 3 (l mod 4)). Sync symbol (TDD): Gold QPSK x sqrt(2) on the even subcarriers of the band
  (band_golden.sync_grid16). Data REs here are random QPSK (the coded chain comes in Phase 5).

TX fixed point: grid s16 with RMS 8192; IFFT uses the bit-exact fft_golden model with the TX shift
schedule; cp_insert rounds >> OUT_SHIFT to s16.
Outputs:
  ofdm_tx_grid.hex   grid writes (k, re, im) per symbol        ofdm_tx_exp.hex   expected s16 I/Q stream
  ofdm_rx_in.hex     channel output samples (s16 I/Q)           ofdm_rx_meta.txt  truth: start, cfo, snr ...
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from fft_golden import fft_fixed, bitrev  # noqa: E402

GRID_RMS = 8192.0


def hexs(v: int, bits: int) -> str:
    return format(int(v) & ((1 << bits) - 1), f"0{bits // 4}x")


def zadoff_chu(root: int, length: int) -> np.ndarray:
    n = np.arange(length)
    return np.exp(-1j * math.pi * root * n * (n + 1) / length)


def gold_sequence(c_init: int, length: int) -> np.ndarray:
    """3GPP 38.211 5.2.1 Gold sequence (Nc = 1600)."""
    nc = 1600
    x1 = np.zeros(nc + length + 31, dtype=int); x1[0] = 1
    x2 = np.array([(c_init >> i) & 1 for i in range(31)] + [0] * (nc + length), dtype=int)
    for n in range(nc + length):
        x1[n + 31] = (x1[n + 3] + x1[n]) % 2
        x2[n + 31] = (x2[n + 3] + x2[n + 2] + x2[n + 1] + x2[n]) % 2
    return (x1[nc:nc + length] + x2[nc:nc + length]) % 2


def pilot_c_init(l: int, slot: int = 0) -> int:
    """Gold seed of symbol l (pilots, full TS; l = 0: the sync symbol)"""
    return ((1 << 10) * (14 * slot + l + 1)) * 2 + 1


class FrameParams:
    def __init__(self, logn: int, cp: int, used: int, tx_shifts: list[int], out_shift: int = 4, wint: int = 20,
                 rs: int = 0, ts: int = 0):
        self.logn, self.n, self.cp, self.used = logn, 1 << logn, cp, used
        self.tx_shifts, self.out_shift, self.wint = tx_shifts, out_shift, wint
        self.rs, self.ts = rs, ts
        self.period = 4 >> rs                  # refresh period P of a comb class
        self.sym_len = self.n + cp
        # used subcarrier index u in [0, used) -> fft bin k (DC excluded, used must be even)
        half = used // 2
        self.k_of_u = np.array([(u - half) % self.n if u < half else (u - half + 1) for u in range(used)])

    def class_age(self, c: int, l: int) -> int:
        """symbols since class c (comb m with m mod 4 == c) was last written, at data symbol l (docs/TDD.md section 2)"""
        a = (l - c) % self.period
        if self.ts & 2:
            a = min(a, l - 1)
        elif self.ts & 1:
            a = min(a, l)
        return a

    def pilot_classes(self, l: int) -> list[int]:
        return [c for c in range(4) if self.class_age(c, l) == 0]

    def is_full_ts(self, l: int) -> bool:
        return bool(self.ts & 2) and l == 1

    def is_ts(self, l: int) -> bool:
        """the receiver estimates the whole table from symbol l (sync TS or full TS)"""
        return (l == 0 and bool(self.ts & 1)) or self.is_full_ts(l)

    def is_pilot(self, u: int, l: int) -> bool:
        if l == 0:
            return False
        if self.is_full_ts(l):
            return True
        return u % 3 == 0 and self.class_age((u // 3) % 4, l) == 0

    def drift_update(self, l: int) -> bool:
        """the overwritten entries of the RS symbol l are exactly P symbols old (drift / noise reference)"""
        return not ((self.ts & 2 and l <= self.period) or (self.ts & 1 and l < self.period))

    def noise_ok(self, l: int) -> bool:
        """noise estimate of RS symbol l (comb1: none, its pilots are 3 clocks apart, the estimator's squaring DSP needs 4)"""
        return self.rs != 2 and l >= self.period + 1 + (1 if self.ts & 2 else 0)


def build_symbol_grid(fp: FrameParams, sym_in_frame: int, rng: np.random.Generator, slot: int = 0):
    """Return complex grid (length N, natural k) with unit-RMS constellation points on used REs."""
    grid = np.zeros(fp.n, dtype=complex)
    l = sym_in_frame % 14
    if l == 0:
        from band_golden import sync_grid16    # noqa: E402
        return np.array([complex(re, im) / GRID_RMS for re, im in sync_grid16(fp.n, fp.used)])
    pilots = gold_sequence(pilot_c_init(l, slot), 2 * fp.used)
    for u in range(fp.used):
        k = fp.k_of_u[u]
        if fp.is_pilot(u, l):
            b0, b1 = pilots[2 * u], pilots[2 * u + 1]
            grid[k] = complex(1 - 2 * b0, 1 - 2 * b1) / math.sqrt(2)
        else:
            grid[k] = complex(rng.choice([-1, 1]), rng.choice([-1, 1])) / math.sqrt(2)
    return grid


def grid_to_s16(grid: np.ndarray) -> list[tuple[int, int]]:
    return [(int(round(v.real * GRID_RMS)), int(round(v.imag * GRID_RMS))) for v in grid]


def tx_symbol_samples(fp: FrameParams, grid16: list[tuple[int, int]]) -> list[tuple[int, int]]:
    """Bit-exact TX: fixed IFFT (bit-reversed out) -> natural order -> CP -> >> out_shift."""
    stream = fft_fixed(grid16, fp.tx_shifts, fp.wint, inverse=True, in_shift=fp.wint - 16)
    nat = [None] * fp.n
    for pos, v in enumerate(stream):
        nat[bitrev(pos, fp.logn)] = v
    half = 1 << (fp.out_shift - 1)
    def sc(v):
        r = (v + half) >> fp.out_shift
        return max(-32768, min(32767, r))
    out = [(sc(re), sc(im)) for re, im in nat]
    return out[fp.n - fp.cp:] + out


def apply_channel(x: np.ndarray, delay: int, cfo_sc: float, n: int, snr_db: float, taps: list[complex],
                  rng: np.random.Generator, pre_pad: int) -> np.ndarray:
    """delay samples of leading zeros, multipath taps (unit spacing), CFO in subcarrier units, AWGN."""
    y = np.zeros(len(x) + len(taps) - 1, dtype=complex)
    for i, t in enumerate(taps):
        y[i:i + len(x)] += t * x
    y = np.concatenate([np.zeros(pre_pad + delay), y])
    nn = np.arange(len(y))
    y = y * np.exp(2j * math.pi * cfo_sc * nn / n)
    sig_p = np.mean(np.abs(x) ** 2)
    noise_p = sig_p / (10 ** (snr_db / 10))
    y += math.sqrt(noise_p / 2) * (rng.standard_normal(len(y)) + 1j * rng.standard_normal(len(y)))
    return y


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "vectors"))
    ap.add_argument("--logn", type=int, default=10)
    ap.add_argument("--cp", type=int, default=72)
    ap.add_argument("--used", type=int, default=624)
    ap.add_argument("--symbols", type=int, default=6, help="symbols per frame to generate (>=2)")
    ap.add_argument("--frames", type=int, default=2)
    ap.add_argument("--snr", type=float, default=20.0)
    ap.add_argument("--cfo", type=float, default=0.23, help="carrier offset in subcarrier spacings")
    ap.add_argument("--delay", type=int, default=137)
    ap.add_argument("--taps", default="1.0,0,0,0.3j", help="comma list of complex taps at sample spacing")
    ap.add_argument("--seed", type=int, default=11)
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    n_shift1 = 5 if args.logn <= 10 else 6
    fp = FrameParams(args.logn, args.cp, args.used, [1] * n_shift1 + [0] * (args.logn - n_shift1))
    os.makedirs(args.out, exist_ok=True)

    tx_stream: list[tuple[int, int]] = []
    with open(os.path.join(args.out, "ofdm_tx_grid.hex"), "w") as fg:
        for f in range(args.frames):
            for s in range(args.symbols):
                grid = build_symbol_grid(fp, s, rng)
                g16 = grid_to_s16(grid)
                for k, (re, im) in enumerate(g16):
                    fg.write(f"{hexs(k, 16)}{hexs(re, 16)}{hexs(im, 16)}\n")
                tx_stream += tx_symbol_samples(fp, g16)
    with open(os.path.join(args.out, "ofdm_tx_exp.hex"), "w") as fe:
        for re, im in tx_stream:
            fe.write(f"{hexs(re, 16)}{hexs(im, 16)}\n")

    # channel
    taps = [complex(t) for t in args.taps.split(",")]
    x = np.array([complex(re, im) for re, im in tx_stream])
    pre_pad = 3 * fp.sym_len
    y = apply_channel(x, args.delay, args.cfo, fp.n, args.snr, taps, rng, pre_pad)
    y = np.concatenate([y, np.zeros(2 * fp.sym_len)])
    yi = np.clip(np.round(y.real), -32768, 32767).astype(int)
    yq = np.clip(np.round(y.imag), -32768, 32767).astype(int)
    with open(os.path.join(args.out, "ofdm_rx_in.hex"), "w") as fr:
        for a, b in zip(yi, yq):
            fr.write(f"{hexs(a, 16)}{hexs(b, 16)}\n")
    true_start = pre_pad + args.delay          # index of the first CP sample of frame 0 symbol 0
    with open(os.path.join(args.out, "ofdm_rx_meta.txt"), "w") as fm:
        fm.write(f"n {fp.n}\ncp {fp.cp}\nused {fp.used}\nsymbols {args.symbols}\nframes {args.frames}\n")
        fm.write(f"true_start {true_start}\nframe_len {args.symbols * fp.sym_len}\ncfo_sc {args.cfo}\n")
        fm.write(f"rx_len {len(yi)}\ntx_rms {np.sqrt(np.mean(np.abs(x)**2)):.1f}\n")
        fm.write(f"tx_peak {np.max(np.abs(x)):.0f}\n")
    # expected derotated/equalised grid is checked in Python from the RTL dump (see tb_ofdm_rx)
    print(f"ofdm golden: {len(tx_stream)} tx samples, rms {np.sqrt(np.mean(np.abs(x)**2)):.0f}, "
          f"peak {np.max(np.abs(x)):.0f}; rx {len(yi)} samples, true_start {true_start}, cfo {args.cfo} sc")


if __name__ == "__main__":
    main()
