#!/usr/bin/env python3
"""Bit-exact mirror of kbnn_chan_eq (+ kbnn_cordic_atan, kbnn_sincos, kbnn_recip) and test generator.

Generates NSYM symbols of a 10 MHz grid through a 3-tap channel with a per-symbol common phase drift
and AWGN, writes the symbol RAM contents (sim/vectors/chan_eq_sym.hex: NSYM*N words {Y_re,Y_im}) and
the expected equaliser outputs per symbol (chan_eq_exp.hex: USED lines {u, pilot, re, im, w} each),
and reports the equalised EVM of the data REs for the symbols after the table is full.
--band (asymmetric FDD narrow control band, band_golden.py): only the band's pilots are used and updated (process(band=...)),
the transmitted grid is zero outside the band (noise only there), EVM over the in-band data REs.
Pilot pattern (docs/TDD.md section 2, FrameParams(rs, ts)): comb4 / comb2 / comb1 RS, per-class ages and rotations, drift = angle / P;
TS symbols (sync TS = symbol 0 with ts[0], full TS = symbol 1 with ts[1]) fill the whole table from the smoothed LS of the known
REs (ts_estimate) and produce no drift / noise update; symbol 0 has no equaliser output. --rs / --ts select the pattern and
--frames > 0 makes the test stream whole frames (symbol 0 included) instead of NSYM data symbols.
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from ofdm_golden import FrameParams, gold_sequence  # noqa: E402
from recip_golden import recip  # noqa: E402
from band_golden import FULL, band_comb_range, in_band_u, npil_band, sync_known  # noqa: E402

ATAN_TURNS_Q32 = [536870912, 316933406, 167458907, 85004756, 42667331, 21354465, 10679838, 5340245,
                  2670163, 1335087, 667544, 333772, 166886, 83443, 41722, 20861, 10430]


def s(v: int, bits: int) -> int:
    """Wrap to signed `bits`."""
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


def sat(v: int, bits: int) -> int:
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return lo if v < lo else hi if v > hi else v


def cordic_atan(x: int, y: int, iters: int = 14, aw: int = 16, zw: int = 32, neg1c: bool = False) -> int:
    """Mirror of kbnn_cordic_atan (W large enough for x, y): angle in turns, signed aw bits.
    zw < 32: angle accumulator of zw bits, atan(2^-i) rounded to zw bits (parameter ZW)."""
    at = ATAN_TURNS_Q32 if zw == 32 else [(a + (1 << (31 - zw))) >> (32 - zw) for a in ATAN_TURNS_Q32]
    if x < 0:
        xs, ys, z = (~x, ~y, 1 << (zw - 1)) if neg1c else (-x, -y, 1 << (zw - 1))
    else:
        xs, ys, z = x, y, 0
    for i in range(iters):
        if ys >= 0:
            xs, ys, z = xs + (ys >> i), ys - (xs >> i), z + at[i]
        else:
            xs, ys, z = xs - (ys >> i), ys + (xs >> i), z - at[i]
    zr = z + (1 << (zw - aw - 1))
    return s((zr % (1 << zw)) >> (zw - aw), aw)


CORDIC_W, CORDIC_ZW = 18, 20      # chan_eq: block-normalised C, 18-bit CORDIC (NEG1C), 20-bit angle accumulator


def norm_c(cr: int, ci: int, with_n: bool = False):
    """Mirror of the S_ANG block normalisation: shift both left until one uses bit 41 (<= 42 shifts), take [42:25]."""
    cr, ci = s(cr, 43), s(ci, 43)
    n = 0
    lim = 1 << 41
    while n < 42 and -lim <= cr < lim and -lim <= ci < lim:
        cr, ci, n = cr * 2, ci * 2, n + 1
    return (cr >> 25, ci >> 25, n) if with_n else (cr >> 25, ci >> 25)


def cordic_mag(x: int, y: int, iters: int = 14, neg1c: bool = True) -> int:
    """Final x register of kbnn_cordic_atan (output `mag`): K * |(x, y)|, K = 1.6467602 for 14 iterations."""
    xs, ys = ((~x, ~y) if neg1c else (-x, -y)) if x < 0 else (x, y)
    for i in range(iters):
        if ys >= 0:
            xs, ys = xs + (ys >> i), ys - (xs >> i)
        else:
            xs, ys = xs - (ys >> i), ys + (xs >> i)
    return xs


NOISE_KINV = 159188          # round(2^18 / K), K = prod_{i<14} sqrt(1 + 2^-2i)


def noise_from_acc(noise_acc: int, npil: int = 52) -> float:
    """sigma2 estimate in register units (Q4.26 of |H|^2) from one noise_acc value: E residual = 2 sigma2 per pilot."""
    return noise_acc * 1024.0 / (2 * npil)


def noise_estimate(D: int, cr: int, ci: int) -> tuple[int, int]:
    """Mirror of the kbnn_chan_eq noise estimator: (noise_acc, sig_acc) from D = sum |ls|^2 + |h_old|^2 and C."""
    x, y, n = norm_c(cr, ci, with_n=True)
    mag = cordic_mag(x, y)
    ns = (mag * NOISE_KINV) >> (n + 2)
    noise = max(0, (D >> 10) - (ns & ((1 << 34) - 1)))
    return noise, D >> 11


def chan_eq_angle(cr: int, ci: int) -> int:
    x, y = norm_c(cr, ci)
    return cordic_atan(x, y, 14, 16, CORDIC_ZW, neg1c=True)


_QSIN = None


def qsin_table(lut_bits: int = 10) -> list[int]:
    global _QSIN
    if _QSIN is None:
        qn = 1 << lut_bits
        _QSIN = [int(math.sin(2 * math.pi * (i + 0.5) / (4 * qn)) * 32767.0 + 0.5) for i in range(qn)]
    return _QSIN


def sincos(angle16: int) -> tuple[int, int]:
    """Mirror of kbnn_sincos: (cos, sin) Q1.15 from a 16-bit turns angle."""
    a = angle16 & 0xFFFF
    quad = a >> 14
    frac = (a >> 4) & 1023
    t = qsin_table()
    s_lut = t[1023 - frac] if quad & 1 else t[frac]
    c_lut = t[frac] if quad & 1 else t[1023 - frac]
    sn = -s_lut if quad & 2 else s_lut
    cs = -c_lut if quad in (1, 2) else c_lut
    return cs, sn


def rot(h: tuple[int, int], R: tuple[int, int]) -> tuple[int, int]:
    hr, hi = h
    cr, ci = R
    return (sat((hr * cr - hi * ci + 16384) >> 15, 18), sat((hr * ci + hi * cr + 16384) >> 15, 18))


def ts_estimate(ls: list, kn: list, m: int) -> tuple[int, int] | None:
    """TS estimate of comb m from the LS values of the known REs u = 3m - 1, 3m, 3m + 1 (kn: known and in band)"""
    u0 = 3 * m
    def g(u):
        return (ls[u], True) if 0 <= u < len(ls) and kn[u] else ((0, 0), False)
    (a, ka), (b, kb), (c, kc) = g(u0 - 1), g(u0), g(u0 + 1)
    if ka and kb and kc:
        return ((a[0] + 2 * b[0] + c[0]) >> 2, (a[1] + 2 * b[1] + c[1]) >> 2)
    if kb:
        return b
    if ka and kc:
        return ((a[0] + c[0]) >> 1, (a[1] + c[1]) >> 1)
    return a if ka else c if kc else None


def interp(a: int, b: int, u3: int) -> int:
    if u3 == 0:
        return a
    t = 2 * a + b if u3 == 1 else a + 2 * b
    return sat((t * 21845 + 32768) >> 16, 18)


class ChanEq:
    def __init__(self, fp: FrameParams, sigma2: int, w_scale: int):
        self.fp = fp
        self.ncomb = (fp.used + 2) // 3
        self.h = [(0, 0)] * self.ncomb
        self.fill = 0
        self.sigma2 = sigma2
        self.w_scale = w_scale
        self.last_angle = 0
        self.drift = 0
        self.bse = [0, 0, 0, 0]       # rebase: common phase of each stale comb class (RTL bse[], turns Q16)
        self.stl = [False] * 4        # rebase: class still holds an entry from before the gap (RTL stl)
        self.c_hist = []
        self.noise_acc = 0           # RTL noise_acc / sig_acc registers (held between updates)
        self.sig_acc = 0
        self.noise_valid = False     # updated by the last process() call
        self.noise_exact = None      # float reference: min_theta sum |ls - e^(j theta) h_old|^2 >> 10 (no CORDIC/1/K rounding)

    def ts_pass(self, grid16, l: int, slot: int, band: int) -> None:
        """TS symbol: every in-band comb entry from the smoothed LS of the known REs (sync: even k at +-8192, >> 14; full TS: all REs)"""
        fp = self.fp
        m_lo, m_hi = band_comb_range(band, fp.used)
        bits = gold_sequence(((1 << 10) * (14 * slot + l + 1)) * 2 + 1, 2 * fp.used)
        amp, sh = (8192, 14) if l == 0 else (5793, 13)
        ls, kn = [], []
        for u in range(fp.used):
            yr, yi = grid16[fp.k_of_u[u]]
            pr = -amp if bits[2 * u] else amp
            pi = -amp if bits[2 * u + 1] else amp
            ls.append((sat((yr * pr + yi * pi) >> sh, 18), sat((yi * pr - yr * pi) >> sh, 18)))
            kn.append((sync_known(u, fp.used) if l == 0 else True) and in_band_u(band, u, fp.used))
        for m in range(m_lo, m_hi + 1):
            e = ts_estimate(ls, kn, m)
            if e is not None:
                self.h[m] = e
        self.fill = 4
        self.bse = [0, 0, 0, 0]
        self.stl = [False] * 4
        self.noise_valid = False

    def process(self, grid16: list[tuple[int, int]], l: int, slot: int, rebase: bool = False, band: int = FULL):
        """band: active subcarrier groups (kbnn_chan_eq band input): pilots outside combs m_lo..m_hi are ignored (no LS write, not in
        C / the noise estimate), and the last in-band comb is held for the two subcarriers above it.
        l = 0 (sync TS) or a full-TS symbol: ts_pass; symbol 0 returns no REs."""
        fp = self.fp
        m_lo, m_hi = band_comb_range(band, fp.used)
        self.noise_valid = False
        if l == 0 and not fp.is_ts(0):
            return []                                 # sync symbol without sync TS: not equalised (no state change)
        if fp.is_ts(l):
            self.ts_pass(grid16, l, slot, band)
            if l == 0:
                return []
            rebase = False
        pcls = [] if fp.is_full_ts(l) else fp.pilot_classes(l)
        P = fp.period
        sh_p = {4: 2, 2: 1, 1: 0}[P]
        c_init = ((1 << 10) * (14 * slot + l + 1)) * 2 + 1
        bits = gold_sequence(c_init, 2 * fp.used)
        lsnew = [(0, 0)] * self.ncomb
        C = [0, 0]
        D = 0
        for u in range(fp.used):
            if u % 3 != 0 or (u // 3) % 4 not in pcls:
                continue
            yr, yi = grid16[fp.k_of_u[u]]
            pr = -5793 if bits[2 * u] else 5793
            pi = -5793 if bits[2 * u + 1] else 5793
            ls = (sat((yr * pr + yi * pi) >> 13, 18), sat((yi * pr - yr * pi) >> 13, 18))
            m = u // 3
            if m < m_lo or m > m_hi:
                continue
            lsnew[m] = ls
            hr, hi = self.h[m]
            C[0] += ls[0] * hr + ls[1] * hi
            C[1] += ls[1] * hr - ls[0] * hi
            D += hr * hr + hi * hi + ls[0] * ls[0] + ls[1] * ls[1]
        self.noise_valid = False
        if self.fill >= 4 and pcls and fp.noise_ok(l):
            self.noise_acc, self.sig_acc = noise_estimate(D, C[0], C[1])
            self.noise_valid = True
            self.noise_exact = (D - 2 * math.hypot(C[0], C[1])) / 1024.0
        # drift estimate: the measured combs are four symbols old, so their phase lag is 4*d.
        # d_hat (turns, Q16) is smoothed with alpha = 1/4 and applied as rotation d_hat*age at read time.
        if self.fill >= 4 and pcls:
            ang = chan_eq_angle(C[0], C[1])
            self.c_hist.append((C[0], C[1], ang))
            self.last_angle = ang
            cls = pcls[0]                             # lowest refreshed class (comb2 refreshes c and c + 2 together)
            if rebase:                                # first data symbol after a gap: base angle of the stale classes, no drift update
                self.bse = [0 if c in pcls else ang for c in range(4)]
                self.stl = [c not in pcls for c in range(4)]
            else:
                if not self.stl[cls] and fp.drift_update(l):   # entries exactly P symbols old (not after a gap / a TS)
                    target = s(s(ang - self.bse[cls], 16) >> sh_p, 16)   # theta / P (corrected by this class's base)
                    self.drift = s(self.drift + ((target - self.drift) >> 2), 16)
                for c in pcls:
                    self.bse[c] = 0
                    self.stl[c] = False
        ages = [0 if fp.is_full_ts(l) else fp.class_age(c, l) for c in range(4)]
        R = [(32767, 0) if ages[c] == 0 else sincos(s(ages[c] * self.drift + self.bse[c], 16)) for c in range(4)]
        hcur = []
        for m in range(self.ncomb):
            if fp.is_full_ts(l):
                hcur.append(self.h[m])
            elif (m % 4) in pcls:
                if m_lo <= m <= m_hi:
                    hcur.append(lsnew[m])
                    self.h[m] = lsnew[m]             # only the pilot combs are written back
                else:
                    hcur.append(self.h[m])           # out-of-band pilot comb: the table entry as is (never updated)
            else:
                hcur.append(rot(self.h[m], R[m % 4]))
        out = []
        for u in range(fp.used):
            m, u3 = divmod(u, 3)
            # RTL comb pipeline: at the band's last comb m_hi the next-comb register holds (edge rule), so the first comb above the band
            # (out of band, dropped by the RX mask) is interpolated from entry m_hi towards m + 1
            a = hcur[m] if m != m_hi + 1 else hcur[m_hi]
            b = hcur[m + 1] if (m + 1 < self.ncomb and m != m_hi) else a
            H = (interp(a[0], b[0], u3), interp(a[1], b[1], u3))
            yr, yi = grid16[fp.k_of_u[u]]
            num = (yr * H[0] + yi * H[1], yi * H[0] - yr * H[1])
            mag = H[0] * H[0] + H[1] * H[1]
            den = (mag + self.sigma2 + 1) & ((1 << 36) - 1)
            mm, sh = recip(den)
            # hardware: top 25 bits of the numerator x 18-bit reciprocal mantissa (one DSP each)
            # (s > 27, i.e. |H|^2 + sigma2 + 1 < 256: the RTL shifts by 1 without rounding constant)
            rnd, shr = ((1 << (27 - sh)), 28 - sh) if sh <= 27 else (0, 1)
            xr = sat(((num[0] >> 11) * (mm >> 7) + rnd) >> shr, 16)
            xi = sat(((num[1] >> 11) * (mm >> 7) + rnd) >> shr, 16)
            w = min(65535, ((mag >> 18) * self.w_scale) >> 8)
            out.append((u, 1 if fp.is_pilot(u, l) else 0, xr, xi, w, H))
        if self.fill < 4:
            self.fill = min(4, self.fill + len(pcls))
        return out


def hexs(v: int, bits: int) -> str:
    return format(v & ((1 << bits) - 1), f"0{bits // 4}x")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "vectors"))
    ap.add_argument("--logn", type=int, default=10)
    ap.add_argument("--used", type=int, default=624)
    ap.add_argument("--nsym", type=int, default=10)
    ap.add_argument("--snr", type=float, default=22.0)
    ap.add_argument("--drift", type=float, default=0.012, help="common phase advance per symbol (turns)")
    ap.add_argument("--seed", type=int, default=21)
    ap.add_argument("--band", default="ff", help="active subcarrier groups (hex; ff = full width)")
    ap.add_argument("--rs", type=int, default=0, help="RS density 0 comb4, 1 comb2, 2 comb1 (the RTL: 0 / 1)")
    ap.add_argument("--ts", type=int, default=1, help="TS bits: 1 sync TS, 2 full TS on symbol 1 (the RTL: 1 only, v0x0007_2000)")
    ap.add_argument("--frames", type=int, default=0, help="> 0: whole frames (symbol 0 included), overrides --nsym")
    args = ap.parse_args()
    band = int(args.band, 16)
    rng = np.random.default_rng(args.seed)
    fp = FrameParams(args.logn, 72, args.used, [1] * 5 + [0] * (args.logn - 5), rs=args.rs, ts=args.ts)
    syms = [i % 14 for i in range(14 * args.frames)] if args.frames else [(i + 1) % 14 for i in range(args.nsym)]
    args.nsym = len(syms)
    n = fp.n
    # 3-tap channel (static) + per-symbol common phase drift + slow fading of tap 2
    taps = np.array([0.9, 0.0, 0.35 * np.exp(1j * 1.1), 0.0, 0.0, 0.0, 0.18 * np.exp(-1j * 0.4)])
    sigma2_lin = 10 ** (-args.snr / 10)
    sigma2_q = int(round(sigma2_lin * (1 << 26)))
    w_scale = int(round(min(65535, (1 / sigma2_lin) * 256)))
    eq = ChanEq(fp, sigma2_q, w_scale)
    from ofdm_golden import build_symbol_grid, grid_to_s16  # noqa: E402
    sym_lines, exp_lines, noise_lines = [], [], []
    evms = []
    for l, sym_in_frame in enumerate(syms):
        tx = build_symbol_grid(fp, sym_in_frame, rng)
        if band != FULL:
            for u in range(fp.used):
                if not in_band_u(band, u, fp.used):
                    tx[fp.k_of_u[u]] = 0
        taps_l = taps.copy()
        taps_l[2] *= (1.0 + 0.15 * math.sin(2 * math.pi * l / 9))
        H = np.fft.fft(np.concatenate([taps_l, np.zeros(n - len(taps_l))]))
        H = H * np.exp(2j * math.pi * args.drift * l)
        noise = math.sqrt(sigma2_lin / 2) * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
        used_k = np.zeros(n, dtype=bool); used_k[fp.k_of_u] = True
        y = tx * H + noise * ((np.abs(tx) > 0) | (used_k if band != FULL else False))
        y16 = [(int(np.clip(round(v.real * 8192), -32768, 32767)), int(np.clip(round(v.imag * 8192), -32768, 32767))) for v in y]
        for re, im in y16:
            sym_lines.append(f"{hexs(re, 16)}{hexs(im, 16)}")
        out = eq.process(y16, sym_in_frame % 14, 0, band=band)
        if eq.noise_valid:
            npil_last = npil_band(band, sym_in_frame % 14, fp.used, fp)
            noise_lines.append(f"{hexs(eq.noise_acc, 32)}{hexs(eq.sig_acc, 32)}")
        for (u, pil, xr, xi, w, Hh) in out:
            exp_lines.append(f"{hexs(u, 16)}{hexs(pil, 4)}{hexs(xr, 16)}{hexs(xi, 16)}{hexs(w, 16)}")
        err = [complex(xr, xi) / 8192 - tx[fp.k_of_u[u]] for (u, pil, xr, xi, w, Hh) in out if not pil and in_band_u(band, u, fp.used)]
        if l >= 4 and err:
            evms.append(20 * math.log10(math.sqrt(np.mean(np.abs(err) ** 2))))
    os.makedirs(args.out, exist_ok=True)
    open(os.path.join(args.out, "chan_eq_sym.hex"), "w").write("\n".join(sym_lines) + "\n")
    open(os.path.join(args.out, "chan_eq_exp.hex"), "w").write("\n".join(exp_lines) + "\n")
    open(os.path.join(args.out, "chan_eq_noise_exp.hex"), "w").write("\n".join(noise_lines) + "\n")
    open(os.path.join(args.out, "chan_eq_syml.hex"), "w").write("\n".join(f"{v:x}" for v in syms) + "\n")
    open(os.path.join(args.out, "chan_eq_meta.txt"), "w").write(f"nsym {args.nsym}\nsigma2 {sigma2_q}\nw_scale {w_scale}\n"
                                                                f"nout {len(exp_lines)}\nrs {args.rs}\nts {args.ts}\n")
    print(f"chan_eq golden: {args.nsym} symbols, sigma2_q {sigma2_q}, w_scale {w_scale}, "
          f"EVM after table fill: " + ", ".join(f"{e:.1f}" for e in evms) + " dB; last CPE angle "
          f"{eq.last_angle / 65536:.4f} turns (drift {args.drift}); noise estimate {len(noise_lines)} updates, last sigma2 "
          f"{noise_from_acc(eq.noise_acc, npil_last if noise_lines else 52) / (1 << 26):.5f} (true {sigma2_lin:.5f})")
    if evms and max(evms) > -(args.snr - 6):
        print("WARNING: equaliser EVM more than 6 dB worse than the SNR")


if __name__ == "__main__":
    main()
