#!/usr/bin/env python3
"""Golden helpers for the active subcarrier band and the sync symbol (docs/TDD.md, RTL kbnn_tx_grid / kbnn_chan_eq /
kbnn_re_mask / kbnn_modem_top TX gain), bit-exact with the RTL.

Band = mask of the 8 subcarrier groups of the RE mask (group g = used subcarriers u = 78 g .. 78 g + 77 at USED = 624),
contiguous; 0 or 0xFF = full width (the legacy behaviour, bit-exact).

  band_groups(band)                -> (g_lo, g_hi)
  band_u_range(band, used)         -> (u_lo, u_hi)        used-subcarrier range of the band
  band_k_range(band, used)         -> (k_lo, k_hi)        signed subcarrier (FFT bin) range, DC excluded
  band_comb_range(band, used)      -> (m_lo, m_hi)        equaliser comb range (comb m = pilot position u = 3 m)
  in_band_u(band, u, used)         -> bool                data / pilot RE u is transmitted
  sync_grid16(n, used, band)       -> list of N (re, im) s16 grid values of the sync symbol (natural k order): Gold QPSK
        (seed pilot_c_init(0), bits c(2u), c(2u+1) of used subcarrier u) x sqrt(2) = +-8192 on every even k != 0 of the band
        (the sync TS of docs/TDD.md section 2)
  tx_gain_q12(band, override=0)    -> TX gain Q4.12 (kbnn_modem_top: sqrt(8 / n_groups), 4096 = bypass)
  apply_tx_gain(x16, gain)         -> DAC samples after the gain stage (saturating, bit-exact)
  npil_band(band, l, used, fp)     -> RS pilots of symbol l inside the band (the noise estimator's pilot count)
  blocks_per_frame(mod, eblk, band, fp) -> complete LDPC code blocks per 14-symbol frame in the band
  (fp: an ofdm_golden.FrameParams for the pilot pattern; None = comb4 without TS)
The data REs of a narrow frame are the in-band REs of the (TX/RX) RE mask: tx_chain_golden.py --band, the equaliser restriction
is chan_eq_golden.ChanEq.process(..., band=...).
"""
from __future__ import annotations

import math

import numpy as np

FULL = 0xFF


def norm_band(band: int) -> int:
    band &= 0xFF
    return FULL if band == 0 else band


def band_groups(band: int) -> tuple[int, int]:
    band = norm_band(band)
    gs = [g for g in range(8) if (band >> g) & 1]
    return gs[0], gs[-1]


def band_u_range(band: int, used: int = 624) -> tuple[int, int]:
    gs = used // 8
    lo, hi = band_groups(band)
    return gs * lo, gs * hi + gs - 1


def u_to_k(u: int, used: int = 624) -> int:
    """signed subcarrier index of used subcarrier u (DC excluded)"""
    half = used // 2
    return u - half if u < half else u - half + 1


def band_k_range(band: int, used: int = 624) -> tuple[int, int]:
    u_lo, u_hi = band_u_range(band, used)
    return u_to_k(u_lo, used), u_to_k(u_hi, used)


def band_comb_range(band: int, used: int = 624) -> tuple[int, int]:
    ncomb = (used + 2) // 3
    if norm_band(band) == FULL:
        return 0, ncomb - 1
    gc = ncomb // 8
    lo, hi = band_groups(band)
    return gc * lo, gc * hi + gc - 1


def in_band_u(band: int, u: int, used: int = 624) -> bool:
    return (norm_band(band) >> (u // (used // 8))) & 1 == 1


SYNC_AMP = 8192                     # sqrt(2) x the pilot amplitude 5793: only half the subcarriers carry energy


def sync_known(u: int, used: int = 624) -> bool:
    """used subcarrier u is an even subcarrier k (a sync-symbol RE)"""
    return (u_to_k(u, used) & 1) == 0


def sync_grid16(n: int = 1024, used: int = 624, band: int = FULL) -> list[tuple[int, int]]:
    from ofdm_golden import gold_sequence, pilot_c_init    # noqa: E402
    bits = gold_sequence(pilot_c_init(0), 2 * used)
    grid = [(0, 0)] * n
    for u in range(used):
        if sync_known(u, used) and in_band_u(band, u, used):
            grid[u_to_k(u, used) % n] = (-SYNC_AMP if bits[2 * u] else SYNC_AMP, -SYNC_AMP if bits[2 * u + 1] else SYNC_AMP)
    return grid


GAIN_Q12 = {1: 11585, 2: 8192, 3: 6689, 4: 5793, 5: 5181, 6: 4730, 7: 4379, 8: 4096}


def tx_gain_q12(band: int, override: int = 0) -> int:
    if override:
        return override & 0xFFFF
    return GAIN_Q12[bin(norm_band(band)).count("1")]


def apply_tx_gain(x16: list[tuple[int, int]], gain: int) -> list[tuple[int, int]]:
    if gain == 4096:
        return list(x16)
    def g(v):
        y = (v * gain + 2048) >> 12
        return max(-32768, min(32767, y))
    return [(g(a), g(b)) for a, b in x16]


def _fp(fp):
    if fp is None:
        from ofdm_golden import FrameParams    # noqa: E402
        fp = FrameParams(10, 72, 624, [1] * 5 + [0] * 5)
    return fp


def npil_band(band: int, l: int, used: int = 624, fp=None) -> int:
    fp = _fp(fp)
    u_lo, u_hi = band_u_range(band, used)
    return sum(1 for u in range(u_lo, u_hi + 1) if fp.is_pilot(u, l))


def data_res(band: int = FULL, used: int = 624, fp=None) -> int:
    fp = _fp(fp)
    u_lo, u_hi = band_u_range(band, used)
    return sum(1 for l in range(1, 14) for u in range(u_lo, u_hi + 1) if not fp.is_pilot(u, l))


def blocks_per_frame(mod: int, eblk: int, band: int = FULL, used: int = 624, fp=None) -> int:
    """complete code blocks per 14-symbol frame (13 data symbols, pilots excluded) of the band"""
    return (data_res(band, used, fp) * {0: 2, 1: 4, 2: 6}[mod]) // (64 * eblk)


if __name__ == "__main__":
    import sys
    if len(sys.argv) == 5 and sys.argv[1] == "bpf":       # band_golden.py bpf MOD EBLK BAND_HEX -> blocks per frame
        print(blocks_per_frame(int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4], 16)))
        sys.exit(0)
    for b in (0xFF, 0x10, 0x08, 0x01, 0x80, 0x18):
        g = sync_grid16(band=b)
        print(f"band 0x{b:02x}: u {band_u_range(b)} k {band_k_range(b)} combs {band_comb_range(b)} sync tones {sum(1 for v in g if v != (0, 0))} "
              f"gain {tx_gain_q12(b)} pilots/sym {[npil_band(b, l) for l in range(1, 5)]}")
