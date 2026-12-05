#!/usr/bin/env python3
"""Bit-exact mirror of kbnn_recip (block-RAM table + linear interpolation) plus vector generation."""
from __future__ import annotations

import argparse
import os
import random

_LUT = None


def lut() -> list[tuple[int, int]]:
    """(a, b) per entry: minimax-shifted chord of 2^59/x over [x0, x0 + 2^26) (mirror of the RTL initial block)."""
    global _LUT
    if _LUT is None:
        _LUT = []
        for i in range(512):
            x0 = (1 << 35) + (i << 26)
            f0 = ((1 << 59) + (x0 >> 1)) // x0
            x1 = x0 + (1 << 26)
            f1 = ((1 << 59) + (x1 >> 1)) // x1
            xm = x0 + (1 << 25)
            fm = ((1 << 59) + (xm >> 1)) // xm
            e2 = f0 + f1 - 2 * fm
            a = f0 - (e2 >> 2) + 64
            b = (f0 - f1 + 16) >> 5
            assert 0 < a < (1 << 25) and 0 <= b < (1 << 11)
            _LUT.append((a, b))
    return _LUT


def recip(d: int) -> tuple[int, int]:
    """Return (m, s): 1/d ~= m * 2**-(59 - s); m[6:0] = 0, m[24:7] ~= round(2^52 / (d << s))."""
    assert 0 < d < (1 << 36)
    lz = 36 - d.bit_length()
    dn = d << lz
    a, b = lut()[(dn >> 26) & 511]
    f = (dn >> 17) & 511
    p = 32 * a - b * (2 * f + 1)
    return (p >> 12) << 7, lz


def hexs(v: int, bits: int) -> str:
    return format(v & ((1 << bits) - 1), f"0{bits // 4}x")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "vectors"))
    ap.add_argument("--count", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=9)
    args = ap.parse_args()
    rnd = random.Random(args.seed)
    os.makedirs(args.out, exist_ok=True)
    worst = 0.0
    with open(os.path.join(args.out, "recip_in.hex"), "w") as fi, open(os.path.join(args.out, "recip_exp.hex"), "w") as fe:
        for n in range(args.count):
            bits = rnd.randrange(1, 37)
            d = rnd.randrange(1 << (bits - 1), 1 << bits) if bits > 1 else 1
            if n < 8:
                d = [1, 2, 3, (1 << 36) - 1, 1 << 35, (1 << 35) + 1, 12345678, 0xFFFFFFF][n]
            m, s = recip(d)
            fi.write(f"{hexs(d, 36)}\n")
            fe.write(f"{hexs(s, 8)}{hexs(m, 28)}\n")
            approx = m * 2.0 ** (-(59 - s))
            worst = max(worst, abs(approx * d - 1.0))
    print(f"recip golden: {args.count} vectors, worst relative error {worst:.2e}")


if __name__ == "__main__":
    main()
