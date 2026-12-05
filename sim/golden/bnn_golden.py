#!/usr/bin/env python3
"""Bit-exact golden model of the kerasbnn integer semantics used by the FPGA engine.

Mirrors kerasbnn.c:
  * xnor dot:   dot = active - 2*popcount((a ^ w) & mask)
  * binarise:   bit = (scale_i8 * x_q + bias_i8 * 4096) >= 0          (x_q is Q12 int32)
  * affine:     v   = round_half_away(acc * alpha_q/4096 + bias_q/4096) * 4096  (Q12 int32)
                      -> for integer alpha/bias this is exactly acc*alpha_q + bias_q
  * quantise:   signed unit quantiser with `levels` (power of two in hardware):
                      clip(x, -4096, (levels-1)*4096//levels) then floor to step 4096//levels
  * int mac:    acc = sum(x_q * w_i16); round_div(acc, weight_divisor) + bias_q, clip

Also generates test vectors for the iverilog testbenches (hex files in sim/vectors).
"""
from __future__ import annotations

import argparse
import os
import random

FX_SHIFT = 12
FX_ONE = 1 << FX_SHIFT
INT32_MIN, INT32_MAX = -(1 << 31), (1 << 31) - 1


def popcount(x: int) -> int:
    return bin(x).count("1")


def xnor_dot(a: int, w: int, mask: int) -> int:
    return popcount(mask) - 2 * popcount((a ^ w) & mask)


def xnor_dot_segmented(a: int, w: int, mask: int, segw: int, nseg: int) -> list[int]:
    out = []
    m = (1 << segw) - 1
    for s in range(nseg):
        sh = s * segw
        out.append(xnor_dot((a >> sh) & m, (w >> sh) & m, (mask >> sh) & m))
    return out


def clip(x: int, lo: int, hi: int) -> int:
    return lo if x < lo else hi if x > hi else x


def floor_to_step(x: int, step: int) -> int:
    # kerasbnn.c kbnn_floor_to_step_i32: floor division toward -inf
    return (x // step) * step


def round_div(x: int, d: int) -> int:
    # kerasbnn.c kbnn_round_div_i64: round half away from zero
    if x >= 0:
        return (x + d // 2) // d
    return -((-x + d // 2) // d)


def binarize(x_q: int, scale_i8: int, bias_i8: int) -> int:
    return 1 if (scale_i8 * x_q + bias_i8 * FX_ONE) >= 0 else 0


def affine(acc: int, alpha_q: int, bias_q: int) -> int:
    # Exact integer form of kbnn_apply_xnor_affine_f32 for |values| well inside float range.
    return clip(acc * alpha_q + bias_q, INT32_MIN, INT32_MAX)


def quantize_signed_unit(x: int, levels: int) -> int:
    max_q = ((levels - 1) * FX_ONE) // levels
    step = FX_ONE // levels
    return floor_to_step(clip(x, -FX_ONE, max_q), step)


def finalize_int(acc: int, bias_q: int, weight_divisor: int) -> int:
    if weight_divisor > 1:
        acc = round_div(acc, weight_divisor)
    return clip(acc + bias_q, INT32_MIN // 2, INT32_MAX // 2)


def to_hex(x: int, bits: int) -> str:
    return format(x & ((1 << bits) - 1), f"0{bits // 4}x")


def gen_dot_vectors(out_dir: str, n: int, seed: int, vw: int = 512, segw: int = 32) -> None:
    rnd = random.Random(seed)
    nseg = vw // segw
    with open(os.path.join(out_dir, "xnor_dot_in.hex"), "w") as fi, \
         open(os.path.join(out_dir, "xnor_dot_exp.hex"), "w") as fe:
        for k in range(n):
            a = rnd.getrandbits(vw)
            w = rnd.getrandbits(vw)
            r = rnd.random()
            if r < 0.3:
                mask = (1 << vw) - 1
            elif r < 0.6:
                active = rnd.randrange(1, vw + 1)
                mask = (1 << active) - 1          # partial last chunk, like last_word_mask
            else:
                mask = rnd.getrandbits(vw)        # arbitrary pruning mask
            fi.write(f"{to_hex(a, vw)}\n{to_hex(w, vw)}\n{to_hex(mask, vw)}\n")
            segs = xnor_dot_segmented(a, w, mask, segw, nseg)
            total = xnor_dot(a, w, mask)
            # expected line: total (16 bit) then segments (8 bit each, msb = last segment)
            line = to_hex(total, 16) + "".join(to_hex(s, 8) for s in reversed(segs))
            fe.write(line + "\n")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "..", "vectors"))
    ap.add_argument("--count", type=int, default=256)
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    gen_dot_vectors(args.out, args.count, args.seed)
    print(f"wrote xnor_dot vectors to {args.out}")


if __name__ == "__main__":
    main()
