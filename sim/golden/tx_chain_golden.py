#!/usr/bin/env python3
"""Golden for the TX chain (kbnn_tx_framer + kbnn_tx_grid): payload bytes -> grids of a frame.

Bit conventions (must match the RTL):
  segment = header byte (0 data / 1 idle) + 78 payload bytes + CRC-8 (poly 0x07, init 0, MSB-first); info bit j = bit (7 - j%8) of byte j//8;
  coded bits d[0..3199] = nr_ldpc.encode (columns 2..51); the first E = 64*e_blocks bits are sent;
  QAM symbol bits b0..b(m-1) are consecutive stream bits (b0 first); data REs are filled in u order over
  the non-pilot used subcarriers of every non-sync symbol; a frame starts a new code block (partial
  block at the end of a frame is dropped).
Band (--band): only the band's subcarrier groups carry pilots / data; the sync symbol is band_golden.sync_grid16 (Gold sync TS).
Pilot pattern --rs / --ts (docs/TDD.md section 2).
Writes sim/vectors/tx_chain_bytes.hex (payload), tx_chain_grid_exp.hex (N words {re,im} per symbol) and tx_chain_skip.hex (one
flag per word: 1 = a data RE beyond the last complete block, filled with idle-block bits by the RTL, not compared).
"""
from __future__ import annotations

import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "ldpc_tables"))
import nr_ldpc  # noqa: E402
from mod_golden import qam_map  # noqa: E402
from ofdm_golden import FrameParams, gold_sequence  # noqa: E402
from band_golden import in_band_u, sync_grid16  # noqa: E402

BITS = {0: 2, 1: 4, 2: 6}


def crc8(data: bytes, poly: int = 0x07, init: int = 0) -> int:
    c = init
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def segment_bits(payload: bytes, idle: bool = False) -> np.ndarray:
    body = bytes([1 if idle else 0]) + payload
    seg = body + bytes([crc8(body)])
    bits = []
    for b in seg:
        for j in range(8):
            bits.append((b >> (7 - j)) & 1)
    return np.array(bits, dtype=np.uint8)


def hexs(v: int, bits: int) -> str:
    return format(v & ((1 << bits) - 1), f"0{bits // 4}x")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "..", "vectors"))
    ap.add_argument("--logn", type=int, default=10)
    ap.add_argument("--used", type=int, default=624)
    ap.add_argument("--symbols", type=int, default=5, help="symbols in the test frame (symbol 0 = sync)")
    ap.add_argument("--mod", type=int, default=1)
    ap.add_argument("--e-blocks", type=int, default=20, help="E = 64*e_blocks coded bits per block")
    ap.add_argument("--seed", type=int, default=13)
    ap.add_argument("--mask", default="f" * 26, help="104-bit RE mask (hex): bit (l-1)*8 + u//78 = data RE of symbol l, group u//78 is used")
    ap.add_argument("--band", default="ff", help="active subcarrier groups (hex, contiguous; ff = full width)")
    ap.add_argument("--rs", type=int, default=0)
    ap.add_argument("--ts", type=int, default=1)    # the RTL sends the sync TS only (v0x0007_2000)
    args = ap.parse_args()
    band = int(args.band, 16)
    rng = np.random.default_rng(args.seed)
    fp = FrameParams(args.logn, 72, args.used, [1] * 5 + [0] * (args.logn - 5), rs=args.rs, ts=args.ts)
    n, used, m = fp.n, args.used, BITS[args.mod]
    E = 64 * args.e_blocks
    mask = int(args.mask, 16)
    def mask_ok(u, ll):
        return (mask >> ((ll - 1) * 8 + u // 78)) & 1 == 1 and in_band_u(band, u, used)
    # how many data REs in the frame -> number of complete code blocks
    data_res = 0
    for l in range(1, args.symbols):
        data_res += sum(1 for u in range(used) if not fp.is_pilot(u, l % 14) and mask_ok(u, l % 14))
    nblocks = (data_res * m) // E
    payload = rng.integers(0, 256, 78 * nblocks).astype(np.uint8).tobytes()
    stream = []
    for b in range(nblocks):
        info = segment_bits(payload[78 * b:78 * (b + 1)])
        d = nr_ldpc.encode(info, 2, 64)
        stream += [int(v) for v in d[:E]]
    # fill the frame grids
    pos = 0
    grids, skips = [], []
    for l in range(args.symbols):
        grid = [(0, 0)] * n
        skip = [0] * n
        if l == 0:
            grid = sync_grid16(n, used, band)
        else:
            ll = l % 14
            c_init = ((1 << 10) * (14 * 0 + ll + 1)) * 2 + 1
            pil = gold_sequence(c_init, 2 * used)
            for u in range(used):
                k = fp.k_of_u[u]
                if fp.is_pilot(u, ll):
                    if in_band_u(band, u, used):       # pilots outside the active band are not transmitted
                        grid[k] = (-5793 if pil[2 * u] else 5793, -5793 if pil[2 * u + 1] else 5793)
                elif not mask_ok(u, ll):
                    grid[k] = (0, 0)          # masked data RE: transmitted as zero, consumes no bits
                else:
                    if pos + m <= len(stream):
                        bits = stream[pos:pos + m]
                    else:
                        bits = [0] * m          # beyond the last complete block: the RTL sends idle blocks; not compared
                        skip[k] = 1
                    pos += m
                    grid[k] = qam_map(args.mod, bits)
        grids.append(grid)
        skips.append(skip)
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "tx_chain_bytes.hex"), "w") as fh:
        for b in payload:
            fh.write(f"{b:02x}\n")
    with open(os.path.join(args.out, "tx_chain_grid_exp.hex"), "w") as fh:
        for grid in grids:
            for re, im in grid:
                fh.write(f"{hexs(re, 16)}{hexs(im, 16)}\n")
    with open(os.path.join(args.out, "tx_chain_skip.hex"), "w") as fh:
        fh.write("".join(f"{v}\n" for sk in skips for v in sk))
    # REs covered by real payload (index of the first RE that is beyond the last complete block)
    with open(os.path.join(args.out, "tx_chain_meta.txt"), "w") as fh:
        fh.write(f"nblocks {nblocks}\nnbytes {len(payload)}\ndata_res {data_res}\nvalid_bits {nblocks * E}\n")
    print(f"tx_chain golden: {args.symbols} symbols, mod {args.mod}, E {E}: {nblocks} code blocks, {len(payload)} payload bytes, "
          f"{data_res} data REs ({nblocks * E} of {data_res * m} bit slots carry payload)")


if __name__ == "__main__":
    main()
