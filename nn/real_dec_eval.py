"""Known transmitted payload reconstruction and constellation decisions."""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import h5py
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
P = os.path.join(HERE, "..")
sys.path[:0] = [os.path.join(P, "sim", "golden"), os.path.join(P, "ldpc_tables"), HERE]
import nr_ldpc  # noqa: E402
from chan_eq_golden import ChanEq  # noqa: E402
from fft_golden import bitrev, fft_mem_fixed  # noqa: E402
from mod_golden import AMP, BITS, gray_points, qam_map  # noqa: E402
from ofdm_golden import FrameParams, zadoff_chu, gold_sequence, tx_symbol_samples  # noqa: E402

from tx_chain_golden import segment_bits  # noqa: E402


LOGN, CP, USED, NSYM = 10, 72, 624, 14
N = 1 << LOGN
SYMLEN = N + CP
FRAME = NSYM * SYMLEN
SEG, CYCLIC_SEGS = 78, 2000
SIGMA2_BOARD = int(0.01 * (1 << 26))
W_SCALE_BOARD = int(256 / 0.01)
RX_TARGET_RMS = 4000.0
FP = FrameParams(LOGN, CP, USED, [1] * 5 + [0] * (LOGN - 5))


# ------------------------------------------------------------------------------------------------ TX reconstruction
def payload_for(seed: int) -> bytes:
    return np.random.default_rng(seed).integers(0, 256, SEG * CYCLIC_SEGS).astype(np.uint8).tobytes()


def coded_streams(payload: bytes, eblk: int) -> np.ndarray:
    """[CYCLIC_SEGS, E] coded bits of every 78-byte segment (first E bits of the BG2 Z=64 codeword), segment-aligned
    starts (diagnostics only: the framer starts consuming the cyclic DMA stream at an arbitrary byte, see segment_at)."""
    E = 64 * eblk
    out = np.zeros((CYCLIC_SEGS, E), dtype=np.uint8)
    for s in range(CYCLIC_SEGS):
        out[s] = nr_ldpc.encode(segment_bits(payload[SEG * s:SEG * (s + 1)]), 2, 64)[:E]
    return out


def segment_at(payload: bytes, start: int, eblk: int) -> np.ndarray:
    """coded bits of the segment whose 78 payload bytes begin at cyclic byte index `start`."""
    n = len(payload)
    seg = bytes(payload[(start + i) % n] for i in range(SEG))
    return nr_ldpc.encode(segment_bits(seg), 2, 64)[:64 * eblk]


def frame_bits_at(payload: bytes, start: int, nblk: int, eblk: int) -> np.ndarray:
    return np.concatenate([segment_at(payload, start + SEG * b, eblk) for b in range(nblk)])


def locate_frame(payload: bytes, hard: np.ndarray, votes: int = 8) -> tuple[int, int]:
    """Payload byte index at which the frame's first segment starts, from the systematic bits of its first block:
    transmitted block bits 0..511 are segment bytes 16..79 (info bits 2Z..), i.e. payload bytes 15..77 + CRC. Each
    4-byte window of the hard-decided bytes is looked up in the cyclic payload; the majority answer wins.
    Returns (start, agreeing windows); start < 0 when nothing agrees (the frame is not decodable this way)."""
    sysb = np.packbits(hard[:512].astype(np.uint8))              # 64 bytes, MSB first
    n = len(payload)
    cands: dict[int, int] = {}
    for j in range(0, 4 * votes, 4):
        if j + 4 > 60:
            break
        idx = payload.find(bytes(sysb[j:j + 4]))
        if idx >= 0:
            start = (idx - (16 + j) + 1) % n                       # segment byte s = payload byte s-1 (byte 0 is the header)
            cands[start] = cands.get(start, 0) + 1
    if not cands:
        return -1, 0
    start = max(cands, key=cands.get)
    return start, cands[start]


def data_slots() -> list[tuple[int, int]]:
    """(l, u) of every data RE of a frame in transmission order."""
    return [(l, u) for l in range(1, NSYM) for u in range(USED) if not FP.is_pilot(u, l % 14)]


def frame_bits(streams: np.ndarray, start: int, nblk: int) -> np.ndarray:
    return np.concatenate([streams[(start + b) % CYCLIC_SEGS] for b in range(nblk)])


def bits_to_x(mod: int, bits: np.ndarray) -> np.ndarray:
    m = BITS[mod]
    return np.array([qam_map(mod, [int(b) for b in bits[i:i + m]]) for i in range(0, len(bits) - m + 1, m)], dtype=np.int64)


def level_bits(mod: int) -> tuple[np.ndarray, np.ndarray]:
    """sorted odd levels of one axis and their (sign, mag, inner) bits."""
    pts = gray_points(mod)
    lv = np.array(sorted(pts), dtype=np.int64)
    return lv, np.array([pts[int(v)] for v in lv], dtype=np.uint8)


def hard_bits(mod: int, eq: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """nearest constellation point of eq [R, 2] -> (bits [R*m] in stream order, point [R, 2])."""
    lv, lb = level_bits(mod)
    m = BITS[mod]
    pts = lv * AMP[mod]
    qi = np.argmin(np.abs(eq[:, 0:1] - pts[None, :]), axis=1)
    qq = np.argmin(np.abs(eq[:, 1:2] - pts[None, :]), axis=1)
    bits = np.zeros((len(eq), m), dtype=np.uint8)
    bits[:, 0] = lb[qi, 0]; bits[:, 1] = lb[qq, 0]
    if m >= 4:
        bits[:, 2] = lb[qi, 1]; bits[:, 3] = lb[qq, 1]
    if m == 6:
        bits[:, 4] = lb[qi, 2]; bits[:, 5] = lb[qq, 2]
    return bits.reshape(-1), np.stack([pts[qi], pts[qq]], axis=1)


