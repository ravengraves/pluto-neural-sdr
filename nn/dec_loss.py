from __future__ import annotations

import math

import numpy as np

AMP_UNITS = {0: 5793 / 8192.0, 1: 2590 / 8192.0, 2: 1264 / 8192.0}   # unit amplitude A in constellation units (8192 = 1.0)
NBITS = {0: 2, 1: 4, 2: 6}
NMOD = 3
NLEV = 8
BIG = 1.0e4


def component_labels(mod: int) -> tuple[np.ndarray, np.ndarray]:
    """38.211 per-component labelling: odd levels and their (s, m, i) bits (-1 where the bit does not exist).
    QPSK: d = 1 - 2 b; 16-QAM: d = (1-2 b0)(2 - (1-2 b2)); 64-QAM: d = (1-2 b0)(4 - (1-2 b2)(2 - (1-2 b4)))."""
    lv, bits = [], []
    for s in (0, 1):
        sg = 1 - 2 * s
        if mod == 0:
            lv.append(sg); bits.append((s, -1, -1))
        elif mod == 1:
            for m in (0, 1):
                lv.append(sg * (2 - (1 - 2 * m))); bits.append((s, m, -1))
        else:
            for m in (0, 1):
                for i in (0, 1):
                    lv.append(sg * (4 - (1 - 2 * m) * (2 - (1 - 2 * i)))); bits.append((s, m, i))
    order = np.argsort(lv)
    return np.array(lv, dtype=np.float64)[order], np.array(bits, dtype=np.int64)[order]


def tables() -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Padded tables over the 3 modulations: LV [3, 8] levels (0 pad), VALID [3, 8], BITS [3, 8, 3] (0 pad),
    S [3, 3 bitpos, 2 value, 8] membership masks, NB [3, 3] bitpos exists."""
    LV = np.zeros((NMOD, NLEV)); VALID = np.zeros((NMOD, NLEV)); BITS = np.zeros((NMOD, NLEV, 3)); S = np.zeros((NMOD, 3, 2, NLEV)); NB = np.zeros((NMOD, 3))
    for m in range(NMOD):
        lv, bt = component_labels(m)
        n = len(lv)
        LV[m, :n] = lv; VALID[m, :n] = 1
        for j in range(3):
            if bt[0, j] < 0:
                continue
            NB[m, j] = 1
            BITS[m, :n, j] = bt[:, j]
            for v in (0, 1):
                S[m, j, v, :n] = (bt[:, j] == v)
    return LV, VALID, BITS, S, NB


LV, VALID, BITS, SMASK, NB = tables()


# ---------------------------------------------------------------- numpy side (metrics, verification)
def tx_bits(mod: int, x_units: np.ndarray) -> np.ndarray:
    """x [..., 2] in constellation units -> bits [..., 2, 3] (comp, bitpos) of the nearest constellation point (-1 absent)."""
    lv, bt = component_labels(mod)
    u = x_units / AMP_UNITS[mod]
    k = np.argmin(np.abs(u[..., None] - lv), axis=-1)
    return bt[k]


