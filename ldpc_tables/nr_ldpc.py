"""Pure Python + numpy reference implementation of 5G NR LDPC (3GPP TS 38.212 clause 5.3.2).

Tables come from nr_ldpc_bg.json (extracted from the spec by parse_38212.py).

Conventions
-----------
* Circulant I(P) is the Z x Z identity circularly shifted right by P columns:
  I(P)[r, c] = 1 iff c == (r + P) mod Z. Hence (I(P) @ x)[r] = x[(r + P) mod Z] = np.roll(x, -P).
* Full H-codeword is x = [c (K = kb*Z bits) ; w (m*Z parity bits)], H @ x = 0 mod 2,
  with K = 22Z (BG1) or 10Z (BG2), N_full = 68Z or 52Z.
* encode() returns the spec's d sequence (38.212 5.3.2, same as MATLAB nrLDPCEncode):
  N = 66Z (BG1) / 50Z (BG2) bits = x[2Z:], i.e. the first 2Z systematic bits are NOT part
  of d (they are never transmitted). Use encode_full() for the complete 68Z/52Z vector.
* Filler bits: input values of -1 are <NULL> fillers (MATLAB convention); they are encoded as
  0 and the corresponding systematic output positions are set back to -1.
* LLR sign: positive LLR means bit 0 (MATLAB nrLDPCDecode convention).
"""
import json
import os

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_TABLE_PATH = os.path.join(_HERE, 'nr_ldpc_bg.json')
_TABLES = None
_CACHE = {}


def _tables():
    global _TABLES
    if _TABLES is None:
        with open(_TABLE_PATH) as f:
            _TABLES = json.load(f)
    return _TABLES


def lifting_sets():
    """List of the 8 lifting-size sets (Table 5.3.2-1)."""
    t = _tables()['lifting_sets']
    return [t[str(i)] for i in range(8)]


def lifting_set_index(Z):
    """Lifting set index iLS (0..7) for lifting size Z (Table 5.3.2-1)."""
    for idx, s in enumerate(lifting_sets()):
        if Z in s:
            return idx
    raise ValueError(f'Z={Z} is not a valid NR LDPC lifting size')


def base_graph(bgn):
    """Base graph dict: rows, cols, kb, entries=[{i, j, V[8]}] (Tables 5.3.2-2 / 5.3.2-3)."""
    if bgn not in (1, 2):
        raise ValueError('bgn must be 1 or 2')
    return _tables()[f'base_graph_{bgn}']


def shift_matrix(bgn, Z):
    """rows x cols int array of circulant shifts P_ij = V_ij mod Z, -1 where there is no block."""
    bg = base_graph(bgn)
    ils = lifting_set_index(Z)
    P = -np.ones((bg['rows'], bg['cols']), dtype=np.int64)
    for e in bg['entries']:
        P[e['i'], e['j']] = e['V'][ils] % Z
    return P


def parity_check_matrix(bgn, Z):
    """Expanded binary parity-check matrix H (rows*Z x cols*Z) as numpy uint8."""
    P = shift_matrix(bgn, Z)
    m, n = P.shape
    H = np.zeros((m * Z, n * Z), dtype=np.uint8)
    r = np.arange(Z)
    for i, j in zip(*np.nonzero(P >= 0)):
        H[i * Z + r, j * Z + (r + P[i, j]) % Z] = 1
    return H


def _dims(bgn, Z):
    bg = base_graph(bgn)
    kb, m, n = bg['kb'], bg['rows'], bg['cols']
    return kb, m, n, kb * Z, n * Z  # kb, m, n, K, N_full


def _rot(x, P):
    """I(P) @ x for a Z-vector x (circulant times vector)."""
    return np.roll(x, -P)


def _plan(bgn, Z):
    """Precompute the encoding plan for (bgn, Z): the order in which the 4 core parity
    blocks are solved from the double-diagonal structure."""
    key = ('plan', bgn, Z)
    if key in _CACHE:
        return _CACHE[key]
    P = shift_matrix(bgn, Z)
    kb, m, n, K, N = _dims(bgn, Z)
    core = P[0:4, kb:kb + 4]  # 4x4 block of shifts (-1 = none)
    steps = []  # list of (kind, ...) executed in order

    # Step 1: sum of the four core rows. Shifts occurring an even number of times in a column
    # cancel over GF(2); the remainder must be a single circulant I(P) on one column.
    remain = []
    for k in range(4):
        shifts = [core[i, k] for i in range(4) if core[i, k] >= 0]
        for s in set(shifts):
            if shifts.count(s) % 2:
                remain.append((k, s))
    if len(remain) != 1:
        raise RuntimeError(f'unexpected core structure for bgn={bgn} Z={Z}: {remain}')
    k0, s0 = remain[0]
    steps.append(('sum', k0, s0))
    known = {k0}
    # Step 2: repeatedly find a core row with exactly one unknown parity block.
    while len(known) < 4:
        progressed = False
        for i in range(4):
            unknown = [k for k in range(4) if core[i, k] >= 0 and k not in known]
            if len(unknown) == 1:
                k = unknown[0]
                steps.append(('row', i, k, core[i, k]))
                known.add(k)
                progressed = True
                break
        if not progressed:
            raise RuntimeError(f'cannot back-substitute core for bgn={bgn} Z={Z}')
    # Diagonal entries of the remaining parity rows must be identity (shift 0).
    for i in range(4, m):
        if P[i, kb + i] != 0:
            raise RuntimeError(f'non-identity diagonal at row {i}: {P[i, kb + i]}')
    plan = (P, steps)
    _CACHE[key] = plan
    return plan


def _block_syndrome(P, i, x_blocks, cols):
    """sum over j in cols of I(P_ij) x_j (ignores j with P_ij < 0 or x_j is None)."""
    Z = len(next(b for b in x_blocks if b is not None))
    acc = np.zeros(Z, dtype=np.uint8)
    for j in cols:
        if P[i, j] >= 0 and x_blocks[j] is not None:
            acc ^= _rot(x_blocks[j], P[i, j])
    return acc


def encode_full(c_bits, bgn, Z):
    """Return the full H-codeword x = [c ; w] (length 68Z / 52Z) as uint8 (fillers encoded as 0)."""
    kb, m, n, K, N = _dims(bgn, Z)
    c = np.asarray(c_bits).reshape(-1)
    if c.size != K:
        raise ValueError(f'input must have K={K} bits for bgn={bgn}, Z={Z} (got {c.size})')
    c = np.where(c < 0, 0, c).astype(np.uint8) & 1
    P, steps = _plan(bgn, Z)
    x = [c[j * Z:(j + 1) * Z].copy() for j in range(kb)] + [None] * m
    info_cols = range(kb)
    lam = [_block_syndrome(P, i, x, info_cols) for i in range(4)]
    for st in steps:
        if st[0] == 'sum':
            _, k, s = st
            tot = lam[0] ^ lam[1] ^ lam[2] ^ lam[3]
            x[kb + k] = _rot(tot, (-s) % Z)  # I(s) p = tot  =>  p = I(-s) tot
        else:
            _, i, k, s = st
            rhs = lam[i] ^ _block_syndrome(P, i, x, range(kb, kb + 4))
            x[kb + k] = _rot(rhs, (-s) % Z)
    for i in range(4, m):
        # row i: sum_{j<kb+i} I(P_ij) x_j + I(0) p_i = 0
        x[kb + i] = _block_syndrome(P, i, x, range(kb + i))
    return np.concatenate(x).astype(np.uint8)


def encode(c_bits, bgn, Z):
    """38.212 5.3.2 LDPC encoding; output d of length N = 66Z (BG1) or 50Z (BG2), int8.

    d_k = c_{k+2Z} for k < K-2Z, then the parity bits. Matches MATLAB nrLDPCEncode(in, bgn):
    filler (-1) input bits are encoded as 0 and reported back as -1 in the systematic part.
    """
    kb, m, n, K, N = _dims(bgn, Z)
    c = np.asarray(c_bits).reshape(-1)
    x = encode_full(c, bgn, Z)
    d = x[2 * Z:].astype(np.int8)
    fill = np.nonzero(c < 0)[0]
    fill = fill[fill >= 2 * Z] - 2 * Z
    d[fill] = -1
    return d


def check_codeword(x_full, bgn, Z):
    """Return the number of unsatisfied parity checks of a full-length (68Z/52Z) codeword."""
    H = parity_check_matrix(bgn, Z)
    x = (np.asarray(x_full).reshape(-1) > 0).astype(np.int64)
    return int(np.count_nonzero((H.astype(np.int64) @ x) % 2))


def _edges(bgn, Z):
    """Edge lists of the expanded H, sorted by check row: (row, col, row_start_index)."""
    key = ('edges', bgn, Z)
    if key in _CACHE:
        return _CACHE[key]
    P = shift_matrix(bgn, Z)
    m, n = P.shape
    r = np.arange(Z)
    rows, cols = [], []
    for i, j in zip(*np.nonzero(P >= 0)):
        rows.append(i * Z + r)
        cols.append(j * Z + (r + P[i, j]) % Z)
    rows = np.concatenate(rows)
    cols = np.concatenate(cols)
    order = np.lexsort((cols, rows))
    rows, cols = rows[order], cols[order]
    starts = np.searchsorted(rows, np.arange(m * Z))
    _CACHE[key] = (rows, cols, starts, m * Z, n * Z)
    return _CACHE[key]


def decode_minsum(llr, bgn, Z, iters=10, norm=0.75, output='info'):
    """Normalized min-sum (flooding) decoder. Reference only.

    llr: length N = 66Z/50Z (spec d layout, first 2Z systematic bits punctured -> LLR 0)
         or the full 68Z/52Z vector. Positive LLR <=> bit 0.
    Returns hard bits (uint8): K info bits ('info') or the full 68Z/52Z vector ('full').
    """
    kb, m, n, K, Nf = _dims(bgn, Z)
    llr = np.asarray(llr, dtype=np.float64).reshape(-1)
    if llr.size == Nf - 2 * Z:
        llr = np.concatenate([np.zeros(2 * Z), llr])
    elif llr.size != Nf:
        raise ValueError(f'llr must have {Nf - 2 * Z} or {Nf} entries')
    rows, cols, starts, M, N = _edges(bgn, Z)
    E = rows.size
    c2v = np.zeros(E)
    hard = (llr < 0).astype(np.uint8)
    for _ in range(iters):
        # variable -> check
        total = llr + np.bincount(cols, weights=c2v, minlength=N)
        v2c = total[cols] - c2v
        mag = np.abs(v2c)
        neg = (v2c < 0).astype(np.int64)
        # per-row sign parity and two smallest magnitudes
        row_neg = np.add.reduceat(neg, starts)
        order = np.lexsort((mag, rows))
        srows = rows[order]
        smag = mag[order]
        # first and second position of each row in the sorted order
        min1 = smag[starts]
        deg = np.diff(np.append(starts, E))
        second_idx = starts + np.minimum(1, deg - 1)
        min2 = smag[second_idx]
        is_min = np.zeros(E, dtype=bool)
        is_min[order[starts]] = True
        ext_mag = np.where(is_min, min2[rows], min1[rows]) * norm
        ext_sign = 1.0 - 2.0 * ((row_neg[rows] - neg) & 1)
        c2v = ext_sign * ext_mag
        total = llr + np.bincount(cols, weights=c2v, minlength=N)
        hard = (total < 0).astype(np.uint8)
        # early termination on zero syndrome
        syn = np.bitwise_xor.reduceat(hard[cols], starts)
        if not syn.any():
            break
    return hard[:K] if output == 'info' else hard


if __name__ == '__main__':
    import sys
    rng = np.random.default_rng(0)
    for bgn in (1, 2):
        for Z in (2, 3, 5, 7, 9, 11, 13, 15, 32, 64, 96, 128, 384):
            kb, m, n, K, N = _dims(bgn, Z)
            c = rng.integers(0, 2, K)
            x = encode_full(c, bgn, Z)
            bad = check_codeword(x, bgn, Z)
            print(f'bgn={bgn} Z={Z} K={K} N_full={N} unsatisfied checks={bad}')
            if bad:
                sys.exit(1)
