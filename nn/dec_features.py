"""Hardware-unit features of the symbol-correction (DEC) network, spec pluto/docs/BNN_DEC_INTERFACE.md section 2.

Per (OFDM symbol l, subcarrier group g of 78 used subcarriers, 26 comb entries m = 26g + j) the receiver forms 81 signed
16-bit integers x_f; the training feature is phi_f(x_f). Both the training script and the engine export use these
descriptors (`DEC_FEATURE_SPEC`, evaluated by `kerasbnn.export_bnn_dense.phi_apply`), so the thermometer bits seen in
training are the bits the hardware computes.
"""
from __future__ import annotations

import numpy as np

USED, NCOMB, GROUPS = 624, 208, 8
GSC, GCOMB = USED // GROUPS, NCOMB // GROUPS      # 78 subcarriers, 26 comb entries per group
N_FEATURES = 2 * GCOMB + GCOMB + 3                # 81
FEATURE_SPEC_VERSION = 1


def _sat16(v):
    return np.clip(v, -32768, 32767)


# descriptor kinds understood by kerasbnn.export_bnn_dense.phi_apply:
#   {"kind": "div", "div": D}                 phi(x) = x / D
#   {"kind": "log1p_div", "mul": M, "div": D} phi(x) = log1p(x * M) / D
DEC_FEATURE_SPEC: list[dict] = (
    [{"kind": "div", "div": 32768.0, "name": f"table{j}_{'re' if d == 0 else 'im'}"} for j in range(GCOMB) for d in range(2)]
    + [{"kind": "div", "div": 3.0, "name": f"age{j}"} for j in range(GCOMB)]
    + [{"kind": "div", "div": 8192.0, "name": "drift"},
       {"kind": "div", "div": 7.0, "name": "group"},
       {"kind": "log1p_div", "mul": 16.0 / GSC, "div": 12.0, "name": "wsum"}]
)
assert len(DEC_FEATURE_SPEC) == N_FEATURES
# feature_spec_version 2 (optional, joint multi-modulation model): 82nd feature = modulation index 0/1/2, phi = x / 2
MOD_FEATURE = {"kind": "div", "div": 2.0, "name": "mod"}
DEC_FEATURE_SPEC_JOINT: list[dict] = DEC_FEATURE_SPEC + [MOD_FEATURE]


def hw_features(table: np.ndarray, w: np.ndarray, drift: int, sym_l: int, grp: int, mod: int | None = None) -> np.ndarray:
    """Integer features of one (symbol, group): table [NCOMB, 2] int (s18 comb table after this symbol's pass 1),
    w [USED] (Q8.8 reliability weights of every used subcarrier incl. pilots), drift (s16), sym_l = symbol index, grp 0..7."""
    c0, u0 = grp * GCOMB, grp * GSC
    tab = _sat16(np.asarray(table[c0:c0 + GCOMB], dtype=np.int64)).reshape(-1)
    ages = np.array([(sym_l - (c0 + j)) % 4 for j in range(GCOMB)], dtype=np.int64)
    wsum = min(32767, int(np.sum(np.asarray(w[u0:u0 + GSC], dtype=np.int64))) >> 4)
    tail = [int(drift), grp, wsum] + ([int(mod)] if mod is not None else [])
    x = np.concatenate([tab, ages, tail]).astype(np.int64)
    assert x.shape == (N_FEATURES + (mod is not None),) and np.all(x >= -32768) and np.all(x <= 32767)
    return x


# ---- proposed feature_spec_version 3 (unified multi-modulation experiments, agent_patches/unified/UNIFIED_REPORT.md)
# Compact set: 52 table + phase (replaces the 26 ages: age_j = (p - j) mod 4 with p = (l - 26 g) mod 4, so the ages are a
# function of p alone) + drift + group + wsum (+ optional modulation features). x = 2p - 3 in {-3,-1,1,3}, phi = x/4 gives
# four distinct thermometer codes; group x = 2g - 7, phi = x/8.75 (5 codes instead of 3 for x = g, phi = g/7).
# Modulation codes: "index" x = mod, phi = x/2 (v2 coding); "spread" x = 2 mod - 2, phi = x/2.5 (codes 0000/1100/1111);
# "onehot" 3 features x = +1 if mod == m else -1, phi = x (codes 0000/1111). Each repeated mod_rep times.
# Reliability feature (f 55): rel="wsum" = v1 wsum (depends on the host's W_SCALE); rel="h2" = channel energy
# x = min(32767, (sum over the 78 REs of (|H|^2 >> 18)) >> H2_SHIFT), |H| = the equaliser's s18 Q2.13 estimate per RE,
# independent of W_SCALE; phi = (log1p(x / 1248) - 2.0) / 0.91 puts the L=4 thresholds at x = 4.1k / 6.5k / 9.6k / 14.8k
# (p10..p90 of the board-matched simulation; |H| = 1 everywhere gives x = 4992).
H2_SHIFT = 2
H2_SPEC = {"kind": "log1p_affine", "mul": 1.0 / 1248.0, "sub": 2.0, "div": 0.91, "name": "h2sum"}


def h2sum(h_est: np.ndarray, grp: int) -> int:
    """h_est [USED, 2] s18 per-RE channel estimate of one symbol -> x = min(32767, sum_group(|H|^2 >> 18) >> H2_SHIFT)."""
    h = np.asarray(h_est[grp * GSC:(grp + 1) * GSC], dtype=np.int64)
    return int(min(32767, int(np.sum((h[:, 0] ** 2 + h[:, 1] ** 2) >> 18)) >> H2_SHIFT))


# Block floating of the 52 table words of a group (final v3, docs/BNN_DEC_INTERFACE.md section 8):
# t = sat16(table s18); mx = max |t|; k = 0 if mx >= 16384, 15 if mx == 0, else min(15, 14 - floor(log2 mx));
# words = t << k (no overflow: mx << k <= 32767 for k > 0); exponent feature x = k, phi = (k - 4) / 5.
EXP_SPEC = {"kind": "affine", "sub": 4.0, "div": 5.0, "name": "table_exp"}
# On-chip SNR (kbnn_chan_eq RX_SIG / RX_NOISE of the symbol): x = clamp(floor(log2(sig_acc + 1)) - floor(log2(noise_acc + 1)), -16, 31)
SNR_SPEC = {"kind": "affine", "sub": 5.0, "div": 5.0, "name": "snr_log2"}   # thresholds x >= 2, 4, 6, 8 (sim range 1..10)
# DECTRAIN: thresholds x >= 3, 5, 7, 9 (one step higher: separates the 20-30 dB range where the 64-QAM head must switch off)
SNR6_SPEC = {"kind": "affine", "sub": 6.0, "div": 5.0, "name": "snr_log2_s6"}


# "snr_off": the x_snr word stays in the layout (the wrapper writes it) but the image ignores it: phi >> 1 for every
# int16 x, so the thermometer bits are constant 1 in training and the exporter derives TH = -32768 for all levels.
SNR_OFF_SPEC = {"kind": "affine", "sub": -1.0e6, "div": 1.0, "name": "snr_log2_unused"}


def block_float(t52: np.ndarray) -> tuple[np.ndarray, int]:
    t = np.clip(np.asarray(t52, dtype=np.int64), -32768, 32767)
    mx = int(np.max(np.abs(t))) if t.size else 0
    if mx >= 16384:
        k = 0
    elif mx == 0:
        k = 15
    else:
        k = min(15, 14 - (mx.bit_length() - 1))
    return t << k, k


def snr_x(noise_acc: int, sig_acc: int) -> int:
    return int(min(31, max(-16, (int(sig_acc) + 1).bit_length() - 1 - ((int(noise_acc) + 1).bit_length() - 1))))


def dec_feature_spec_v3(phase_rep: int = 1, mod_code: str = "none", mod_rep: int = 1, rel: str = "wsum", bf: bool = False) -> list[dict]:
    spec = [dict(d) for d in DEC_FEATURE_SPEC[:2 * GCOMB]]
    if bf:
        spec.append(dict(EXP_SPEC))
    spec += [{"kind": "div", "div": 4.0, "name": f"phase{r}"} for r in range(phase_rep)]
    spec += [{"kind": "div", "div": 8192.0, "name": "drift"}, {"kind": "div", "div": 8.75, "name": "group2"}]
    if rel == "h2":
        spec.append(dict(H2_SPEC))
    elif rel == "snr":
        spec.append(dict(SNR_SPEC))
    elif rel == "snr6":
        spec.append(dict(SNR6_SPEC))
    elif rel == "snr_off":
        spec.append(dict(SNR_OFF_SPEC))
    elif rel == "wsum":
        spec.append({"kind": "log1p_div", "mul": 16.0 / GSC, "div": 12.0, "name": "wsum"})
    elif rel != "none":
        raise ValueError(rel)
    for r in range(mod_rep if mod_code != "none" else 0):
        if mod_code == "index":
            spec.append({"kind": "div", "div": 2.0, "name": f"mod{r}"})
        elif mod_code == "spread":
            spec.append({"kind": "div", "div": 2.5, "name": f"modsp{r}"})
        elif mod_code == "onehot":
            spec += [{"kind": "div", "div": 1.0, "name": f"is_mod{m}_{r}"} for m in range(3)]
        else:
            raise ValueError(mod_code)
    return spec


def class_age(c: int, l: int, rs: int = 0, ts: int = 0) -> int:
    """symbols since comb class c was last written at data symbol l under the pilot pattern (docs/TDD.md section 2)"""
    a = (l - c) % (4 >> rs)
    if ts & 2:
        a = min(a, l - 1)
    elif ts & 1:
        a = min(a, l)
    return a


def age_words(sym_l: int, grp: int, rs: int = 0, ts: int = 0) -> list[int]:
    """feature spec v4 (docs/BNN_DEC_INTERFACE.md section 9): 2 age - 3 of the classes c_j = (26 g + j) mod 4, j = 0..3"""
    return [2 * class_age((GCOMB * grp + j) % 4, sym_l, rs, ts) - 3 for j in range(4)]


def dec_feature_spec_v4(rel: str = "snr_off") -> list[dict]:
    """v4: the v3 layout (bf, one modulation one-hot) with f53 = age(c0) and f60..f62 = age(c1..c3) instead of the second one-hot"""
    spec = dec_feature_spec_v3(1, "onehot", 1, rel, True)
    spec[2 * GCOMB + 1]["name"] = "age0"
    return spec + [{"kind": "div", "div": 4.0, "name": f"age{j}"} for j in (1, 2, 3)]


def v3_features(cfg: dict, table: np.ndarray, w: np.ndarray, drift: int, sym_l: int, grp: int, mod: int, h_est=None,
                noise_acc=None, sig_acc=None, rs: int = 0, ts: int = 0, ages=None) -> np.ndarray:
    """All v3 / v4 integer features of one (symbol, group) from the raw per-symbol arrays; cfg = the run's v3 dict
    (phase_rep, mod_code, mod_rep, rel = wsum|h2|snr|none, bf; ages = True: feature spec v4, the class ages from `ages` (the
    dataset's per-symbol age[4], gen_dataset_tdd) or else from the pilot pattern rs / ts)."""
    x81 = hw_features(table, w, drift, sym_l, grp)
    rel = cfg.get("rel", "wsum")
    rel_x = {"wsum": None, "none": None, "h2": (lambda: h2sum(h_est, grp)), "snr": (lambda: snr_x(noise_acc, sig_acc)),
             "snr6": (lambda: snr_x(noise_acc, sig_acc)),
             "snr_off": (lambda: snr_x(noise_acc, sig_acc))}[rel]
    x = hw_features_v3(x81, sym_l, grp, mod, cfg["phase_rep"], cfg["mod_code"], cfg["mod_rep"], rel_x() if rel_x else None,
                       bf=bool(cfg.get("bf", False)), drop_rel=rel == "none")
    if cfg.get("ages"):
        ag = age_words(sym_l, grp, rs, ts) if ages is None else [2 * int(ages[(GCOMB * grp + j) % 4]) - 3 for j in range(4)]
        x[2 * GCOMB + 1] = ag[0]
        x = np.concatenate([x, np.array(ag[1:], dtype=np.int64)])
    return x


def hw_features_v3(x81: np.ndarray, sym_l: int, grp: int, mod: int, phase_rep: int = 1, mod_code: str = "none", mod_rep: int = 1,
                   rel_x: int | None = None, bf: bool = False, drop_rel: bool = False) -> np.ndarray:
    """Integer v3 features from the v1 integers x81 (hw_features without mod); rel_x replaces wsum (e.g. h2sum());
    bf: block-floating table words + exponent; drop_rel: no reliability feature."""
    p = (sym_l - GCOMB * grp) % 4
    tab = list(x81[:2 * GCOMB])
    if bf:
        words, k = block_float(np.asarray(tab))
        tab = list(words) + [k]
    x = tab + [2 * p - 3] * phase_rep + [int(x81[78]), 2 * grp - 7]
    if not drop_rel:
        x.append(int(x81[80]) if rel_x is None else int(rel_x))
    for _ in range(mod_rep if mod_code != "none" else 0):
        if mod_code == "index":
            x.append(mod)
        elif mod_code == "spread":
            x.append(2 * mod - 2)
        else:
            x += [1 if mod == m else -1 for m in range(3)]
    return np.array(x, dtype=np.int64)


# cell grid of the correction table (train_dec_bnn.cell_of for integer equalised values, grid +-1.4 * 8192)
GRID = 8
CELL_THRESHOLDS = np.array([-8601, -5734, -2867, 0, 2868, 5735, 8602], dtype=np.int64)


def cell_index(eq_int: np.ndarray) -> np.ndarray:
    """eq_int [..., 2] integer equalised (re, im) -> cell 0..63 = 8 * q(re) + q(im), q = #thresholds <= v."""
    v = np.asarray(eq_int, dtype=np.int64)
    q = np.sum(v[..., None] >= CELL_THRESHOLDS, axis=-1)
    return q[..., 0] * GRID + q[..., 1]
