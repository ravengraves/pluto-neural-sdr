#!/usr/bin/env python3
"""Board tests for the kbnn modem (needs the kbnn bitstream on the Pluto and pyadi-iio on the host).

  python host/pluto_modem_test.py radio            # set LO 915 MHz, 7.68 MSPS, gains; print state
  python host/pluto_modem_test.py ramp             # mode 3: RX ramp through the DMA -> checks continuity
  python host/pluto_modem_test.py loopback --mod 1 --eblk 20 --seconds 10
                                                   # mode 1: send random payload bytes, count received
                                                   # bytes/blocks, report goodput and block error rate
  python host/pluto_modem_test.py record --seconds 2 --out ~/data/rx_raw.h5
                                                   # mode 2: TX modem + raw ADC capture (training data)
  python host/pluto_modem_test.py loopback --band 0x18 --rs 1 --mod 0 --eblk 14
                                                   # narrow band (TX and RX) with the comb2 pilot pattern
  python host/pluto_modem_test.py ensm --ensm fdd_indep   # AD9361 driver ENSM mode for the modem's pins (off: SPI fdd)
Single board = TDD role 0 (continuous: no slots, TX / RX always); the TDD link is host/pluto_link_test.py.
The payload goes through the stock TX DMA (one 32-bit sample slot = 4 payload bytes); decoded bytes
come back through the stock RX DMA the same way. Register access uses ssh+devmem (host/pluto_regs.py).
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pluto_regs import Pluto, BNN_VERSION, TDD_VERSION, FEAT_TRK, FEAT_REP, FEAT_SLOT_RX, FEAT_AGC, is_tdd, decode_tdd_stat, decode_uloff  # noqa: E402

from pluto_regs import REGS as REG  # noqa: E402
BASE = 0x43C00000


def reg_rd(p: Pluto, name: str) -> int:
    return p.read(BASE + 4 * REG[name])


def reg_wr(p: Pluto, name: str, v: int) -> None:
    p.write(BASE + 4 * REG[name], v)


def open_radio(ip: str, fs: float, lo: float, tx_gain: float, rx_gain):
    import adi
    sdr = adi.Pluto(f"ip:{ip}")
    sdr.sample_rate = int(fs)
    sdr.rx_rf_bandwidth = int(fs * 0.8)
    sdr.tx_rf_bandwidth = int(fs * 0.8)
    sdr.rx_lo = int(lo)
    sdr.tx_lo = int(lo)
    sdr.tx_hardwaregain_chan0 = tx_gain
    if rx_gain == "auto":
        sdr.gain_control_mode_chan0 = "slow_attack"
    else:
        sdr.gain_control_mode_chan0 = "manual"
        sdr.rx_hardwaregain_chan0 = 30.0 if rx_gain == "cal" else float(rx_gain)   # "cal": calibrate_rx_gain() sets it later
    return sdr


RX_TARGET_RMS = 4000.0     # RX sample RMS (after the digital shift) the modem fixed point was sized for (sim RX vectors: rms ~5200, peak ~19k of s16)
W_SCALE_DEFAULT = int(256 / 0.01)
SIGMA2_DEFAULT = int(0.01 * (1 << 26))

# --- equaliser noise constant from the on-chip estimate (registers 47 RX_NOISE / 48 RX_SIG, rtl/ofdm/kbnn_chan_eq.v header).
# Per RS symbol (comb4: data symbols 5..13) the equaliser forms, over its NPIL pilots (52 comb4 / 104 comb2 full width; npil_for()), the residual of each LS estimate against the comb-table
# entry it replaces (P symbols older, best common rotation): RX_NOISE = sum |ls - e^(j theta) h_old|^2 >> 10 and
# RX_SIG = sum (|ls|^2 + |h_old|^2) >> 11, in Q26 units (H is Q2.13). Both looks carry the noise, so per pilot
#   E residual = 2 sigma2 + channel change  ->  sigma2_q (register 12, Q4.26 of |H|^2) = RX_NOISE * 1024 / (2 * NPIL)
#   mean |H|^2 (Q26) = RX_SIG * 2048 / (2 * NPIL) - sigma2_q,   SNR = |H|^2 / sigma2_q,   sigma2 = sigma2_q / 2^26 (linear)
# The estimate also contains whatever else is not common to the pilot and its P-symbol-old table entry: channel change
# beyond a common phase (Doppler) and ISI from a late FFT window (sync timing) - effective noise for the equaliser as well.
#
# W_SCALE (LLR reliability) is NOT 256 / sigma2: the weight is w = (|H|^2_q >> 18) * w_scale >> 8 = |H|^2 * w_scale and
# kbnn_llr_demap gives LLR = L * w / 2 (L = max-log distance difference in units of the constellation amplitude A), i.e.
#   LLR_int = c * LLR_nat,  c = w_scale * sigma2 / (2 A^2),  A^2 = 1/2 (QPSK), 1/10 (16-QAM), 1/42 (64-QAM).
# The 6-bit decoder input saturates at 31, so c must be a few LSB per nat: W_SCALE = 2 A^2 c / sigma2 with c = LLR_PER_NAT
# (4; link sims: 16-QAM at 10 / 12 dB decodes 34/40 segments for c = 2..10 and 16-22/40 for c >= 25 - the fixed 256/0.01
# pair is c ~ 1000, i.e. hard decisions). SIGMA2 itself (the MMSE constant) is set to the estimate (best EVM; neutral for
# decoding in the link sims).
NPIL = 52                        # comb4 full width (npil_for(band, rs, ts) for the pattern; comb1 has no noise estimate)
SIGMA2_MIN = 1e-3                # 30 dB: estimator spread / quantisation below that
SIGMA2_MAX = 4.0                 # -6 dB: below that nothing decodes
LLR_PER_NAT = 4.0
A2 = {0: 0.5, 1: 0.1, 2: 1.0 / 42, 3: 1.0 / 42}  # constellation amplitude^2 per MCS mod (5793 / 2590 / 1264 of 8192)


def noise_regs_for(sigma2: float, mod: int = 1, llr_per_nat: float = LLR_PER_NAT) -> tuple[int, int]:
    """(SIGMA2 register value Q4.26, W_SCALE[15:0]) for a linear noise variance in units of |H|^2 and the MCS modulation."""
    s2 = min(SIGMA2_MAX, max(SIGMA2_MIN, float(sigma2)))
    ws = 2.0 * A2[mod & 3] * llr_per_nat / s2
    return int(round(s2 * (1 << 26))), int(min(65535, max(1, round(ws))))


def read_noise(p: Pluto, reads: int = 8) -> list[tuple[int, int]]:
    """`reads` (RX_NOISE, RX_SIG) pairs. ssh: one devmem command line (each devmem is a new process, ~1 ms apart, so the
    reads land on different symbols); kbnn_ctl daemon: one batch per pair with a few ms in between."""
    a_n, a_s = BASE + 4 * REG["RX_NOISE"], BASE + 4 * REG["RX_SIG"]
    if getattr(p, "ctl", None) is not None:
        out = []
        for _ in range(reads):
            n, s = p.ctl.reg_get_many([a_n, a_s]); out.append((n, s)); time.sleep(0.004)
        return out
    txt = p.sh("; ".join(f"devmem 0x{a_n:08x}; devmem 0x{a_s:08x}" for _ in range(reads)))
    v = [int(t, 16) for t in txt.split()]
    return list(zip(v[0::2], v[1::2]))


def read_peer_noise(p: Pluto, reads: int = 64, sample_rate: float = 7.68e6) -> list[tuple[int, int, int]]:
    """Tag noise pairs after a received slot has remained stable for seven symbols.

    ULOFF changes near the sync symbol, before that frame's data pilots replace
    RX_NOISE/RX_SIG. Wait for those pilots rather than using optional debug
    registers (which read zero in production images). At 7.68 MS/s the pipeline
    reaches the data pilots within seven symbols of the sync measurement. The
    settling window and polling interval scale with sample_rate. Consecutive
    frames from the same slot may reuse the previous estimate safely.
    """
    if sample_rate <= 0:
        raise ValueError("sample_rate must be positive")
    settle = 7 * SYM / sample_rate
    addresses = [BASE + 4 * REG[name] for name in ("TDD_ULOFF", "RX_NOISE", "RX_SIG", "TDD_ULOFF")]
    command = "; ".join(f"devmem 0x{a:08x}" for a in addresses)
    out = []
    peer = None
    since = 0.0
    for _ in range(reads):
        if getattr(p, "ctl", None) is not None:
            before, noise, signal, after = p.ctl.reg_get_many(addresses)
        else:
            before, noise, signal, after = [int(t, 16) for t in p.sh(command).split()]
        now = time.monotonic()
        first_slot, last_slot = before >> 16 & 31, after >> 16 & 31
        if not (before & after & (1 << 31)):
            peer = None
        elif first_slot != last_slot:
            peer, since = last_slot, now
        elif peer != first_slot:
            peer, since = first_slot, now
        elif now - since >= settle:
            out.append((peer, noise, signal))
        time.sleep(settle)
    return out


def estimate_peer_sigma2(samples: list[tuple[int, int, int]], npil: float = NPIL) -> dict | None:
    """Use the noisiest supported receive slot, with the ordinary outlier filter applied inside each slot.

    A single high-noise read must not change the decoder settings; a weak peer needs at least two usable reads.
    Plausibility checks apply per slot, so a corrupt peer estimate cannot hide the other peers' valid measurements.
    """
    peers = {}
    for peer, noise, signal in samples:
        peers.setdefault(peer, []).append((noise, signal))
    estimates = []
    for peer, pairs in peers.items():
        est = estimate_sigma2(pairs, npil)
        if (est is not None and est["n"] >= 2 and est["sigma2"] <= SIGMA2_MAX
                and H2_RANGE[0] <= est["h2"] <= H2_RANGE[1]):
            estimates.append(dict(est, peer=peer))
    if not estimates:
        return None
    return dict(max(estimates, key=lambda est: est["sigma2"]), peers=sorted(est["peer"] for est in estimates), peer_estimates=estimates)


def retain_peer_sigma2(est: dict | None, cache: dict, now: float, max_age: float) -> dict | None:
    """Retain recently measured peers across a missed sampling window, then expire vanished peers."""
    if est is not None:
        for peer_est in est["peer_estimates"]:
            cache[peer_est["peer"]] = (now, peer_est)
    for peer in list(cache):
        if now - cache[peer][0] > max_age:
            del cache[peer]
    return max((entry[1] for entry in cache.values()), key=lambda value: value["sigma2"], default=None)


def estimate_sigma2(pairs: list[tuple[int, int]], npil: float = NPIL) -> dict | None:
    """sigma2 (linear, |H|^2 units) from RX_NOISE/RX_SIG reads; None when nothing usable (no frame decoded yet, old bitstream).
    Reads without signal (pilot SNR < -3 dB: noise-triggered frames) are dropped; the rest are averaged after rejecting values
    outside 0.5..2x their median (one symbol's estimate has ~14 % spread, 52 complex pilots). npil: pilots per symbol the estimator
    sums over (npil_for(band, rs, ts): 52 comb4 / 104 comb2 full width)."""
    s2, h2 = [], []
    for n, s in pairs:
        if s == 0:
            continue
        sq = n * 1024.0 / (2 * npil)
        hq = s * 2048.0 / (2 * npil) - sq
        if hq <= 0.5 * sq:
            continue
        s2.append(sq); h2.append(hq)
    if not s2:
        return None
    med = float(np.median(s2))
    keep = [i for i, v in enumerate(s2) if 0.5 * med <= v <= 2.0 * med] or list(range(len(s2)))
    sq = float(np.mean([s2[i] for i in keep])); hq = float(np.mean([h2[i] for i in keep]))
    sigma2 = sq / (1 << 26)
    return dict(sigma2=sigma2, sigma2_q=sq, h2=hq / (1 << 26), snr_db=10 * np.log10(max(hq, 1e-9) / max(sq, 1e-9)), n=len(keep))


def rx_mod_of(p: Pluto) -> int:
    """the receiver's modulation: RX_MCS (53) when its enable bit is set (TDD: DL and UL MCS differ), else the MCS register"""
    if is_tdd(p.get("VERSION")):
        v = reg_rd(p, "RX_MCS")
        if v >> 31:
            return v & 3
    return reg_rd(p, "MCS") & 3


H2_RANGE = (0.1, 10.0)     # plausible mean pilot |H|^2 at the calibrated RX level (on air 0.75..1.2): a read outside it was taken on a
                           # wrong level (a near-empty window, a frame of another transmitter) and gives a sigma2 off by as much
SIGMA2_JUMP_DB = 10.0      # Sigma2Updater: a change larger than this needs a second read within 3 dB of the first before it is used


def measure_sigma2(p: Pluto, reads: int = 8, npil: float | None = NPIL, tries: int = 3, multi_peer: bool = False,
                   sample_rate: float = 7.68e6) -> tuple[dict | None, str]:
    """estimate_sigma2 that rejects an estimate above SIGMA2_MAX (nothing decodes there) or with a mean pilot |H|^2 outside H2_RANGE
    (inconsistent with its own pilot SNR: on air a ue once calibrated to the 0.001 floor while reporting 13.6 dB pilot SNR, |H|^2 ~0.02,
    and decoded nothing for the whole run; a sigma2 below SIGMA2_MIN with a plausible |H|^2 is a strong link and is clamped as before),
    re-reading up to `tries` times. Returns (estimate or None, reason)."""
    why = "no usable RX_NOISE/RX_SIG reads (no frames, or a bitstream without the estimator)"
    for t in range(tries):
        est = (estimate_peer_sigma2(read_peer_noise(p, max(64, reads), sample_rate=sample_rate), npil) if multi_peer
               else estimate_sigma2(read_noise(p, reads), npil))
        if est is not None:
            if est["sigma2"] > SIGMA2_MAX:
                why = f"sigma2 {est['sigma2']:.2e} above {SIGMA2_MAX} (pilot SNR {est['snr_db']:.1f} dB)"
            elif not H2_RANGE[0] <= est["h2"] <= H2_RANGE[1]:
                why = f"pilot |H|^2 {est['h2']:.3f} implausible (sigma2 {est['sigma2']:.2e}, pilot SNR {est['snr_db']:.1f} dB)"
            else:
                return est, ""
        time.sleep(0.1)
    return None, why


def write_sigma2(p: Pluto, s2: float, llr_per_nat: float = LLR_PER_NAT) -> tuple[int, int]:
    """SIGMA2 and W_SCALE[15:0] for sigma2 and the receiver's modulation (the RX shift / squelch bits of W_SCALE are kept)"""
    sq, ws = noise_regs_for(s2, rx_mod_of(p), llr_per_nat)
    reg_wr(p, "SIGMA2", sq)
    reg_wr(p, "W_SCALE", (reg_rd(p, "W_SCALE") & ~0xFFFF) | ws)
    return sq, ws


def calibrate_sigma2(p: Pluto, reads: int = 8, write: bool = True, prev: float | None = None, alpha: float = 0.5,
                     verbose: bool = True, llr_per_nat: float = LLR_PER_NAT, npil: float | None = NPIL,
                     multi_peer: bool = False, sample_rate: float = 7.68e6) -> float | None:
    """Measure sigma2 from RX_NOISE / RX_SIG (MODE 1, frames being received; measure_sigma2: implausible reads are re-read, then
    rejected) and write SIGMA2 and W_SCALE[15:0] for the receiver's modulation. prev: last value for smoothing (sigma2 <-
    prev^(1-alpha) * new^alpha, in dB). npil: pilots per symbol of the received band and pattern (npil_for). Returns the sigma2
    written (linear), or None when no usable estimate (registers left unchanged)."""
    if npil is None:
        if verbose:
            print("sigma2 calibration: no on-chip noise estimate for this pattern (SIGMA2 / W_SCALE left unchanged)")
        return None
    est, why = measure_sigma2(p, reads, npil, multi_peer=multi_peer, sample_rate=sample_rate)
    if est is None:
        if verbose:
            print(f"sigma2 calibration: {why}; SIGMA2 / W_SCALE left unchanged")
        return None
    s2 = est["sigma2"] if prev is None else float(np.exp((1 - alpha) * np.log(prev) + alpha * np.log(est["sigma2"])))
    s2 = min(SIGMA2_MAX, max(SIGMA2_MIN, s2))
    sq, ws = write_sigma2(p, s2, llr_per_nat) if write else noise_regs_for(s2, rx_mod_of(p), llr_per_nat)
    if verbose:
        print(f"sigma2 calibration: pilot SNR {est['snr_db']:.1f} dB ({est['n']}/{max(64, reads) if multi_peer else reads} reads), sigma2 {s2:.5f} "
              f"({10 * np.log10(s2):.1f} dB) -> SIGMA2 {sq}, W_SCALE {ws}")
    return s2


class Sigma2Updater:
    """Background thread: re-measures sigma2 every `period` seconds on its own register connection (ssh exec / ctl datagrams are not
    shared with the caller's Pluto object) and writes the smoothed value. A change of more than SIGMA2_JUMP_DB is used only when the
    next read confirms it (within 3 dB). stop() joins it."""

    def __init__(self, ip: str, period: float = 1.0, reads: int = 8, label: str = "", llr_per_nat: float = LLR_PER_NAT,
                 npil: float = NPIL, alpha: float = 0.5, multi_peer: bool = False, sample_rate: float = 7.68e6):
        import threading
        self.p = Pluto(ip)
        self.period, self.reads, self.label, self.llr_per_nat, self.npil, self.alpha = period, reads, label, llr_per_nat, npil, alpha
        self.multi_peer = multi_peer
        self.sample_rate = sample_rate
        self.peer_noise = {}
        self.sigma2 = None
        self.pending = None
        self.history: list[float] = []
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                est, _ = measure_sigma2(self.p, self.reads, self.npil, multi_peer=self.multi_peer, sample_rate=self.sample_rate)
                if self.multi_peer:
                    est = retain_peer_sigma2(est, self.peer_noise, time.monotonic(), max(3.0, 3 * self.period))
                new = est["sigma2"] if est is not None else None
                if new is not None and self.sigma2 is not None and abs(10 * np.log10(new / self.sigma2)) > SIGMA2_JUMP_DB:
                    if self.pending is None or abs(10 * np.log10(new / self.pending)) > 3.0:
                        print(f"{self.label}sigma2 read {new:.5f} is {10 * np.log10(new / self.sigma2):+.1f} dB off; waiting for a confirmation")
                        self.pending, new = new, None
                    else:
                        self.sigma2, self.pending = None, None          # confirmed: restart the smoothing from the new level
                else:
                    self.pending = None
                if new is not None:
                    s2 = new if self.sigma2 is None else float(np.exp((1 - self.alpha) * np.log(self.sigma2) + self.alpha * np.log(new)))
                    s2 = min(SIGMA2_MAX, max(SIGMA2_MIN, s2))
                    write_sigma2(self.p, s2, self.llr_per_nat)
                    if self.sigma2 is None or abs(10 * np.log10(s2 / self.sigma2)) > 0.5:
                        print(f"{self.label}sigma2 -> {s2:.5f} ({10 * np.log10(s2):.1f} dB)")
                    self.sigma2 = s2
                    self.history.append(s2)
            except Exception as e:                       # noqa: BLE001 - keep the link test running
                print(f"{self.label}sigma2 update failed: {e}")
            self._stop.wait(self.period)

    def stop(self) -> None:
        self._stop.set()
        self._t.join(timeout=10)


SYNC_CTL = 0               # register SYNC_CTL (49) as written (set by apply_sync_args: the adaptive-hys preset or --sync-ctl). Since VERSION
                           # 0x0007_2000 the detector options are RTL constants (bits [19:0] other than [15] are ignored; older builds read them)
TRK_THR = 2                # SYNC_CTL[31:28] tracking threshold of a tracked slot (x 8 / 256; 0 = the detector threshold), --trk-thr:
                           # 16 / 256 measures 97-100 % of the bursts at -4 dB frame SNR with no false pulse (sync_compare.py --thr 16,
                           # +-7 kHz, AWGN / multipath; 48: 0 %), and a tracked slot ignores pulses beyond +-64 samples anyway
SYNC_GRID_BIT = 1 << 15    # SYNC_CTL[15] grid_en (burst reception: ghost-frame suppression); forced on with a TDD role
SYNC_THR_Q8 = 48           # Schmidl-Cox threshold of the adaptive plateau-end detector (the only detector since VERSION 0x0007_2000)
SYNC_MARGIN = 69           # samples: the full-band Gold sync TS puts the adaptive start ~23 samples later than the FDD ZC sync
                           # (sim/golden/sync_compare.py, adaptive-hys: mean offset -12 at margin 46, -35 at 69 = the FDD placement,
                           # 0..12 dB, continuous and bursts, +-7 kHz, multipath). Narrow bands add NARROW_MARGIN_ADD.


def setup_bnn(p: Pluto, image: str | None, zero: bool = False, keep: bool = False, fast: bool = True) -> None:
    """Load (unless keep) and enable the BNN symbol-correction image, or disable the path when image is None.
    fast: through the on-board kbnn_ctl daemon (host/pluto_ctl.py: upload once per slot, swap in ~3 ms, no MODE cycle) when it
    answers, else the ssh + devmem loader (61 s, must run in MODE 0: the host owns the engine bus only while disabled)."""
    from pluto_bnn import load_image, set_bnn, status as bnn_status, check_version
    from kbd_image import read_kbd
    if p.get("VERSION") < BNN_VERSION:
        if image:
            print("warning: this bitstream has no BNN path (VERSION < 0x00040000); --bnn ignored")
        return
    if image:
        check_version(p, read_kbd(image)[0])
    if fast and image:
        try:
            from pluto_ctl import CtlClient
            cl = CtlClient(p.ip)
            if cl.ping() is not None:
                slot = cl.ensure_image(image)                # refuses images the bitstream cannot run (kbd_image.hw_compat)
                decoder_enable = p.get("BNN_CTRL") & 4  # preserve across older daemon swaps
                r = cl.swap(slot, zero=zero, verify=True, rows=0)
                # the daemon writes the header mod & 3 into BNN_CTRL[9:8] (v1 encoding); v3 wrappers want the 4-bit code in
                # [11:8] with 0xF = multi-head (header mod 255) -> rewrite the field (enable stays 1: no reset)
                hmod = read_kbd(image)[0]["mod"]
                code = 0xF if hmod == 255 else (hmod & 0xF)
                p.set("BNN_CTRL", (p.get("BNN_CTRL") & ~0x17F00) | (code << 8) | decoder_enable)
                print(f"bnn (fast swap, slot {slot}, {r['elapsed_us']} us on the board, mod code {code:x}): {bnn_status(p)}")
                return
        except Exception as e:                       # noqa: BLE001 - fall back to the slow path
            print(f"bnn: fast path unavailable ({e}); using ssh + devmem")
    p.set("MODE", 0)
    set_bnn(p, False)
    if not image:
        return
    hdr = read_kbd(image)[0] if keep else load_image(p, image, verify=8)
    set_bnn(p, True, hdr["mod"], zero)
    print("bnn:", bnn_status(p))


# ---- TDD (v0x0007_0000, docs/TDD.md; registers 45 TDD_TXMASK, 46 TDD_RXMASK, 51 TDD_CFG, 52 TDD_STAT, 53 RX_MCS, 54 BAND_CFG,
# 55 TDD_TIME, 56 TDD_ULOFF). All boards on one carrier and one band; superframe = P slots: slot 0 = the nr's two frames + GS guard
# symbols, slots 1..P-1 = one frame + GS guard symbols. Role 0 (continuous: no slots, TX / RX always) is the single-board / loopback mode.
ROLE_CONT, ROLE_NR, ROLE_UE = 0, 1, 2
ROLE_OF = {"nr": ROLE_NR, "ue": ROLE_UE}
ENSM_OFF, ENSM_FDD_INDEP = 0, 1                    # AD9361 driver: SPI `fdd` (pins ignored, TX always on) / `pinctrl_fdd_indep` (the modem's pins)
ENSM_NAMES = {"off": ENSM_OFF, "fdd_indep": ENSM_FDD_INDEP}
SYM, FRAME_SYM = 1096, 14                          # samples per OFDM symbol at 7.68 MS/s, symbols per frame
P_DEFAULT, GS_DEFAULT = 3, 1
# TDD_TIME (samples): LEAD (TXNRX before the first frame sample), TAIL, RXTAIL (receiver blanking after the TX window, a multiple of 4).
# RXTAIL 160: on air the RX chain's re-enable after the own window leaves a ~140-sample transient (+28 dB over one 137-sample block).
TDD_TIME_DEFAULT = (40, 20, 160)
D_ALERT_COMPAT = 8                                 # TDD_TIME[23:16] for builds before 0x0007_2000 (ENSM mode 2 spacing, unused)
USED, GROUPS = 624, 8

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim", "golden"))
import band_golden  # noqa: E402  (pilot rule, band ranges, capacity: the golden the RTL is verified against)
from ofdm_golden import FrameParams  # noqa: E402


def frame_params(rs: int = 0) -> FrameParams:
    """golden FrameParams of the numerology (N 1024, CP 72, 624 used) with the pilot pattern (RS density rs, the sync TS)"""
    return FrameParams(10, 72, USED, [1] * 5 + [0] * 5, rs=rs, ts=1)


def band_groups(band: int) -> tuple[int, int]:
    return band_golden.band_groups(band)


def check_band(band: int) -> None:
    if not 0 <= band <= 0xFF:
        raise SystemExit(f"band 0x{band:x}: 8 group bits")
    lo, hi = band_groups(band)
    if band and band != ((1 << (hi + 1)) - (1 << lo)):
        raise SystemExit(f"band 0x{band:02x} is not contiguous")


def occupied_edges(f: float, band: int, fs: float = 7.68e6, nfft: int = 1024) -> tuple[float, float]:
    """RF edges (Hz) of the occupied subcarriers of a band at carrier f (half a subcarrier beyond the outer ones)"""
    k_lo, k_hi = band_k_range(band)
    return f + (k_lo - 0.5) * fs / nfft, f + (k_hi + 0.5) * fs / nfft


def check_pattern(rs: int) -> None:
    if rs not in (0, 1):
        raise SystemExit(f"RS density {rs}: 0 comb4 / 1 comb2 (comb1 and the full TS are gone since VERSION 0x0007_2000)")


def band_k_range(band: int) -> tuple[int, int]:
    """signed subcarrier range (DC excluded) of a band"""
    return band_golden.band_k_range(band, USED)


def narrow(band: int | None) -> bool:
    """a band mask that leaves out at least one subcarrier group (None, 0 and 0xFF = full width)"""
    return band is not None and band & 0xFF not in (0, 0xFF)


def npil_for(band: int | None = None, rs: int = 0) -> float | None:
    """RS pilots per symbol the noise estimator sums over (mean over the symbols it runs on): 52 comb4 / 104 comb2 full width,
    fewer in a narrow band"""
    fp = frame_params(rs)
    ls = [l for l in range(1, FRAME_SYM) if fp.noise_ok(l)]
    if not ls:
        return None
    b = 0xFF if band is None else band
    return sum(band_golden.npil_band(b, l, USED, fp) for l in ls) / len(ls)


BITS = {0: 2, 1: 4, 2: 6}


def blocks_per_frame(mod: int, eblk: int, band: int | None = None, rs: int = 0) -> int:
    """complete code blocks per 14-symbol frame in the band (None = full width) with the pilot pattern (band_golden.blocks_per_frame)"""
    return band_golden.blocks_per_frame(mod & 3, eblk, 0xFF if band is None else band, USED, frame_params(rs))


def superframe_symbols(p_slots: int, gs: int) -> int:
    """L0 + (P - 1) L, L0 = 28 + GS (slot 0: two frames), L = 14 + GS (docs/TDD.md section 3)"""
    return 2 * FRAME_SYM + gs + (p_slots - 1) * (FRAME_SYM + gs)


def slot_start_symbol(s: int, gs: int) -> int:
    """first symbol of slot s in the superframe"""
    return 0 if s == 0 else 2 * FRAME_SYM + gs + (s - 1) * (FRAME_SYM + gs)


def frames_in(mask: int) -> int:
    """frames per superframe a TX mask carries (slot 0: two)"""
    return bin(mask).count("1") + (mask & 1)


def parse_devices(text: str) -> list[tuple[str, str, int, int]]:
    """'A=nr:0x1,B=ue:0x6,C=ue:0x18[:0x1]' -> [(name, role, txmask, rxmask)], masks in hex; rxmask -1 = the default
    (ue: the nr's TX slots, nr: the ues' TX slots; resolve_rx_masks)"""
    out = []
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        name, _, rest = item.partition("=")
        f = rest.split(":")
        role = f[0].strip().lower()
        if not name or role not in ROLE_OF or not 2 <= len(f) <= 3:
            raise SystemExit(f"--devices: bad entry '{item}' (use NAME=nr:TXMASK or NAME=ue:TXMASK[:RXMASK], masks in hex)")
        try:
            out.append((name.strip().upper(), role, int(f[1], 16), int(f[2], 16) if len(f) > 2 else -1))
        except ValueError:
            raise SystemExit(f"--devices: bad mask in '{item}'")
    return out


def resolve_rx_masks(devices: list[tuple[str, str, int, int]]) -> list[tuple[str, str, int, int]]:
    """default RX masks: a ue receives the nr's slots, the nr the union of the ues' slots (a ue never hears another ue's uplink)"""
    nr_tx = sum(d[2] for d in devices if d[1] == "nr")
    ue_tx = 0
    for d in devices:
        if d[1] == "ue":
            ue_tx |= d[2]
    return [(n, r, t, x if x >= 0 else (nr_tx if r == "ue" else ue_tx)) for n, r, t, x in devices]


def validate_tdd_plan(devices: list[tuple[str, str, int, int]], p_slots: int, gs: int = GS_DEFAULT) -> None:
    """Exactly one nr whose TX mask has slot 0; ues never transmit in slot 0; TX masks disjoint; every mask bit < P; 1 <= P <= 32;
    GS 1..7; a board's RX mask leaves out its own TX slots; unique names."""
    errs = []
    nrs = [d for d in devices if d[1] == "nr"]
    if len(nrs) != 1:
        errs.append(f"{len(nrs)} nr devices (exactly one needed)")
    names = [d[0] for d in devices]
    if len(set(names)) != len(names):
        errs.append("a device name appears twice")
    if not 1 <= p_slots <= 32:
        errs.append(f"superframe of {p_slots} slots outside 1..32")
    if not 1 <= gs <= 7:
        errs.append(f"guard of {gs} symbols outside 1..7")
    used: dict[int, str] = {}
    for name, role, tx, rx in devices:
        for what, m in (("TX", tx), ("RX", rx)):
            if m > 0 and m >> min(p_slots, 32):
                errs.append(f"{name}: {what} mask 0x{m:x} uses slots beyond the superframe ({p_slots} slots)")
        if role == "nr" and not tx & 1:
            errs.append(f"{name}: the nr's TX mask 0x{tx:x} must contain slot 0")
        if role == "ue" and tx & 1:
            errs.append(f"{name}: a ue never transmits in slot 0 (TX mask 0x{tx:x})")
        if rx > 0 and rx & tx:
            errs.append(f"{name}: RX mask 0x{rx:x} overlaps its own TX mask 0x{tx:x}")
        if role == "ue" and not tx:
            print(f"note: {name} has an empty TX mask (receive only)")
        for sl in range(32):
            if tx >> sl & 1:
                if sl in used:
                    errs.append(f"slot {sl} used by both {used[sl]} and {name}")
                used[sl] = name
    if errs:
        raise SystemExit("invalid TDD plan:\n  " + "\n  ".join(errs))


def plan_text(devices: list[tuple[str, str, int, int]], p_slots: int, gs: int, fs: float = 7.68e6) -> str:
    """slot table (owner per slot, '.' = empty) with the superframe length and each transmitter's time share
    (14 x frames / superframe symbols, docs/TDD.md section 3)"""
    sf = superframe_symbols(p_slots, gs)
    owner = ["."] * p_slots
    for name, _, tx, _ in devices:
        for sl in range(p_slots):
            if tx >> sl & 1:
                owner[sl] = name
    w = max(2, max(len(o) for o in owner))
    lines = [f"superframe: {p_slots} slots, guard {gs} symbol(s): {sf} symbols = {sf * SYM / fs * 1e3:.2f} ms "
             f"(slot 0 = {2 * FRAME_SYM + gs} symbols, slots 1..{p_slots - 1} = {FRAME_SYM + gs})" if p_slots > 1 else
             f"superframe: 1 slot, guard {gs} symbol(s): {sf} symbols = {sf * SYM / fs * 1e3:.2f} ms",
             "  slot  " + " ".join(f"{s:>{w}d}" for s in range(p_slots)),
             "  owner " + " ".join(f"{o:>{w}s}" for o in owner)]
    for name, role, tx, rx in devices:
        lines.append(f"  {name} {role}: TX 0x{tx:x} ({frames_in(tx)} frames, {100 * FRAME_SYM * frames_in(tx) / sf:.1f} % of the time), "
                     + (f"RX 0x{rx:x}" if rx > 0 else "RX all other slots"))
    return "\n".join(lines)


def direction_mbps(bpf: int, mask: int, p_slots: int, gs: int, fs: float = 7.68e6) -> float:
    """payload rate of a transmitter's slots: bpf blocks of 78 bytes per frame, frames_in(mask) frames per superframe"""
    return bpf * 78 * 8 * frames_in(mask) / (superframe_symbols(p_slots, gs) * SYM / fs) / 1e6


def need_tdd(p: Pluto) -> None:
    v = p.get("VERSION")
    if not is_tdd(v):
        raise SystemExit(f"{p.ip}: VERSION 0x{v:08x} is not the TDD build (needs major 0x{TDD_VERSION >> 16:02x}, 0x{TDD_VERSION:08x})")


def _wr_check(p: Pluto, name: str, v: int) -> None:
    v &= 0xFFFFFFFF
    reg_wr(p, name, v)
    rb = reg_rd(p, name)
    if rb != v:
        raise SystemExit(f"{p.ip}: {name} reads 0x{rb:08x} after writing 0x{v:08x}")


# TDD_CFG bits fixed since VERSION 0x0007_2000 and still written for older TDD builds: [14:13] ENSM mode 1 (FDD-independent pins),
# [15] RX chain off during the own TX window, [17] burst tracking; [16] ul_multi (nr with several ues: their per-burst CFO)
TDD_CFG_COMPAT = (1 << 13) | (1 << 15) | (1 << 17)


def tdd_cfg_word(role: int, p_slots: int, gs: int, ta: int, ul_multi: bool = False, slot_rx: bool = False) -> int:
    if not -2048 <= ta <= 2047:
        raise SystemExit(f"TA {ta} outside the s12 range -2048..2047")
    return ((role & 3) | (((p_slots - 1) & 31) << 2) | ((gs & 7) << 7) | (TDD_CFG_COMPAT if role != ROLE_CONT else 0)
            | (int(ul_multi) << 16) | (int(slot_rx) << 18) | ((ta & 0xFFF) << 20))


def tdd_time_word(lead: int, tail: int, rxtail: int) -> int:
    if rxtail % 4 or not 0 <= rxtail <= 1020 or not all(0 <= x <= 255 for x in (lead, tail)):
        raise SystemExit(f"TDD_TIME: LEAD {lead} / TAIL {tail} must be 0..255 samples, RXTAIL {rxtail} a multiple of 4 up to 1020")
    return (lead & 0xFF) | ((tail & 0xFF) << 8) | (D_ALERT_COMPAT << 16) | ((rxtail // 4) << 24)


def set_tdd(p: Pluto, role: int = ROLE_CONT, p_slots: int = 1, gs: int = GS_DEFAULT, txmask: int = 0, rxmask: int = 0,
            ul_multi: bool = False, ta: int = 0, lead: int | None = None, tail: int | None = None, rxtail: int | None = None) -> None:
    """TDD_TXMASK, TDD_RXMASK, TDD_TIME, then TDD_CFG last (the role takes effect with it), each read back. Change it in MODE 0.
    role 0 (continuous) with the defaults = no slots, TX / RX always (single-board / loopback); None timings = TDD_TIME_DEFAULT."""
    need_tdd(p)
    dl, dt, dr = TDD_TIME_DEFAULT
    _wr_check(p, "TDD_TXMASK", txmask)
    _wr_check(p, "TDD_RXMASK", rxmask)
    _wr_check(p, "TDD_TIME", tdd_time_word(dl if lead is None else lead, dt if tail is None else tail, dr if rxtail is None else rxtail))
    _wr_check(p, "TDD_CFG", tdd_cfg_word(role, p_slots, gs, ta, ul_multi))


def set_ta(p: Pluto, ta: int) -> None:
    """rewrite only TDD_CFG[31:20] (ue timing advance, samples; quasi-static, may change in MODE 1)"""
    if not -2048 <= ta <= 2047:
        raise SystemExit(f"TA {ta} outside -2048..2047")
    _wr_check(p, "TDD_CFG", (reg_rd(p, "TDD_CFG") & 0x000FFFFF) | ((ta & 0xFFF) << 20))


def get_ta(p: Pluto) -> int:
    t = reg_rd(p, "TDD_CFG") >> 20
    return t - 4096 if t & 0x800 else t


def set_band_cfg(p: Pluto, band: int = 0, rs: int = 0, tx_gain_q12: int = 0) -> None:
    """BAND_CFG (54): band (TX and RX, 0 = all 8 groups), RS density rs (the same on every board of a plan), TX gain Q4.12
    (0 = automatic sqrt(8 / groups)); read back. [11:10] = 1 (sync TS) for builds before 0x0007_2000."""
    need_tdd(p)
    check_band(band)
    check_pattern(rs)
    _wr_check(p, "BAND_CFG", (band & 0xFF) | ((rs & 1) << 8) | (1 << 10) | ((tx_gain_q12 & 0xFFFF) << 16))


def set_rx_mcs(p: Pluto, rx_mcs: tuple | None) -> None:
    """RX_MCS (53): (mod, eblk, iters[, rep]) of the receiver when it differs from register 11 (then the TX MCS only); None = MCS
    both ways"""
    rep = rx_mcs[3] if rx_mcs is not None and len(rx_mcs) > 3 else 1
    reg_wr(p, "RX_MCS", 0 if rx_mcs is None else (1 << 31) | (rx_mcs[0] & 3) | ((rx_mcs[1] & 63) << 8) | ((rx_mcs[2] & 31) << 16)
           | (rep_code(rep) << 24))


# repetition (docs/TDD.md section 10): R in {1, 2, 4} per direction, MCS / RX_MCS [25:24] = log2 R (VERSION feature bit FEAT_REP). The
# transmitter records <= 255 64-bit words of a frame, the receiver combines <= 8191 LLRs: coded bits per frame <= REP_MAX_BITS.
REP_MAX_BITS = 8191


def rep_code(rep: int) -> int:
    if rep not in (1, 2, 4):
        raise SystemExit(f"repetition {rep}: 1, 2 or 4")
    return {1: 0, 2: 1, 4: 2}[rep]


def check_rep(what: str, rep: int, bpf: int, eblk: int) -> None:
    rep_code(rep)
    if rep > 1 and bpf * 64 * eblk > REP_MAX_BITS:
        raise SystemExit(f"{what} repetition {rep}: {bpf} blocks x {64 * eblk} coded bits per frame > {REP_MAX_BITS} (narrower band / lower "
                         "modulation)")


def tdd_stat(p: Pluto, role: int | None = None) -> dict:
    """TDD_STAT decoded (pluto_regs.decode_tdd_stat); role None = from TDD_CFG"""
    return decode_tdd_stat(reg_rd(p, "TDD_STAT"), reg_rd(p, "TDD_CFG") & 3 if role is None else role)


def ul_off(p: Pluto) -> dict | None:
    """TDD_ULOFF of the nr: {slot, offset (samples, > 0 = late)} of the last received frame start, None while invalid"""
    return decode_uloff(reg_rd(p, "TDD_ULOFF"))


def uloff_by_owner(p: Pluto, owners: dict[int, str], seconds: float = 2.0) -> dict[str, list[int]]:
    """Poll the nr's TDD_ULOFF for `seconds` and bucket the offsets by the owner of the slot (each read shows only the last
    received frame; consecutive equal reads are one frame and counted once)."""
    out: dict[str, list[int]] = {n: [] for n in set(owners.values())}
    t0, last = time.time(), None
    while time.time() - t0 < seconds:
        v = reg_rd(p, "TDD_ULOFF")
        if v != last and v >> 31:
            d = decode_uloff(v)
            if d["slot"] in owners:
                out[owners[d["slot"]]].append(d["offset"])
        last = v
        if getattr(p, "ctl", None) is not None:
            time.sleep(0.002)
    return out


# ---- AD9361 ENSM driver mode (docs/TDD.md section 4), over the board's shell (Pluto.sh): `ensm_mode = pinctrl_fdd_indep` (FDD) lets the
# modem's ENABLE / TXNRX pins switch the RX / TX chains; `fdd` = SPI-controlled ENSM (pins ignored, TX always on). A driver re-initialised
# in TDD by the removed ENSM mode 2 (debugfs fdd flag 0) is refused: reboot the board.
PHY_NAME = "ad9361-phy"
ENSM_DRIVER = {ENSM_OFF: "fdd", ENSM_FDD_INDEP: "pinctrl_fdd_indep"}
DBG_FDD = "adi,frequency-division-duplex-mode-enable"


def phy_paths(p: Pluto) -> tuple[str, str]:
    """(sysfs dir, debugfs dir) of the ad9361-phy device; mounts debugfs if needed"""
    out = p.sh("for d in /sys/bus/iio/devices/iio:device*; do [ \"$(cat $d/name 2>/dev/null)\" = " + PHY_NAME + " ] && echo ${d##*/}; done").split()
    if len(out) != 1:
        raise SystemExit(f"{p.ip}: {PHY_NAME} not found among the iio devices ({out})")
    dev = out[0]
    dbg = f"/sys/kernel/debug/iio/{dev}"
    if "ok" not in p.sh(f"[ -d {dbg} ] || mount -t debugfs none /sys/kernel/debug 2>/dev/null; [ -f {dbg}/{DBG_FDD} ] && echo ok"):
        raise SystemExit(f"{p.ip}: no debugfs entries at {dbg} (kernel without AD9361 debugfs?)")
    return f"/sys/bus/iio/devices/{dev}", dbg


def _cat(p: Pluto, path: str) -> str:
    return p.sh(f"cat {path} 2>/dev/null").strip()


def _put(p: Pluto, path: str, value: str) -> None:
    err = p.sh(f"echo {value} > {path} 2>&1 || echo FAILED").strip()
    if "FAILED" in err:
        raise SystemExit(f"{p.ip}: writing '{value}' to {path} failed: {err}")


def driver_is_tdd(p: Pluto) -> bool:
    """the AD9361 driver runs in TDD (debugfs fdd flag 0; left over from the removed ENSM mode 2)"""
    _, dbg = phy_paths(p)
    return _cat(p, f"{dbg}/{DBG_FDD}") == "0"


def set_ensm(p: Pluto, mode: int) -> None:
    """AD9361 driver ENSM state for the modem: ENSM_FDD_INDEP (`pinctrl_fdd_indep`, the TDD roles) or ENSM_OFF (`fdd`)."""
    sysd, dbg = phy_paths(p)
    if _cat(p, f"{dbg}/{DBG_FDD}") == "0":
        raise SystemExit(f"{p.ip}: the AD9361 driver is in TDD (the removed ENSM mode 2): reboot the board")
    target = ENSM_DRIVER[mode]
    avail = _cat(p, f"{sysd}/ensm_mode_available").split()
    if target not in avail:
        raise SystemExit(f"{p.ip}: ensm_mode {target} not offered by the driver (available: {avail})")
    _put(p, f"{sysd}/ensm_mode", target)


def restore_fdd(p: Pluto) -> None:
    """SPI-controlled ENSM `fdd` (the stock behaviour)"""
    set_ensm(p, ENSM_OFF)


# ---- AGC (VERSION feature FEAT_AGC, docs/TDD.md section 3.6): the modem steps the AD9363 gain index with CTRL_IN0 / CTRL_IN1 pulses (MGC pin
# control, UG-570 "MGC Overview"), per received slot in the guard before it. The chip side is configured at run time through the driver's
# debugfs direct_reg_access (no device-tree change): 0x0FC[7:5] / 0x0FE[7:5] = increment / decrement step - 1 (AGC_PSTEP, the RTL's PSTEP),
# 0x0FB[0] = Rx1 gain from the CTRL_IN pins. The SPI gain (hardwaregain) is written only while 0x0FB[0] = 0 (start-up calibration); the
# driver reads the live index (0x2B0) back as hardwaregain in either mode.
AGC_PSTEP = 2
R_AGC_CONFIG_2, R_AGC_CONFIG_3, R_MAX_FULL_GAIN, R_PEAK_WAIT, R_GAIN_RX1 = 0x0FB, 0x0FC, 0x0FD, 0x0FE, 0x2B0


def phy_reg_rd(p: Pluto, addr: int) -> int:
    _, dbg = phy_paths(p)
    return int(p.sh(f"echo 0x{addr:03x} > {dbg}/direct_reg_access && cat {dbg}/direct_reg_access").split()[-1], 0)


def phy_reg_wr(p: Pluto, addr: int, val: int) -> None:
    _, dbg = phy_paths(p)
    _put(p, f"{dbg}/direct_reg_access", f"0x{addr:03x} 0x{val & 0xFF:02x}")


def agc_level_code(rms: float, samples: int = 13 * SYM) -> int:
    """the RTL's L (kbnn_agc: 4 log2(RX_LEVEL) - 40 with two fraction bits of the mantissa) of a frame at sample rms `rms`"""
    x = max(1.0, rms * 1.128 * samples)
    b = int(np.floor(np.log2(x)))
    return int(min(63, max(0, 4 * (b - 10) + int((x / 2 ** b - 1) * 4))))


def agc_pins(p: Pluto, on: bool) -> None:
    """AD9363 Rx1 gain from the CTRL_IN pins (on: AGC_PSTEP up / down per pulse) or from SPI (off)"""
    if on:
        phy_reg_wr(p, R_AGC_CONFIG_3, (phy_reg_rd(p, R_AGC_CONFIG_3) & 0x1F) | ((AGC_PSTEP - 1) << 5))
        phy_reg_wr(p, R_PEAK_WAIT, (phy_reg_rd(p, R_PEAK_WAIT) & 0x1F) | ((AGC_PSTEP - 1) << 5))
    v = phy_reg_rd(p, R_AGC_CONFIG_2)
    phy_reg_wr(p, R_AGC_CONFIG_2, (v | 1) if on else (v & ~1))


def chip_gain_index(p: Pluto) -> int:
    """the AD9363's live Rx1 full-table gain index (0x2B0)"""
    return phy_reg_rd(p, R_GAIN_RX1) & 0x7F


AGC_RAMP_MAX_DB = 60.0     # the no-frame ramp stops here (on air the receiver's own noise reached the target at ~65 dB and the loop then
                           # regulated noise; the RX_LEVEL calibration was capped at 62 dB for the same reason)


def agc_start(p: Pluto, target_rms: float, gain_db: float, ramp_max_db: float = AGC_RAMP_MAX_DB) -> dict:
    """seed the AGC with the chip's index (set by the SPI calibration to gain_db), switch the chip to pin control, enable (MODE 1, TDD
    role). The ramp ceiling is ramp_max_db on the chip's index scale (index - dB offset from the seed)."""
    if not reg_rd(p, "VERSION") & FEAT_AGC:
        raise SystemExit(f"{p.ip}: VERSION 0x{reg_rd(p, 'VERSION'):08x} has no AGC")
    imax = phy_reg_rd(p, R_MAX_FULL_GAIN) & 0x7F
    seed, tgt = min(chip_gain_index(p), imax), agc_level_code(target_rms)
    rmax = int(min(imax, max(seed, round(ramp_max_db + seed - gain_db))))
    cfg = (seed << 1) | (imax << 8) | (tgt << 15) | (rmax << 21)
    reg_wr(p, "AGC_CFG", cfg)                            # disabled: the gain table and the index copy follow the seed
    agc_pins(p, True)
    reg_wr(p, "AGC_CFG", cfg | 1)
    return dict(seed=seed, idx_max=imax, target=tgt, ramp_max=rmax)


AGC_SQ_MARGIN_DB = 9.0     # noise-referenced squelch: this far above the receiver's noise at the seed gain (the RTL raises it with the gain)


def agc_squelch(p: Pluto, shift: int, npil: float | None, target_rms: float | None = None) -> tuple[int, float | None]:
    """(squelch exponent, pilot SNR dB) for a receiver under the AGC: AGC_SQ_MARGIN_DB above its noise (frame level / pilot SNR from
    RX_NOISE / RX_SIG, frames being received), at most the frame-referenced squelch_exp_for(target) (6 dB below the frame level)"""
    target_rms = RX_RAW_TARGET_RMS if target_rms is None else target_rms
    sq_frame = squelch_exp_for(target_rms * (1 << shift))
    est = estimate_sigma2(read_noise(p, 8), npil) if npil else None
    if est is None:
        return sq_frame, None
    noise = target_rms * (1 << shift) / 10 ** (est["snr_db"] / 20)
    return min(sq_frame, squelch_exp_for(noise, -AGC_SQ_MARGIN_DB)), est["snr_db"]


def agc_stop(p: Pluto) -> None:
    """AGC off, the chip back to SPI gain control (the index stays where the pins left it)"""
    reg_wr(p, "AGC_CFG", 0)
    agc_pins(p, False)


def decode_agc_stat(v: int) -> dict:
    return {"pulses": v >> 20, "index": (v >> 13) & 0x7F, "entry": (v >> 8) & 31, "fast": (v >> 7) & 1, "cur": v & 0x7F}


def agc_by_entry(p: Pluto, seconds: float = 1.0) -> dict[int, list[int]]:
    """Poll AGC_STAT for `seconds`: the new index of every update by entry (nr: slot, ue: 0); consecutive equal reads count once."""
    out: dict[int, list[int]] = {}
    t0, last = time.time(), None
    while time.time() - t0 < seconds:
        v = reg_rd(p, "AGC_STAT") & 0xFFF80
        if v != last:
            d = decode_agc_stat(v)
            out.setdefault(d["entry"], []).append(d["index"])
        last = v
        if getattr(p, "ctl", None) is not None:
            time.sleep(0.002)
    return out


BURST_RS_THR = 128         # SYNC_CTL[27:20] rs_thr of every TDD receiver (all frames are bursts: grid snap window rs_thr/4 = 32 samples,
                           # confirm window 128). On air 2026-10-28 (v41 slot mode, nr receiving bursts): QPSK e50 / 16-QAM e20 90.1 / 89.9 %
                           # at 32, 97.3 / 93.4 % at 64, 98.0 / 95.7 % at 128 (+-10..20 samples of detector jitter). Role 0 keeps the preset.


def sync_ctl_for_role(base: int, role: int, band: int | None = None) -> int:
    """SYNC_CTL of a board: with a TDD role every frame is a burst: [15] grid_en on, [28] holdoff off (the RTL forces both; set here
    too so the register reads what the receiver gets) and rs_thr BURST_RS_THR; role 0 (continuous) keeps the preset without grid_en,
    with rs_thr NARROW_RS_THR in a narrow band."""
    if role != ROLE_CONT:
        return (base | SYNC_GRID_BIT) & ~(0xFFF << 20) | ((BURST_RS_THR & 0xFF) << 20) | ((TRK_THR & 15) << 28)
    v = base & ~SYNC_GRID_BIT & ~(0xF << 28)
    if narrow(band) and v & (3 << 18):
        v = v & ~(0xFF << 20) | ((NARROW_RS_THR & 0xFF) << 20)
    return v


# narrow band (RX): with the Gold sync TS a one- / two-group band's start lands where the full band's does (sync_compare.py --band 08 /
# 18: mean -13 / std 5-7 samples at margin 46, against -12 full width; the FDD ZC narrow sync needed +30), so no extra margin.
# NARROW_RS_THR: re-sync tolerance of a continuous narrow receiver.
NARROW_MARGIN_ADD = 0
NARROW_RS_THR = 48
# RX digital shift in a narrow band: the level calibration aims the time-domain RMS at RX_TARGET_RMS, but the automatic TX gain puts
# the same power on 1/n of the subcarriers, so the in-band FFT outputs (s16) are sqrt(8 / n) larger than full width and saturate
# (2026-10-28, one group: 18 % of the in-band 16-QAM REs clipped in simulation, EVM -18.6 instead of -21.0 dB; on air one shift step
# less cut the 64-QAM BER from 0.0051 to 0.0032).
NARROW_SHIFT_SUB = 1


def rx_shift_for_band(shift: int, band: int | None) -> int:
    """the RX digital shift for a receiver of `band` (None / 0 / 0xFF = full width): one power-of-two step less in a narrow band"""
    if not narrow(band):
        return shift
    return max(0, shift - NARROW_SHIFT_SUB)


def squelch_exp_for(rms_after_shift: float, margin_db: float = 6.0) -> int:
    """Detector energy squelch exponent: R = sum over 512 samples of |r|^2 >> 9 ~= 2 * rms^2 for the signal after the digital
    shift; require R > 2^sq with sq set `margin_db` below the calibrated frame level (0 = off)."""
    if rms_after_shift <= 0:
        return 0
    # measured on air (single board, three levels): the detector's R at the sync symbol is ~rms^2 / 4 of the shifted samples
    r = (rms_after_shift ** 2 / 4.0) / (10 ** (margin_db / 10))
    return int(min(35, max(0, np.floor(np.log2(max(r, 1.0))))))


def sync_ctl_word(gate: int = 0, conf2: int = 0, adaptive: int = 0, dthr: int = 0, k: int = 3, mm: int = 0, rs: int = 0, rs_thr: int = 0,
                  ho: int = 0, ho_k: int = 3, ho_strict: int = 0) -> int:
    """SYNC_CTL register (kbnn_modem_top register map). gate g: reject detections with second-half energy < first half / 2^g (kills the
    end-of-burst spike); conf2: two samples above threshold open the window; adaptive: window ends when log2(|P|^2/R^2) is `dthr` (Q8,
    0 = 60 = ratio 0.84) below its maximum for k samples (threshold then 40-64, margin ~46); mm: missed frames tolerated; rs / rs_thr:
    deviating detections needed in a row / their size in samples (0 = 24) before a re-sync. ho (VERSION >= 0x0005_0200): post-lock
    holdoff: while blocks decode on the current grid (>= 1 OK block since the lock, < 2^ho_k failed blocks in a row) deviating detections
    are held, late detections ignored and the lock does not time out; ho_k 0..7 -> K = 1..128 blocks (3 = 8). ho_strict (bit 14): also
    hold deviating detections the hysteresis would re-sync on (default 0: they re-sync, which tracks the clock drift between boards;
    strict was 91 % vs 99.8 % at QPSK -30 dB on air). Bit [15] (burst features of a TDD receiver) is set by sync_ctl_for_role(), not here."""
    return ((gate & 3) | ((conf2 & 1) << 2) | ((adaptive & 1) << 3) | ((dthr & 0xFF) << 4) | ((((k - 1) & 3) << 12) if adaptive else 0)
            | ((mm & 3) << 16) | ((rs & 3) << 18) | ((rs_thr & 0xFF) << 20) | (((ho & 1) << 28) | ((ho_k & 7) << 29) | ((ho_strict & 1) << 14) if ho else 0))


# the detector preset adaptive-hys (gate, two-sample open, adaptive plateau end, one missed frame tolerated, rs_thr 32): constants in the
# RTL since VERSION 0x0007_2000, still written for older TDD builds that read SYNC_CTL[19:0]
SYNC_PRESET = sync_ctl_word(gate=1, conf2=1, adaptive=1, k=3, mm=1, rs=2, rs_thr=32)


def add_sync_args(ap) -> None:
    ap.add_argument("--sync-ctl", type=lambda x: int(x, 0), default=None, help="SYNC_CTL register value (default: the adaptive-hys preset), see sync_ctl_word()")
    ap.add_argument("--trk-thr", type=int, default=TRK_THR, help="SYNC_CTL[31:28]: detector threshold in a tracked slot, x 8 / 256 "
                    "(0 = the preset's); its pulses only measure timing / CFO within +-64 samples of the expected start")
    ap.add_argument("--burst-rs-thr", type=int, default=BURST_RS_THR, help="SYNC_CTL[27:20] rs_thr of the TDD receivers (grid snap window = rs_thr / 4 samples)")


def apply_sync_args(args) -> None:
    """SYNC_CTL from --sync-ctl or the preset; --trk-thr / --burst-rs-thr into the role words (sync_ctl_for_role)."""
    global SYNC_CTL, BURST_RS_THR, TRK_THR
    BURST_RS_THR = args.burst_rs_thr
    TRK_THR = args.trk_thr
    SYNC_CTL = SYNC_PRESET if args.sync_ctl is None else args.sync_ctl
    print(f"sync: threshold {args.sync_thr}/256, margin {args.sync_margin}, SYNC_CTL 0x{SYNC_CTL:08x}")


def read_sync_stat(p) -> dict:
    """SYNC_STAT: confirmed frames + tracking measurements, held (0 since VERSION 0x0007_2000: no re-sync hysteresis), lock timeouts"""
    v = reg_rd(p, "SYNC_STAT")
    return {"confirm": v & 0xFFFF, "hold": (v >> 16) & 0xFF, "unlock": (v >> 24) & 0xFF}


def set_modem_regs(p: Pluto, mod: int, eblk: int, iters: int, rx_shift: int, sync_thr: int = None, sync_margin: int = None,
                   squelch_exp: int = 0, sigma2: int | None = None, w_scale: int | None = None, sync_ctl: int | None = None,
                   rep: int = 1) -> None:
    """MCS, the noise/weight constants (SIGMA2 Q4.26 and W_SCALE[15:0] Q8.8 register values; default the fixed 0.01 pair,
    noise_regs_for() / calibrate_sigma2() for measured ones), the RX digital gain (W_SCALE register bits [18:16]), the detector
    energy squelch (W_SCALE bits [24:19], 0 = off) and the sync detector threshold/margin (TONE_AMP register bits [23:16] /
    [31:24]; 0 = RTL defaults)."""
    thr = SYNC_THR_Q8 if sync_thr is None else int(sync_thr)
    mg = SYNC_MARGIN if sync_margin is None else int(sync_margin)
    reg_wr(p, "TONE_AMP", ((mg & 0xFF) << 24) | ((thr & 0xFF) << 16))
    reg_wr(p, "SYNC_CTL", SYNC_CTL if sync_ctl is None else int(sync_ctl))     # harmless on bitstreams without register 49
    if rep > 1 and not reg_rd(p, "VERSION") & FEAT_REP:
        raise SystemExit(f"{p.ip}: VERSION 0x{reg_rd(p, 'VERSION'):08x} has no repetition")
    reg_wr(p, "MCS", (mod & 3) | ((eblk & 63) << 8) | ((iters & 31) << 16) | (rep_code(rep) << 24))
    reg_wr(p, "SIGMA2", SIGMA2_DEFAULT if sigma2 is None else int(sigma2))
    ws = W_SCALE_DEFAULT if w_scale is None else int(w_scale)
    reg_wr(p, "W_SCALE", (ws & 0xFFFF) | ((rx_shift & 7) << 16) | ((squelch_exp & 0x3F) << 19))


RX_RAW_TARGET_RMS = 220.0  # raw 12-bit ADC RMS to aim the RF gain at (-19 dBFS: ~10 dB PAPR headroom before clipping)


def calibrate_rx_gain(p: Pluto, sdr, target_raw_rms: float = RX_RAW_TARGET_RMS, rounds: int = 2) -> float:
    """Manual RF gain from the live raw RX level (MODE 2 raw samples): aim at `target_raw_rms` so OFDM peaks stay clear of the
    ADC rails and the digital shift has a clean signal to scale. The AD936x slow-attack AGC settles 20-30 dB too high for
    this waveform and flaps the frame lock, hence the explicit loop. Returns the gain set."""
    reg_wr(p, "MODE", 2)
    sdr.gain_control_mode_chan0 = "manual"
    old = sdr.rx_buffer_size; sdr.rx_buffer_size = 1 << 13
    gain = float(sdr.rx_hardwaregain_chan0)
    for _ in range(rounds):
        x = sdr.rx(); x = sdr.rx()
        rms = float(np.sqrt(np.mean(np.abs(x.astype(np.complex128)) ** 2)))
        step = 20 * np.log10(target_raw_rms / max(rms, 1.0))
        new = float(min(71.0, max(0.0, round(gain + step))))
        print(f"rx gain calibration: raw rms {rms:.0f} at {gain:.0f} dB -> {new:.0f} dB")
        if new == gain:
            break
        sdr.rx_hardwaregain_chan0 = new; gain = new
        time.sleep(0.2); sdr.rx_destroy_buffer()
    sdr.rx_destroy_buffer(); sdr.rx_buffer_size = old
    return gain


def rx_level_rms(p: Pluto) -> float:
    """RX sample rms of the last received frame from the modem's RX_LEVEL register (sum |I|+|Q| over the 13 symbols =
    14,248 samples after the detector event; mean(|I|+|Q|) = 1.128 * rms for a Gaussian-like OFDM signal). 0 before the first
    detected frame."""
    # the meter window starts at every detector event, including false ones in silence: take the largest of a few reads
    vals = []
    for _ in range(5):
        vals.append(p.get("RX_LEVEL")); time.sleep(0.06)
    return (max(vals) / 14248.0) / 1.128


RX_LEVEL_FLOOR_RMS = 20.0   # a latched level below this is a false detection in silence (noise/DC), not a frame


def rx_level_rms_frame(p: Pluto, settle: float = 0.4, tries: int = 4) -> float:
    """rx_level_rms() guarded against the meter having latched a false detection in the silence between bursts (TDD
    uplink): a reading below RX_LEVEL_FLOOR_RMS is retried a few times before it is reported, so that the calibration never
    treats a near-empty window (rms ~6) as the frame level and jumps the gain by 30 dB (seen about one run in four on 2026-10-27)."""
    rms = 0.0
    for _ in range(tries):
        time.sleep(settle)
        rms = rx_level_rms(p)
        if rms >= RX_LEVEL_FLOOR_RMS:
            return rms
    return rms if rms >= RX_LEVEL_FLOOR_RMS else 0.0


def calibrate_rx_level(p: Pluto, sdr, target_raw_rms: float = RX_RAW_TARGET_RMS, target_rms: float = RX_TARGET_RMS,
                       rounds: int = 6, settle: float = 0.4):
    """Gain + digital shift from the on-chip RX_LEVEL meter while the modem runs in MODE 1 (no raw capture needed, works
    with uplink bursts because the meter integrates exactly one received frame after each detected start). Returns (gain, shift)."""
    sdr.gain_control_mode_chan0 = "manual"
    gain = float(sdr.rx_hardwaregain_chan0)
    last_rms, last_gain = 0.0, gain                     # last real frame level and the gain it was measured at
    for _ in range(rounds):
        rms = rx_level_rms_frame(p, settle)
        if rms < 1.0:                                   # nothing detected: step the gain up (capped: above ~60 dB only noise/DC is left) and retry
            new = min(60.0, gain + 10.0)
            print(f"rx level calibration: no frame detected at {gain:.0f} dB -> {new:.0f} dB")
        else:
            last_rms, last_gain = rms, gain
            new = float(min(62.0, max(0.0, round(gain + 20 * np.log10(target_raw_rms / rms)))))
            print(f"rx level calibration: frame rms {rms:.0f} at {gain:.0f} dB -> {new:.0f} dB")
            if abs(new - gain) <= 1.0:
                gain = new; sdr.rx_hardwaregain_chan0 = new; break
        sdr.rx_hardwaregain_chan0 = new; gain = new
    # final level for the digital shift: must agree (within 2x) with what the gain loop measured, scaled to the final gain.
    # A slot-mode nr hears one ue burst per period and its meter read sometimes misses every frame in the window (rms 28 after
    # the loop had 173-236 at the same gain, 2026-10-27): that would pick shift 7 instead of 4 and cost ~30 points of delivery.
    expect = last_rms * 10 ** ((gain - last_gain) / 20.0) if last_rms > 0 else 0.0
    rms = max(rx_level_rms_frame(p, settle), 1.0)
    for _ in range(3):
        if expect <= 0 or 0.5 * expect <= rms <= 2.0 * expect:
            break
        print(f"rx level calibration: final rms {rms:.0f} disagrees with the loop's {expect:.0f} at {gain:.0f} dB, re-reading")
        rms = max(rx_level_rms_frame(p, settle), 1.0)
    else:
        print(f"rx level calibration: using the loop's level {expect:.0f} instead of the final read {rms:.0f}")
        rms = max(expect, 1.0)
    shift = int(min(7, max(0, round(np.log2(target_rms / rms)))))
    print(f"rx level calibration: rms {rms:.0f} at {gain:.0f} dB -> digital shift {shift} (x{1 << shift}), squelch 2^{squelch_exp_for(rms * (1 << shift))}")
    return gain, shift


def calibrate_rx_shift(p: Pluto, sdr, rx_shift="auto", target_rms: float = RX_TARGET_RMS) -> int:
    """Pick the RX digital left shift (0..7) from the passthrough (MODE 0) sample RMS: the 12-bit ADC data is well below the
    level the RX fixed point was sized for (the equaliser weight (|H|^2 >> 18) is 0 at low level and every block then decodes
    as the all-zero codeword). Measures in MODE 2 (start the TX buffer first so the RX sees the signal); leaves MODE 2."""
    if rx_shift != "auto":
        return int(rx_shift) & 7
    reg_wr(p, "MODE", 2)                 # modem TX keeps running (if a TX buffer is active), RX path raw: measure the real signal
    old = sdr.rx_buffer_size
    sdr.rx_buffer_size = 1 << 13
    x = sdr.rx(); x = sdr.rx()
    sdr.rx_destroy_buffer(); sdr.rx_buffer_size = old
    rms = float(np.sqrt(np.mean(np.abs(x.astype(np.complex128)) ** 2)))
    shift = int(min(7, max(0, round(np.log2(target_rms / max(rms, 1.0))))))
    print(f"rx calibration: passthrough rms {rms:.0f} (rx gain {sdr.rx_hardwaregain_chan0} dB) -> digital shift {shift} (x{1 << shift}, rms {rms * (1 << shift):.0f})")
    return shift


def bytes_to_iq(data: bytes) -> np.ndarray:
    """4 payload bytes per complex sample: I = bytes 0,1 (little endian), Q = bytes 2,3 -> matches the modem."""
    pad = (-len(data)) % 4
    b = np.frombuffer(data + b"\0" * pad, dtype="<i2").reshape(-1, 2)
    return b[:, 0].astype(np.int16) + 1j * b[:, 1].astype(np.int16)


def iq_to_bytes(x: np.ndarray) -> bytes:
    i = np.real(x).astype("<i2"); q = np.imag(x).astype("<i2")
    return np.stack([i, q], axis=1).tobytes()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["radio", "ramp", "loopback", "record", "ensm"])
    ap.add_argument("--ip", default=os.environ.get("PLUTO_IP"))
    ap.add_argument("--fs", type=float, default=7.68e6, help="sample rate (cfg_5m default: 7.68 MSPS; the RTL also runs at 15.36 MSPS for a TX-only or RX-only test)")
    ap.add_argument("--lo", type=float, default=915e6)
    ap.add_argument("--tx-gain", type=float, default=-20.0, help="dB (Pluto: -89.75 .. 0)")
    ap.add_argument("--rx-gain", default="cal", help="dB, 'auto' (AD936x slow attack) or 'cal' (manual, set from the live raw level)")
    ap.add_argument("--mod", type=int, default=1)
    ap.add_argument("--eblk", type=int, default=50, help="coded bits / 64 per block: 50 = rate 1/5 (E=3200, no rate matching), 20 = rate 1/2")
    ap.add_argument("--iters", type=int, default=6)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--rx-shift", default="auto", help="RX digital gain shift 0..7, or auto (from the raw RX RMS in mode 2)")
    ap.add_argument("--rx-target", type=float, default=RX_TARGET_RMS, help="target RX RMS after the shift for --rx-shift auto")
    ap.add_argument("--sync-thr", type=int, default=SYNC_THR_Q8, help="Schmidl-Cox threshold in 1/256 (0 = RTL default 128)")
    ap.add_argument("--sync-margin", type=int, default=SYNC_MARGIN, help="sync margin in samples (0 = RTL default 8)")
    add_sync_args(ap)
    ap.add_argument("--band", type=lambda x: int(x, 0), default=None, help="band (BAND_CFG[7:0], TX and RX): contiguous mask of the 8 subcarrier "
                    "groups of 78 (585 kHz), e.g. 0x18 = the two around the carrier; default full width")
    ap.add_argument("--rs", type=int, default=0, help="RS pilot density: 0 comb4, 1 comb2 (docs/TDD.md section 2)")
    ap.add_argument("--ensm", choices=sorted(ENSM_NAMES), default="off", help="cmd ensm: AD9361 driver ENSM state: off (SPI fdd) or "
                    "fdd_indep (pinctrl_fdd_indep, the modem's pins)")
    ap.add_argument("--out", default=os.path.expanduser("~/data/rx_raw.h5"))
    ap.add_argument("--bnn", default=None, help="BNN symbol-correction image (.kbd) to load and enable for this run (VERSION >= 0x00040000)")
    ap.add_argument("--bnn-zero", action="store_true", help="with --bnn: run the BNN path but add zero corrections (timing test)")
    ap.add_argument("--bnn-keep", action="store_true", help="do not reload: enable the image already in the engine (--bnn gives its .kbd for the modulation)")
    ap.add_argument("--bnn-slow", action="store_true", help="use the ssh + devmem loader even when the kbnn_ctl daemon answers")
    ap.add_argument("--auto-sigma2", action="store_true", help="loopback: set SIGMA2/W_SCALE from the on-chip noise estimate "
                    "(RX_NOISE/RX_SIG) once frames decode, then update every --sigma2-period s")
    ap.add_argument("--sigma2-period", type=float, default=1.0)
    ap.add_argument("--llr-per-nat", type=float, default=LLR_PER_NAT, help="--auto-sigma2: LLR LSB per nat (W_SCALE = 2 A^2 c / sigma2)")
    args = ap.parse_args()
    apply_sync_args(args)
    p = Pluto(args.ip)
    if args.cmd == "ensm":
        set_ensm(p, ENSM_NAMES[args.ensm])
        print(f"{args.ip}: ensm_mode {ENSM_DRIVER[ENSM_NAMES[args.ensm]]}")
        return
    ident = p.read(BASE)
    if ident != 0x4B424E4E:
        raise SystemExit(f"kbnn modem not found at 0x43C00000 (read 0x{ident:08x}); load the bitstream first")
    print(f"modem VERSION 0x{p.read(BASE + 4):08x}")
    need_tdd(p)
    if args.cmd in ("loopback", "record") and driver_is_tdd(p):
        raise SystemExit(f"{args.ip}: the AD9361 driver is in TDD (the removed ENSM mode 2): reboot the board")
    sdr = open_radio(args.ip, args.fs, args.lo, args.tx_gain, args.rx_gain)
    if args.cmd == "radio":
        print(f"LO {sdr.rx_lo/1e6:.3f} MHz, fs {sdr.sample_rate/1e6:.3f} MSPS, tx gain {sdr.tx_hardwaregain_chan0} dB, rx gain {sdr.rx_hardwaregain_chan0}")
        reg_wr(p, "MODE", 0)
        return
    if args.cmd == "ramp":
        reg_wr(p, "MODE", 3)
        sdr.rx_buffer_size = 1 << 16
        x = sdr.rx()
        words = (np.real(x).astype(np.int64) & 0xFFFF) | ((np.imag(x).astype(np.int64) & 0xFFFF) << 16)
        d = np.diff(words)
        print(f"ramp: {len(words)} words, first 0x{words[0]:08x}, {np.sum(d != 1)} discontinuities (expect 0)")
        reg_wr(p, "MODE", 0)
        return
    reg_wr(p, "MODE", 0)
    set_modem_regs(p, args.mod, args.eblk, args.iters, 0, args.sync_thr, args.sync_margin, sync_ctl=sync_ctl_for_role(SYNC_CTL, ROLE_CONT, args.band))
    check_band(args.band or 0)
    check_pattern(args.rs)
    bpf = blocks_per_frame(args.mod, args.eblk, args.band, args.rs)
    if bpf < 1:
        raise SystemExit(f"mod {args.mod} eblk {args.eblk} fits no code block into a frame (band 0x{args.band or 0xFF:02x}, rs {args.rs})")
    print(f"band 0x{args.band or 0xFF:02x} (subcarriers {band_k_range(args.band or 0)}), rs {args.rs}: {bpf} blocks per frame")
    set_rx_mcs(p, None)
    set_band_cfg(p, args.band or 0, args.rs)
    set_tdd(p, ROLE_CONT)                                # continuous: no slots (a stale role would gate the own TX)
    setup_bnn(p, args.bnn, args.bnn_zero, args.bnn_keep, fast=not args.bnn_slow)
    reg_wr(p, "MODE", 2)
    # payload: deterministic pseudo-random bytes so the receiver side can be checked
    rng = np.random.default_rng(1)
    payload = rng.integers(0, 256, 78 * 20000).astype(np.uint8).tobytes()
    sdr.tx_cyclic_buffer = True
    sdr.tx(bytes_to_iq(payload[:78 * 2000]) * 1.0)    # cyclic: 156 kB of payload repeating
    time.sleep(0.3)
    if args.rx_gain == "cal":
        calibrate_rx_gain(p, sdr)
    shift = calibrate_rx_shift(p, sdr, args.rx_shift, args.rx_target)
    if narrow(args.band):
        args.sync_margin += NARROW_MARGIN_ADD
        if args.rx_shift == "auto":
            shift = rx_shift_for_band(shift, args.band)
            print(f"narrow band: digital shift {shift} (one step less than the total-power rule, see NARROW_SHIFT_SUB)")
    set_modem_regs(p, args.mod, args.eblk, args.iters, shift, args.sync_thr, args.sync_margin, sync_ctl=sync_ctl_for_role(SYNC_CTL, ROLE_CONT, args.band))
    reg_wr(p, "MODE", 2 if args.cmd == "record" else 1)
    # a narrow band decodes ~1/8 of the bytes: a 64k-word buffer would outlast the libiio timeout
    sdr.rx_buffer_size = 1 << (13 if narrow(args.band) and args.cmd == "loopback" else 16)
    upd = None
    if args.auto_sigma2 and args.cmd == "loopback":
        time.sleep(0.3)
        npil = npil_for(args.band, args.rs)
        calibrate_sigma2(p, llr_per_nat=args.llr_per_nat, npil=npil)
        if npil is not None:
            upd = Sigma2Updater(args.ip, args.sigma2_period, llr_per_nat=args.llr_per_nat, npil=npil)
    t0 = time.time(); got = bytearray(); nbuf = 0
    ok0, bad0, idle0 = reg_rd(p, "RX_OK"), reg_rd(p, "RX_BAD"), reg_rd(p, "RX_IDLE")
    while time.time() - t0 < args.seconds:
        x = sdr.rx(); nbuf += 1
        if args.cmd == "loopback":
            got += iq_to_bytes(x)
        else:
            got += x.astype(np.complex64).tobytes()
    dt = time.time() - t0
    if upd is not None:
        upd.stop()
        if upd.history:
            print(f"auto sigma2: {len(upd.history)} updates, last {upd.history[-1]:.5f}, range {min(upd.history):.5f}..{max(upd.history):.5f}")
    ok1, bad1, idle1 = reg_rd(p, "RX_OK"), reg_rd(p, "RX_BAD"), reg_rd(p, "RX_IDLE")
    print(f"frames synced {reg_rd(p, 'RX_FRAMES')}, tx blocks {reg_rd(p, 'TX_BLOCKS_SENT')} (idle {reg_rd(p, 'TX_IDLE')}), "
          f"rx blocks ok {ok1-ok0} bad {bad1-bad0} idle {idle1-idle0} in {dt:.1f} s, cfo_inc {reg_rd(p, 'RX_CFO')}, cpe {reg_rd(p, 'RX_CPE')}, "
          f"rx_overruns {reg_rd(p, 'RX_OVERRUNS')} tx_underruns {reg_rd(p, 'TX_UNDERRUNS')} status 0x{reg_rd(p, 'STATUS'):x}")
    if p.get("VERSION") >= BNN_VERSION:
        from pluto_bnn import status as bnn_status
        print("bnn after run:", bnn_status(p))
    if args.cmd == "loopback":
        blocks = ok1 - ok0
        print(f"goodput {blocks * 78 * 8 / dt / 1e3:.1f} kbit/s payload; block error rate {(bad1-bad0) / max(1, (ok1-ok0) + (bad1-bad0)):.3f}; "
              f"{len(got)} bytes pulled through the RX DMA ({nbuf} buffers)")
        # verify content: find payload segments in the received stream
        seg = payload[:78]
        print(f"first payload segment found at byte {bytes(got).find(seg)} of the RX stream")
    else:
        import h5py
        with h5py.File(args.out, "w") as h5:
            h5.create_dataset("iq", data=np.frombuffer(bytes(got), dtype=np.complex64))
            h5.attrs.update(dict(fs=args.fs, lo=args.lo, mod=args.mod, eblk=args.eblk, tx_gain=args.tx_gain, band=args.band or 0xFF,
                                 rs=args.rs, ts=1, role="continuous"))
        print(f"wrote {args.out}")
    reg_wr(p, "MODE", 0)
    sdr.tx_destroy_buffer()


if __name__ == "__main__":
    main()
