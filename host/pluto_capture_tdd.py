#!/usr/bin/env python3
"""Record raw ADC samples on one board while the TDD link runs (VERSION 0x0007_0000, docs/TDD.md), e.g. training data.

    python host/pluto_capture_tdd.py --devices A=nr:0x1,B=ue:0x6 --rec B --mod 1 --eblk 20 --seconds 2 --out ~/data/tdd_B.h5
    python host/pluto_capture_tdd.py --devices A=nr:0x1,B=ue:0x6 --rec C --ip-C ADDRESS --out ~/data/tdd_C.h5   # passive
The link is set up as in host/pluto_link_test.py (same plan / band / pattern / MCS / ENSM options, the ues start first, RX_LEVEL
calibration). Then the recording board --rec switches to MODE 2: the modem keeps transmitting and its TDD slot logic and receiver keep
running (a ue stays referenced and keeps transmitting its slots, the nr keeps its superframe), only the RX DMA carries the raw ADC
samples. A board outside --devices is a passive recorder: role 0, FDD-independent pins with TX off, MODE 0 (passthrough), RF gain from
the raw burst level.

The samples are recorded on the board itself (iio_readdev into its RAM-backed /tmp, then fetched through ssh): a host-side pyadi
rx() loop loses the samples between its buffers. The recording is then checked (--no-check skips it): the sync symbols (the Gold
sync TS of the band, band_golden.sync_grid16) are located with a matched filter and every frame start must lie on the superframe's
slot grid: slot 0's pair at symbols 0 and 14, slot s at L0 + (s - 1) L symbols (L0 = 28 + GS, L = 14 + GS), anchored on each
slot-0 pair; +-2 samples (--tol) plus 5 ppm drift since the anchor for the nr's frames, +-(--ue-tol) for the ues' (their timing follows
their own detector and TA). An off-grid frame start is a dropped stretch; gaps, the modem's ADC-overflow flag and the sample count
go into the attributes (gaps, contiguous) together with the plan, the roles, band, rs, ts, MCS, payload seeds and the ENSM mode.
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim", "golden"))
from pluto_link_test import add_link_args, parse_link_args, start_link  # noqa: E402
from pluto_modem_test import (open_radio, set_tdd, set_band_cfg, set_ensm, need_tdd, superframe_symbols, slot_start_symbol,  # noqa: E402
                              band_k_range, ROLE_CONT, ENSM_OFF, ENSM_FDD_INDEP, RX_RAW_TARGET_RMS, SYM, FRAME_SYM)
from pluto_regs import Pluto  # noqa: E402

RX_DEV = "cf-ad9361-lpc"   # the Pluto's RX stream device (channels voltage0 = I, voltage1 = Q, s16 each)
DRIFT = 5e-6               # sample-clock offset allowance between the boards, per sample since the last slot-0 anchor


def board_capture(p: Pluto, nsamples: int, remote: str = "/tmp/kbnn_capture.bin", buf: int = 1 << 18) -> np.ndarray:
    """Record `nsamples` complex samples on the board with iio_readdev (contiguous: the board keeps up with 7.68 MS/s into tmpfs),
    fetch the file and delete it. The host must not hold an RX buffer on the device meanwhile (sdr.rx_destroy_buffer())."""
    out = p.sh(f"iio_readdev -b {buf} -s {nsamples} {RX_DEV} voltage0 voltage1 > {remote} 2>/tmp/kbnn_capture.err; echo rc=$?; cat /tmp/kbnn_capture.err")
    if "rc=0" not in out:
        raise SystemExit(f"{p.ip}: iio_readdev failed: {out.strip()}")
    # fetch through an exec channel (the Pluto's dropbear has no sftp server)
    _, out, _ = p.c.exec_command(f"cat {remote}")
    chunks = []
    while True:
        b = out.read(1 << 20)
        if not b:
            break
        chunks.append(b)
    p.sh(f"rm -f {remote} /tmp/kbnn_capture.err")
    raw = np.frombuffer(b"".join(chunks), dtype="<i2")
    if len(raw) < 2 * nsamples:
        print(f"warning: {len(raw) // 2} of {nsamples} samples recorded")
    return (raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)).astype(np.complex64)


def sync_reference(band: int, n: int = 1024) -> np.ndarray:
    """time-domain sync symbol body (symbol 0: Gold QPSK on the even subcarriers of the band, the sync TS)"""
    from band_golden import sync_grid16  # noqa: E402  (sim/golden, bit-exact with kbnn_tx_grid)
    g = sync_grid16(n, 624, band)
    return np.fft.ifft(np.array([complex(a, b) for a, b in g])) * n


def locate_frames(iq: np.ndarray, band: int, thr: float = 0.6) -> list[int]:
    """frame starts (sync symbol body positions) from a normalised matched filter"""
    n = 1024
    r = sync_reference(band, n)
    rf = np.sum(np.abs(r) ** 2)
    L = 1 << 20
    peaks: list[int] = []
    for s0 in range(0, len(iq) - n, L - n):
        seg = iq[s0:s0 + L].astype(np.complex64)
        c = np.fft.ifft(np.fft.fft(seg, L) * np.conj(np.fft.fft(r, L)))[:len(seg) - n]
        e = np.sqrt(np.convolve(np.abs(seg) ** 2, np.ones(n), "valid"))[:len(c)]
        m = np.abs(c) / (e * np.sqrt(rf) + 1e-9)
        for i in np.flatnonzero(m > thr):
            lo, hi = max(0, i - 600), min(len(m), i + 600)
            if m[i] == m[lo:hi].max() and (not peaks or s0 + i - peaks[-1] > 600):
                peaks.append(s0 + i)
    return peaks


def check_slot_grid(peaks: list[int], p_slots: int, gs: int, nr_mask: int, tol: int = 2, ue_tol: int = 16) -> tuple[int, list[int], int]:
    """Every frame start must lie on the slot grid of the last slot-0 pair (two starts exactly 14 symbols apart): offsets 0, 14 symbols
    (slot 0) and slot_start_symbol(s) for s = 1..P-1, +-tol (+ DRIFT x distance) for the nr's slots, +-ue_tol for the others.
    Returns (anchors found, positions of off-grid starts = dropped stretches, starts before the first anchor)."""
    sf = superframe_symbols(p_slots, gs) * SYM
    grid = [(0, True), (FRAME_SYM * SYM, True)] + [(slot_start_symbol(s, gs) * SYM, bool(nr_mask >> s & 1)) for s in range(1, p_slots)]
    anchor, anchors, gaps, before = None, 0, [], 0
    for i, a in enumerate(peaks):
        if i + 1 < len(peaks) and abs(peaks[i + 1] - a - FRAME_SYM * SYM) <= tol:
            if anchor is not None and abs(((a - anchor + sf // 2) % sf) - sf // 2) > tol + DRIFT * (a - anchor):
                gaps.append(int(a))                     # the grid moved: samples were dropped before this pair
            anchor = a; anchors += 1
            continue
        if anchor is None:
            before += 1
            continue
        ph = (a - anchor) % sf
        dev = min(((abs(ph - g), nr) for g, nr in grid), key=lambda x: x[0])
        if dev[0] > (tol + DRIFT * (a - anchor) if dev[1] else ue_tol):
            gaps.append(int(a))
    return anchors, gaps, before


def raw_gain(sdr, target: float = RX_RAW_TARGET_RMS, rounds: int = 4) -> float:
    """manual RF gain from the raw burst level (MODE 0): RMS of the loudest 10 % of the symbols of a buffer that spans a superframe"""
    sdr.gain_control_mode_chan0 = "manual"
    old = sdr.rx_buffer_size; sdr.rx_buffer_size = 1 << 17
    gain = float(sdr.rx_hardwaregain_chan0)
    for _ in range(rounds):
        x = sdr.rx(); x = sdr.rx()
        e = np.mean(np.abs(x[:len(x) // SYM * SYM].astype(np.complex128)).reshape(-1, SYM) ** 2, axis=1)
        rms = float(np.sqrt(np.mean(np.sort(e)[-max(1, len(e) // 10):])))
        new = float(min(71.0, max(0.0, round(gain + 20 * np.log10(target / max(rms, 1.0))))))
        print(f"rx gain (raw bursts): rms {rms:.0f} at {gain:.0f} dB -> {new:.0f} dB")
        if abs(new - gain) <= 1:
            break
        sdr.rx_hardwaregain_chan0 = new; gain = new
        time.sleep(0.2); sdr.rx_destroy_buffer()
    sdr.rx_destroy_buffer(); sdr.rx_buffer_size = old
    return gain


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, allow_abbrev=False)
    add_link_args(ap)
    ap.add_argument("--tag", default="", help="geometry / session tag stored as attribute 'geometry' (e.g. g2: boards 2.5 ft apart, C in the middle)")
    ap.add_argument("--rec", default="B", help="recording board: a board of --devices (MODE 2) or a passive one (MODE 0, --ip-NAME)")
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--out", default=os.path.expanduser("~/data/tdd_rx_B.h5"))
    ap.add_argument("--no-check", action="store_true", help="skip the slot-grid (dropped samples) check of the recording")
    ap.add_argument("--tol", type=int, default=2, help="slot-grid tolerance of the nr's frames in samples (+ 5 ppm drift)")
    ap.add_argument("--ue-tol", type=int, default=16, help="slot-grid tolerance of the ues' frames in samples (their own detector timing + TA)")
    args, devices, ips = parse_link_args(ap)
    rec_name = args.rec.upper()
    passive = rec_name not in [d[0] for d in devices]
    if passive and rec_name not in ips:
        raise SystemExit(f"passive recorder {rec_name} has no address: --ip-{rec_name} ADDR")
    prx = None
    if passive:                                          # before the link: the driver mode change re-initialises the AD9361
        prx = Pluto(ips[rec_name])
        need_tdd(prx)
        prx.set("MODE", 0)
        set_ensm(prx, ENSM_FDD_INDEP)
        set_band_cfg(prx, args.band, args.rs)
        set_tdd(prx, ROLE_CONT)
    boards, nr, ues = start_link(args, devices, ips)
    try:
        if passive:
            sdr = open_radio(ips[rec_name], args.fs, args.f, -89.75, 30.0 if args.rx_gain == "cal" else float(args.rx_gain))
            if args.rx_gain == "cal":
                raw_gain(sdr)
            p, role, mode = prx, "passive", 0
        else:
            brd = [b for b in boards if b.name == rec_name][0]
            sdr, p, role, mode = brd.sdr, brd.p, brd.role, 2
            p.set("MODE", 2)                             # raw ADC to the DMA; TX, slot logic and receiver keep running
        sdr.rx_destroy_buffer()                          # the board records the stream itself
        time.sleep(0.2)
        dovf0 = p.get("STATUS") & 1
        nsamp = int(round(args.seconds * args.fs))
        t0 = time.time()
        iq = board_capture(p, nsamp)
        dovf1 = p.get("STATUS") & 1
        regs = {k: p.get(k) for k in ("TDD_CFG", "TDD_TXMASK", "TDD_RXMASK", "TDD_TIME", "BAND_CFG", "MCS", "RX_MCS", "TDD_STAT", "VERSION", "RX_LEVEL", "SIGMA2", "W_SCALE", "AGC_STAT")}
        stats = {b.name: b.p.get("TDD_STAT") for b in boards}
    finally:
        for b in boards:
            b.shutdown()
        if prx is not None:
            prx.set("MODE", 0)
    print(f"recorded {len(iq)} samples on {rec_name} ({role}, MODE {mode}) in {time.time() - t0:.1f} s (incl. transfer); modem ADC overflow flag "
          f"{dovf0} -> {dovf1}" + (" (sticky until the next modem reset: a flag set before the capture says nothing)" if dovf0 else ""))
    nr_mask = [d[2] for d in devices if d[1] == "nr"][0]
    anchors, gaps, before, nframes = 0, [], 0, 0
    if not args.no_check:
        peaks = locate_frames(iq, args.band)
        nframes = len(peaks)
        anchors, gaps, before = check_slot_grid(peaks, args.slots, args.guard, nr_mask, args.tol, args.ue_tol)
        print(f"check: {nframes} frames located, {anchors} slot-0 anchors, {before} before the first anchor, {len(gaps)} off the slot grid"
              + (f" at samples {gaps[:10]}" if gaps else " -> contiguous"))
    rms = float(np.sqrt(np.mean(np.abs(iq) ** 2)))
    k_lo, k_hi = band_k_range(args.band)
    import h5py
    with h5py.File(args.out, "w") as h5:
        h5.create_dataset("iq", data=iq)
        h5.attrs.update(dict(
            fs=args.fs, lo=args.f, recorder=rec_name, rec_ip=ips[rec_name], role=role, rec_mode=mode,
            plan=",".join(f"{n}={r}:0x{t:x}:0x{x:x}" for n, r, t, x in devices), p_slots=args.slots, guard=args.guard,
            superframe_samples=superframe_symbols(args.slots, args.guard) * SYM, band=args.band, band_k_lo=k_lo, band_k_hi=k_hi,
            rs=args.rs, ts=1, ensm="fdd_indep", rx_off_tx=1, mod=args.mod, eblk=args.eblk, ul_mod=args.ul_mod,
            ul_eblk=args.ul_eblk, seeds=",".join(f"{b.name}={b.seed}" for b in boards), tx_gain=args.tx_gain,
            ta=",".join(f"{b.name}={b.ta}" for b in ues), tdd_stat=",".join(f"{k}=0x{v:08x}" for k, v in stats.items()),
            rx_gain=float(sdr.rx_hardwaregain_chan0), recorder_tool="iio_readdev on the board", frames_located=nframes,
            slot0_anchors=anchors, gaps=len(gaps), contiguous=int(not args.no_check and not gaps and len(iq) == nsamp),
            adc_overflow_flag=dovf1 - dovf0, raw_rms=rms, raw_peak=float(np.max(np.abs(iq))),
            geometry=args.tag, **{"reg_" + k.lower(): v for k, v in regs.items()}))
    print(f"wrote {args.out}: {len(iq)} samples ({len(iq) / args.fs:.2f} s), raw rms {rms:.1f}, peak {np.max(np.abs(iq)):.0f}, "
          f"rx gain {sdr.rx_hardwaregain_chan0} dB")


if __name__ == "__main__":
    main()
