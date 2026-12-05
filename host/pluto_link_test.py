#!/usr/bin/env python3
"""Over-the-air TDD link test for the kbnn modem (VERSION 0x0007_0000, docs/TDD.md): one nr and one or more ues on one carrier.

  python host/pluto_link_test.py --seconds 10                                   # A = nr (slot 0), B = ue (slots 1, 2), P = 3
  python host/pluto_link_test.py --devices A=nr:0x1,B=ue:0x2 --slots 2          # 2 : 1 DL / UL, lowest latency
  python host/pluto_link_test.py --devices A=nr:0x1,B=ue:0x6,C=ue:0x18 --slots 5 --ip-C ADDRESS
  python host/pluto_link_test.py --mod 1 --eblk 20 --ul-mod 2 --ul-eblk 14 --rs 1
  python host/pluto_link_test.py --ta-loop --seconds 10                         # bench TA calibration from the nr's TDD_ULOFF first

--devices NAME=nr:TXMASK|ue:TXMASK[:RXMASK],... (hex slot masks, bit s = slot s): exactly one nr, its mask contains slot 0 (two frames
back to back, the ues' timing reference); ues never use slot 0; TX masks disjoint. Default RX masks: a ue receives the nr's slots, the
nr every ue slot. Superframe = --slots P slots of one frame + --guard GS symbols (slot 0: two frames + GS). Every board gets the same
plan, band (--band, TX and RX) and RS density (--rs), TX and RX LO = --f. MCS per direction: --mod / --eblk downlink (nr TX, ue RX),
--ul-mod / --ul-eblk uplink (default: the downlink's). The AD9361 driver runs `pinctrl_fdd_indep`: the modem's ENSM pins power the TX
chain only in the own slots and the RX chain off during them. The ues start first (MODE 1: they reference on the nr's slot 0, then transmit), then the nr; RF gain / digital shift come
from the on-chip RX_LEVEL meter (ues first, on the nr's slot 0). Board addresses: --ip-NAME ADDR (--a-ip / --b-ip / --c-ip for A, B, C);
--ta-NAME N: timing advance of ue NAME in samples (TDD_CFG[31:20], s12; --ta-loop measures it on the bench).

Each board runs MODE 1 (payload bytes through the TX DMA, decoded bytes back through the RX DMA, 4 bytes per 32-bit sample slot) with
a pseudo-random payload seeded by its position in --devices (1, 2, ...), so the bytes a receiver pulls are checked against the
transmitter's payload. Report per direction: delivered = the receiver's RX_OK / the transmitter's TX_BLOCKS_SENT (the nr's RX_OK
mixes its ues: with several ues the uplink count is the payload-attributed lower bound), Mbit/s over the receiver's register window,
TDD_STAT of every board and the nr's TDD_ULOFF per ue (offset of the received frame starts against the slot grid, samples, > 0 = late).
AGC (default on with VERSION feature 0x4000, --no-agc: the calibrated gain stays fixed): after the RX_LEVEL calibration every board's
fabric AGC takes over the AD9363 gain through the CTRL_IN pins, per received slot (the nr: one gain per ue), docs/TDD.md section 3.6;
the report adds the CTRL_IN pulses, the chip index against the fabric's copy and the nr's index per ue.
Register access is ssh+devmem (host/pluto_regs.py) or the kbnn_ctl daemon (PLUTO_CTL=udp); sample streams use pyadi-iio.
"""
from __future__ import annotations

import argparse
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pluto_regs import Pluto, decode_debug, REGS, tdd_stat_str, FEAT_SLOT_RX, FEAT_AGC  # noqa: E402
import pluto_modem_test as pmt  # noqa: E402
from pluto_modem_test import (bytes_to_iq, iq_to_bytes, open_radio, calibrate_rx_level, rx_level_rms, squelch_exp_for, set_modem_regs,  # noqa: E402
                              setup_bnn, SYNC_THR_Q8, SYNC_MARGIN, add_sync_args, apply_sync_args, calibrate_sigma2, Sigma2Updater,
                              parse_devices, resolve_rx_masks, validate_tdd_plan, plan_text, direction_mbps, set_tdd, set_ta, get_ta,
                              set_band_cfg, set_rx_mcs, set_ensm, need_tdd, uloff_by_owner, sync_ctl_for_role, check_band, check_pattern, occupied_edges, check_rep,
                              npil_for, blocks_per_frame, rx_shift_for_band, narrow, ROLE_OF, ROLE_NR, ENSM_FDD_INDEP, P_DEFAULT, GS_DEFAULT)

SEG = 78                      # payload bytes per LDPC block (one 78-byte segment per block)
CYCLIC_SEGS = 2000            # TX cyclic buffer: 2000 segments = 156 kB of payload repeating


def payload_for(seed: int) -> bytes:
    rng = np.random.default_rng(seed)
    return rng.integers(0, 256, SEG * CYCLIC_SEGS).astype(np.uint8).tobytes()


def match_stream(got: bytes, ref: bytes) -> tuple[int, int, int]:
    """Match complete payload segments at the transmitter's arbitrary cyclic DMA byte phase."""
    from payload_match import match_stream as match_payload
    return match_payload(got, ref)


class Board:
    COUNTERS = ("TX_SYMBOLS", "TX_BLOCKS_SENT", "TX_IDLE", "TX_UNDERRUNS", "RX_FRAMES", "RX_OK", "RX_BAD", "RX_IDLE", "RX_OVERRUNS", "RX_CFO",
                "RX_CPE", "SYNC_STAT", "TDD_STAT", "AGC_STAT")

    def __init__(self, name: str, ip: str, role: str, txmask: int, rxmask: int, args, seed: int):
        self.name, self.ip, self.role, self.txmask, self.rxmask, self.seed = name, ip, role, txmask, rxmask, seed
        self.nr = role == "nr"
        self.p = Pluto(ip)
        ident = self.p.get("ID")
        if ident != 0x4B424E4E:
            raise SystemExit(f"{name} ({ip}): kbnn modem not found at 0x43C00000 (read 0x{ident:08x}); load the bitstream first")
        need_tdd(self.p)
        self.version = self.p.get("VERSION")
        self.p.set("MODE", 0)
        set_ensm(self.p, ENSM_FDD_INDEP)
        if self.version & FEAT_AGC:
            pmt.agc_stop(self.p)                         # SPI gain control for the calibration (a previous run may have left the pins on)
        tx_gain = dict((k, float(v)) for k, v in (kv.split("=") for kv in args.tx_gain_dev.split(",") if kv)).get(name, args.tx_gain)
        self.sdr = open_radio(ip, args.fs, args.f, tx_gain, args.rx_gain)     # one carrier: TX LO = RX LO
        try:
            # libiio's network backend waits only half the value given here (measured on the boards: 4000 -> 2.0 s,
            # 10000 -> 5.0 s, default 2.5 s), and a timed-out refill loses the block in flight, so the effective time must
            # exceed the buffer fill time of the slowest receiver (a receiver of one slot per superframe decodes a few 10 kB/s).
            # 2 x --rx-timeout -> --rx-timeout seconds of real waiting.
            self.sdr._ctx.set_timeout(int(2 * args.rx_timeout * 1000))
        except Exception:
            pass
        self.payload = payload_for(seed)
        self.got = bytearray()
        self.nbuf = 0
        self.timeouts = 0
        self.upd = None
        self.ta = getattr(args, f"ta_{name.lower()}", None) or 0
        self.agc = args.agc and bool(self.version & FEAT_AGC)
        if args.agc and not self.agc:
            print(f"{name}: VERSION 0x{self.version:08x} has no AGC: fixed gain")

    # MCS per direction: the nr transmits the downlink and receives the uplink, a ue the reverse
    def tx_mcs(self, args) -> tuple[int, int, int]:
        return (args.mod, args.eblk, args.rep) if self.nr else (args.ul_mod, args.ul_eblk, args.ul_rep)

    def rx_mcs(self, args) -> tuple[int, int, int]:
        return (args.ul_mod, args.ul_eblk, args.ul_rep) if self.nr else (args.mod, args.eblk, args.rep)

    def modem_regs(self, args, shift: int, squelch: int = 0) -> None:
        tm, te, tr = self.tx_mcs(args)
        ctl = sync_ctl_for_role(pmt.SYNC_CTL, ROLE_OF[self.role], args.band)
        margin = args.sync_margin + (pmt.NARROW_MARGIN_ADD if narrow(args.band) else 0)
        set_modem_regs(self.p, tm, te, args.iters, shift, args.sync_thr, margin, squelch, sync_ctl=ctl, rep=tr)
        rm, re, rr = self.rx_mcs(args)
        set_rx_mcs(self.p, None if (rm, re, rr) == (tm, te, tr) else (rm, re, args.iters, rr))

    def regs(self) -> dict[str, int]:
        """Only the counters the report needs (each read is an ssh+devmem round trip, ~0.1 s); all boards are snapshotted back to
        back so that their windows coincide — the delivered/transmitted ratio compares one board's RX with another's TX. The
        snapshot time is kept in key "t" (the rate window of a board is the time between its two snapshots, not the pull time)."""
        r = {k: self.p.get(k) for k in self.COUNTERS}
        r["t"] = time.time()
        return r

    def program(self, args, n_ues: int) -> None:
        self.n_ues = n_ues
        """MODE 0, MCS / sync, band + pilot pattern, RE masks off, BNN, the TDD plan (TDD_CFG last), the cyclic payload."""
        self.p.set("MODE", 0)
        self.modem_regs(args, 0)
        set_band_cfg(self.p, args.band, args.rs)
        setup_bnn(self.p, args.bnn, args.bnn_zero, args.bnn_keep, fast=not args.bnn_slow)
        set_tdd(self.p, ROLE_OF[self.role], args.slots, args.guard, self.txmask, self.rxmask, ul_multi=self.nr and n_ues > 1,
                ta=0 if self.nr else self.ta, lead=args.lead, tail=args.tail, rxtail=args.rxtail)
        self.sdr.rx_buffer_size = args.rx_buffer
        if self.txmask:
            self.sdr.tx_cyclic_buffer = True
            self.sdr.tx(bytes_to_iq(self.payload) * 1.0)

    def calibrate(self, args) -> None:
        """RF gain and RX digital shift from the on-chip RX_LEVEL meter (MODE 1, the peers transmitting), then re-arm MODE 1."""
        print(f"{self.name}: ", end="")
        if args.rx_gain != "cal":
            self.sdr.gain_control_mode_chan0 = "manual"; self.sdr.rx_hardwaregain_chan0 = float(args.rx_gain)
        gain, shift = calibrate_rx_level(self.p, self.sdr, target_rms=args.rx_target)
        if self.agc:
            # the AGC holds every received slot at the calibration's raw target: one digital shift and squelch for all of them
            shift = int(min(7, max(0, round(np.log2(args.rx_target / pmt.RX_RAW_TARGET_RMS)))))
            if args.rx_shift != "auto":
                shift = int(args.rx_shift) & 7
            elif narrow(args.band):
                shift = rx_shift_for_band(shift, args.band)
            sq = squelch_exp_for(pmt.RX_RAW_TARGET_RMS * (1 << shift)) if args.squelch < 0 else args.squelch
            self.modem_regs(args, shift, sq)
            self.p.set("MODE", 0); time.sleep(0.05); self.p.set("MODE", 1)
            a = pmt.agc_start(self.p, pmt.RX_RAW_TARGET_RMS, gain)
            if args.squelch < 0:                         # noise-referenced (the RTL raises it with the gain above the seed)
                time.sleep(0.3)
                sq, snr = pmt.agc_squelch(self.p, shift, npil_for(args.band, args.rs))
                self.p.set("W_SCALE", (self.p.get("W_SCALE") & ~(0x3F << 19)) | ((sq & 0x3F) << 19))
            else:
                snr = None
            print(f"{self.name}: AGC on: seed index {a['seed']} (gain {gain:.0f} dB), index max {a['idx_max']}, ramp max {a['ramp_max']}, target L {a['target']}, "
                  f"digital shift {shift}, squelch 2^{sq}" + (f" (pilot SNR {snr:.1f} dB + {pmt.AGC_SQ_MARGIN_DB:.0f} dB margin)" if snr is not None else ""))
            return
        if self.nr and getattr(self, "n_ues", 1) > 1 and args.rx_gain == "cal":
            # several ues: the loop calibrated on whichever ue's frame the meter latched last. Centre the gain between the weakest
            # and the strongest (RX_LEVEL latches every received frame: a dozen reads spread over superframes see all ues), so the
            # weak one keeps its equaliser weights (|H|^2 >> 18 underflows -> all-zero codeword) and its squelch margin (on air,
            # A=nr B 0x2 C 0x8: calibrated on C at 22 dB, every B block decoded bad)
            lvs = [v for v in ((time.sleep(0.05), rx_level_rms(self.p))[1] for _ in range(12)) if v > 0]
            lvs = [v for v in lvs if v > 0.05 * max(lvs)] if lvs else lvs       # a read that caught no frame
            if lvs and max(lvs) > 2 * min(lvs):
                adj = float(round(20 * np.log10(pmt.RX_RAW_TARGET_RMS / np.sqrt(min(lvs) * max(lvs)))))
                gain = float(min(62.0, max(0.0, gain + adj)))
                self.sdr.rx_hardwaregain_chan0 = gain
                weak = min(lvs) * 10 ** (adj / 20)
                shift = int(min(7, max(0, round(np.log2(args.rx_target / (weak * np.sqrt(max(lvs) / min(lvs))) )))))
                print(f"{self.name}: ue levels {min(lvs):.0f}..{max(lvs):.0f} -> gain {gain:.0f} dB, shift {shift}")
        if args.rx_shift != "auto":
            shift = int(args.rx_shift) & 7
        elif narrow(args.band):
            shift = rx_shift_for_band(shift, args.band)     # narrow band: in-band FFT outputs would saturate
            print(f"{self.name}: narrow band -> digital shift {shift}")
        # squelch 6 dB below the frame level; an nr hearing several ues takes the weakest one (RX_LEVEL latches the last detected
        # frame: the minimum of a dozen reads spread over superframes). On air (A=nr, B 0x6, C 0x18) the nr calibrated on the
        # stronger C squelched every frame of B (UL B 0 %, b4 and b5 alike; with the order swapped both decoded)
        lv = rx_level_rms(self.p)
        if self.nr and getattr(self, "n_ues", 1) > 1:
            lvs = [lv] + [(time.sleep(0.05), rx_level_rms(self.p))[1] for _ in range(11)]
            lvs = [v for v in lvs if v > 0]
            lv = min([v for v in lvs if v > 0.05 * max(lvs)] or [lv]) if lvs else lv
        sq = squelch_exp_for(lv * (1 << shift)) if args.squelch < 0 else args.squelch
        self.modem_regs(args, shift, sq)
        self.p.set("MODE", 0); time.sleep(0.05); self.p.set("MODE", 1)     # re-arm with the final shift
        if self.nr and len(getattr(self, "ue_masks", [])) > 1 and self.version & FEAT_SLOT_RX and args.slot_rx:
            self.slot_rx_cal(args)

    def slot_rx_cal(self, args) -> None:
        """per-slot RX scaling (TDD_CFG[18], SLOT_RX): each ue's level alone (the nr's RX mask narrowed to that ue's slots for a moment),
        then a digital shift and a squelch per slot -- ues tens of dB apart share the analog gain (docs/TDD.md section 3.5)"""
        rxm = self.p.get("TDD_RXMASK")
        for m in self.ue_masks:
            self.p.set("TDD_RXMASK", m); time.sleep(0.3)
            lvs = [v for v in ((time.sleep(0.05), rx_level_rms(self.p))[1] for _ in range(6)) if v > 0]
            if not lvs:
                print(f"{self.name}: slot RX: no frame of the ue on slots 0x{m:x}; keeping the common shift / squelch")
                continue
            lv = float(np.median(lvs))
            sh = int(min(7, max(0, round(np.log2(args.rx_target / lv)))))
            sq = squelch_exp_for(lv * (1 << sh)) if args.squelch < 0 else args.squelch
            for s in range(32):
                if m >> s & 1:
                    self.p.set("SLOT_RX", (s << 16) | (sh << 8) | (sq & 0x3F))
            print(f"{self.name}: slot RX 0x{m:x}: level {lv:.0f} -> shift {sh}, squelch 2^{sq}")
        self.p.set("TDD_RXMASK", rxm)
        self.p.set("TDD_CFG", self.p.get("TDD_CFG") | (1 << 18))

    def pull(self) -> None:
        try:
            x = self.sdr.rx()
        except Exception:                                # libiio timeout when nothing is being decoded
            self.timeouts += 1
            return
        self.nbuf += 1
        self.got += iq_to_bytes(x)

    def pull_until(self, stop: threading.Event) -> None:
        """Pull RX DMA buffers in a thread of its own until `stop` is set. Every board must have its own thread: a round-robin
        pull over the boards blocks on the slowest one, and a receiver whose buffer fills slower than the libiio timeout
        then never returns a buffer at all."""
        while not stop.is_set():
            self.pull()

    def start_sigma2(self, args) -> None:
        """--auto-sigma2: one calibration now, then a background update every --sigma2-period s (own register connection)."""
        npil = npil_for(args.band, args.rs)
        print(f"{self.name}: ", end="")
        calibrate_sigma2(self.p, llr_per_nat=args.llr_per_nat, npil=npil, multi_peer=self.nr and self.n_ues > 1, sample_rate=args.fs)
        if npil is not None:
            self.upd = Sigma2Updater(self.ip, args.sigma2_period, label=f"{self.name}: ", llr_per_nat=args.llr_per_nat, npil=npil, multi_peer=self.nr and self.n_ues > 1, sample_rate=args.fs)

    def stop(self) -> None:
        if self.upd is not None:
            self.upd.stop()
            h = self.upd.history
            if h:
                print(f"{self.name} auto sigma2: {len(h)} updates, last {h[-1]:.5f} ({10 * np.log10(h[-1]):.1f} dB), "
                      f"range {min(h):.5f}..{max(h):.5f}")
        self.r1 = self.regs()
        from pluto_bnn import status as bnn_status
        print(f"{self.name} bnn after run: {bnn_status(self.p)}")

    def shutdown(self) -> None:
        try:
            self.sdr.tx_destroy_buffer()
        except Exception:
            pass
        if self.agc:
            pmt.agc_stop(self.p)
        self.p.set("MODE", 0)


def tx_steps_thread(boards: list, spec: str, base: dict[str, float], stop: threading.Event) -> threading.Thread:
    """--tx-steps NAME=T:DB[,T:DB...][;NAME=...]: at T seconds into the run set board NAME's TX attenuation to its start value + DB (sysfs over
    the board's shell on an own connection; the pyadi context is busy receiving)"""
    plan = []
    for part in spec.split(";"):
        name, _, steps = part.partition("=")
        for st in steps.split(","):
            t, db = st.split(":")
            plan.append((float(t), name.upper(), float(db)))
    plan.sort()
    ips = {b.name: b.ip for b in boards}

    def run():
        t0 = time.time()
        conn = {n: Pluto(ips[n]) for _, n, _ in plan}
        for t, n, db in plan:
            if stop.wait(max(0.0, t - (time.time() - t0))):
                return
            g = max(-89.75, min(0.0, base[n] + db))
            sysd, _ = pmt.phy_paths(conn[n])
            conn[n].sh(f"echo {g} > {sysd}/out_voltage0_hardwaregain")
            print(f"[{time.time() - t0:6.2f} s] {n}: TX gain {g:.2f} dB ({db:+.0f} dB)", flush=True)
    th = threading.Thread(target=run, daemon=True)
    th.start()
    return th


def agc_log_thread(boards: list, period: float, stop: threading.Event) -> threading.Thread:
    """Log gain, decoding and timing-reference state to diagnose recovery during TX gain steps."""
    def run():
        t0 = time.time()
        conn = {b.name: Pluto(b.ip) for b in boards}
        while not stop.wait(period):
            parts = []
            for b in boards:
                d = pmt.decode_agc_stat(conn[b.name].get("AGC_STAT"))
                tdd = conn[b.name].get("TDD_STAT")
                sync = conn[b.name].get("SYNC_STAT")
                parts.append(f"{b.name} idx {d['cur']} (last slot {d['entry']} -> {d['index']}{' FAST' if d['fast'] else ''}) pulses {d['pulses']} "
                             f"ok {conn[b.name].get('RX_OK')} bad {conn[b.name].get('RX_BAD')} "
                             f"timing {'running' if tdd >> 31 else 'LOST'} age {(tdd >> 28) & 7} "
                             f"references {tdd & 0xFFFF} lock-timeouts {(sync >> 24) & 255}")
            print(f"[{time.time() - t0:6.2f} s] agc: " + " | ".join(parts), flush=True)
    th = threading.Thread(target=run, daemon=True)
    th.start()
    return th


def pull_all(boards: list, seconds: float, args=None) -> float:
    """Run pull_until() on every board for `seconds` (with --tx-steps / --agc-log threads); returns the elapsed wall time."""
    stop = threading.Event()
    threads = [threading.Thread(target=b.pull_until, args=(stop,), daemon=True) for b in boards]
    if args is not None and args.tx_steps:
        tx_steps_thread(boards, args.tx_steps, {b.name: float(b.sdr.tx_hardwaregain_chan0) for b in boards}, stop)
    if args is not None and args.agc_log > 0:
        agc_log_thread([b for b in boards if b.agc], args.agc_log, stop)
    t0 = time.time()
    for t in threads:
        t.start()
    time.sleep(seconds)
    stop.set()
    for t in threads:
        t.join()
    return time.time() - t0


def sync_stat_str(brd) -> str:
    """SYNC_STAT delta over the run: frames confirmed (free-running timing kept) + tracking measurements, lock timeouts"""
    a, b = brd.r0.get("SYNC_STAT", 0), brd.r1.get("SYNC_STAT", 0)
    return f"sync confirmed/measured {(b - a) & 0xFFFF} lock-timeouts {((b >> 24) & 255) - ((a >> 24) & 255)}"


def slot_owners(boards: list[Board]) -> dict[int, str]:
    """slot -> name of the ue transmitting in it"""
    return {sl: b.name for b in boards if not b.nr for sl in range(32) if b.txmask >> sl & 1}


def uloff_summary(offs: dict[str, list[int]]) -> str:
    return "; ".join(f"{n}: " + (f"median {int(np.median(v)):+d} range {min(v):+d}..{max(v):+d} ({len(v)} frames)" if v else "no frames")
                     for n, v in sorted(offs.items()))


def ta_loop(nr: Board, ues: list[Board], seconds: float, rounds: int, target: int) -> None:
    """Bench TA calibration: read the nr's TDD_ULOFF per ue slot for `seconds`, then move each ue's TA by (median offset - target)
    (TA = the measured offset when TA was 0; the ue transmits TA samples earlier). Stops once every ue is within +-2 samples."""
    owners = slot_owners([nr] + ues)
    for r in range(rounds):
        offs = uloff_by_owner(nr.p, owners, seconds)
        print(f"ta loop {r + 1}: {uloff_summary(offs)}")
        done = True
        for ue in ues:
            v = offs.get(ue.name)
            if not v:
                done = False
                continue
            step = int(np.median(v)) - target
            if abs(step) > 2:
                done = False
                ue.ta = max(-2048, min(2047, get_ta(ue.p) + step))
                set_ta(ue.p, ue.ta)
                print(f"  {ue.name}: TA -> {ue.ta} samples")
        if done:
            break
    print("ta loop: " + ", ".join(f"{u.name} TA {get_ta(u.p)}" for u in ues))


def add_link_args(ap) -> None:
    """plan, radio, MCS, sync and BNN options shared with host/pluto_capture_tdd.py"""
    ap.add_argument("--payload-seed", type=int, default=1, help="base seed for independent pseudo-random board payloads")
    ap.add_argument("--devices", default="A=nr:0x1,B=ue:0x6", help="TDD plan: NAME=nr:TXMASK|ue:TXMASK[:RXMASK],... (hex slot masks)")
    ap.add_argument("--slots", type=int, default=P_DEFAULT, help="slots per superframe P (1..32)")
    ap.add_argument("--guard", type=int, default=GS_DEFAULT, help="guard symbols per slot GS (1..7)")
    ap.add_argument("--a-ip", default=os.environ.get("PLUTO_A_IP"))
    ap.add_argument("--b-ip", default=os.environ.get("PLUTO_B_IP"))
    ap.add_argument("--c-ip", default=os.environ.get("PLUTO_C_IP"))
    ap.add_argument("--f", type=float, default=906e6, help="carrier (every board's TX and RX LO); the default full width occupies "
                    "903.7-908.3 MHz (printed at start for any --f / --band)")
    ap.add_argument("--band", type=lambda x: int(x, 0), default=0xFF, help="band (TX and RX of every board): contiguous mask of the 8 "
                    "subcarrier groups of 78 (585 kHz each), 0xFF = full width")
    ap.add_argument("--rs", type=int, default=0, help="RS pilot density: 0 comb4, 1 comb2 (64-QAM on moving links)")
    ap.add_argument("--no-agc", dest="agc", action="store_false", help="no fabric AGC: the RX gain stays at the start-up calibration "
                    "(builds with VERSION feature 0x4000 run the AGC by default)")
    ap.add_argument("--no-slot-rx", dest="slot_rx", action="store_false",
                    help="nr with several ues: no per-slot RX shift / squelch (TDD_CFG[18], builds with the SLOT_RX feature)")
    ap.add_argument("--lead", type=int, default=None, help="TDD_TIME LEAD samples (default pluto_modem_test.TDD_TIME_DEFAULT)")
    ap.add_argument("--tail", type=int, default=None, help="TDD_TIME TAIL samples")
    ap.add_argument("--rxtail", type=int, default=None, help="TDD_TIME RXTAIL samples (multiple of 4)")
    ap.add_argument("--fs", type=float, default=7.68e6)
    ap.add_argument("--tx-gain", type=float, default=-20.0, help="dB (Pluto: -89.75 .. 0)")
    ap.add_argument("--tx-gain-dev", default="", help="per-board TX gain overrides, NAME=dB,... e.g. A=-20")
    ap.add_argument("--rx-gain", default="cal", help="dB (fixed start of the RX_LEVEL calibration) or 'cal'")
    ap.add_argument("--mod", type=int, default=1, help="downlink (nr TX) modulation 0 QPSK / 1 16-QAM / 2 64-QAM")
    ap.add_argument("--eblk", type=int, default=50, help="downlink coded bits / 64 per block: 50 = rate 1/5 (E=3200, no rate matching), 20 = rate 1/2")
    ap.add_argument("--ul-mod", type=int, default=None, help="uplink (ue TX) modulation (default --mod)")
    ap.add_argument("--ul-eblk", type=int, default=None, help="uplink coded bits / 64 per block (default --eblk)")
    ap.add_argument("--rep", type=int, default=1, help="downlink repetition R (1, 2, 4): every frame's code blocks sent in R consecutive "
                    "downlink frames, chase-combined by the receiver (docs/TDD.md section 10)")
    ap.add_argument("--ul-rep", type=int, default=None, help="uplink repetition (default --rep); one ue only")
    ap.add_argument("--iters", type=int, default=6)
    ap.add_argument("--rx-buffer", type=int, default=1 << 14, help="RX DMA buffer in 32-bit words (4 payload bytes each)")
    ap.add_argument("--rx-timeout", type=float, default=10.0, help="effective libiio timeout per rx() in seconds (must exceed the slowest receiver's buffer fill time; a timed-out buffer is lost)")
    ap.add_argument("--rx-shift", default="auto", help="RX digital gain shift 0..7, or auto (from the RX_LEVEL meter)")
    ap.add_argument("--rx-target", type=float, default=4000.0, help="target RX RMS after the shift for --rx-shift auto")
    ap.add_argument("--sync-thr", type=int, default=SYNC_THR_Q8, help="Schmidl-Cox threshold in 1/256 (0 = RTL default 128)")
    ap.add_argument("--sync-margin", type=int, default=SYNC_MARGIN, help="sync margin in samples (0 = RTL default 8)")
    add_sync_args(ap)
    ap.add_argument("--squelch", type=int, default=-1, help="detector energy squelch exponent (R > 2^n); -1 = 6 dB below the calibrated frame level, 0 = off")
    ap.add_argument("--bnn", default=None, help="BNN symbol-correction image (.kbd) loaded into and enabled on every board (feature spec v4 on VERSION 0x0007)")
    ap.add_argument("--bnn-zero", action="store_true", help="with --bnn: run the BNN path with zero corrections (timing test)")
    ap.add_argument("--bnn-keep", action="store_true", help="do not reload the image, just enable it (--bnn names the .kbd for its modulation)")
    ap.add_argument("--bnn-slow", action="store_true", help="use the ssh + devmem loader even when the kbnn_ctl daemon answers")


def parse_link_args(ap, extra_names: tuple[str, ...] = ()) -> tuple[argparse.Namespace, list, dict[str, str]]:
    """parse (--ip-NAME ADDR and --ta-NAME N for any device name), resolve the sync preset and the uplink MCS, validate the plan
    and the capacity, print the plan. Returns (args, devices with resolved RX masks, ips). extra_names: boards outside the plan
    that also need an address (a passive recorder)."""
    args, rest = ap.parse_known_args()
    ips = {"A": args.a_ip, "B": args.b_ip, "C": args.c_ip}
    tas = {}
    i = 0
    while i < len(rest):                                 # --ip-NAME ADDR / --ta-NAME N (also with '=')
        tok = rest[i]
        if tok.startswith("--ip-") or tok.startswith("--ta-"):
            key, eq, val = tok[5:].partition("=")
            if not eq:
                if i + 1 >= len(rest):
                    ap.error(f"{tok} needs a value")
                val = rest[i + 1]; i += 1
            if tok.startswith("--ip-"):
                ips[key.upper()] = val
            else:
                tas[key.upper()] = int(val, 0)
        else:
            ap.error(f"unrecognized argument {tok}")
        i += 1
    apply_sync_args(args)
    args.ul_mod = args.mod if args.ul_mod is None else args.ul_mod
    args.ul_eblk = args.eblk if args.ul_eblk is None else args.ul_eblk
    devices = resolve_rx_masks(parse_devices(args.devices))
    validate_tdd_plan(devices, args.slots, args.guard)
    ues_d = [d for d in devices if d[1] == "ue"]
    if not ues_d:
        raise SystemExit("--devices: no ue")
    for k, v in tas.items():
        if k not in [d[0] for d in ues_d]:
            raise SystemExit(f"--ta-{k}: {k} is not a ue of --devices")
        setattr(args, f"ta_{k.lower()}", v)
    check_band(args.band)
    check_pattern(args.rs)
    nr_d = [d for d in devices if d[1] == "nr"][0]
    bdl = blocks_per_frame(args.mod, args.eblk, args.band, args.rs)
    bul = blocks_per_frame(args.ul_mod, args.ul_eblk, args.band, args.rs)
    args.ul_rep = args.rep if args.ul_rep is None else args.ul_rep
    for what, b, m, e, r in (("downlink", bdl, args.mod, args.eblk, args.rep), ("uplink", bul, args.ul_mod, args.ul_eblk, args.ul_rep)):
        if b < 1:
            raise SystemExit(f"{what} MCS mod {m} eblk {e} fits no code block into a frame (band 0x{args.band:02x}, rs {args.rs})")
        check_rep(what, r, b, e)
    if args.ul_rep > 1 and len(ues_d) > 1:
        raise SystemExit("uplink repetition needs a single ue (the nr combines consecutive uplink frames)")
    for name in [d[0] for d in devices] + list(extra_names):
        if not ips.get(name):
            raise SystemExit(f"device {name} has no address: --ip-{name} ADDR")
    e_lo, e_hi = occupied_edges(args.f, args.band, args.fs)
    print(f"carrier {args.f / 1e6:.3f} MHz, band 0x{args.band:02x} ({e_lo / 1e6:.3f}-{e_hi / 1e6:.3f} MHz"
          + f" occupied), RS density {args.rs}")
    print(plan_text(devices, args.slots, args.guard, args.fs))
    print(f"downlink mod {args.mod} eblk {args.eblk} R {args.rep}: {bdl} blocks/frame, max "
          f"{direction_mbps(bdl, nr_d[2], args.slots, args.guard, args.fs) / args.rep:.3f} Mbit/s; "
          f"uplink mod {args.ul_mod} eblk {args.ul_eblk} R {args.ul_rep}: {bul} blocks/frame, max "
          + ", ".join(f"{n} {direction_mbps(bul, t, args.slots, args.guard, args.fs) / args.ul_rep:.3f}" for n, _, t, _ in ues_d) + " Mbit/s")
    return args, devices, ips


def start_link(args, devices: list, ips: dict[str, str]) -> tuple[list[Board], Board, list[Board]]:
    """open and program every board, MODE 1 (ues first, then the nr), RX_LEVEL calibration (ues first); returns (boards, nr, ues)"""
    boards = [Board(name, ips[name], role, tx, rx, args, seed) for seed, (name, role, tx, rx) in enumerate(devices, start=args.payload_seed)]
    nr = [b for b in boards if b.nr][0]
    ues = [b for b in boards if not b.nr]
    for brd in boards:
        s = brd.sdr
        print(f"{brd.name} {brd.ip}: {brd.role} TX 0x{brd.txmask:x} RX 0x{brd.rxmask:x}" + ("" if brd.nr else f" TA {brd.ta}")
              + f", modem VERSION 0x{brd.version:08x}, LO {s.tx_lo/1e6:.1f} MHz, tx gain {s.tx_hardwaregain_chan0} dB, "
              f"rx gain {s.rx_hardwaregain_chan0} ({args.rx_gain}), payload seed {brd.seed}")
    for brd in boards:
        brd.program(args, len(ues))
    for brd in ues + [nr]:                               # ues first: they reference on the nr's slot 0, then transmit
        brd.p.set("MODE", 1)
    time.sleep(0.5)
    nr.ue_masks = [u.txmask for u in ues]
    for brd in ues + [nr]:                               # ues calibrate on the nr's slot 0, the nr on the referenced ues
        brd.calibrate(args)
        time.sleep(0.2)
    time.sleep(0.5)
    for brd in boards:
        print(f"{brd.name}: {tdd_stat_str(brd.p.get('TDD_STAT'), ROLE_OF[brd.role])}")
    return boards, nr, ues


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, allow_abbrev=False)
    add_link_args(ap)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--ta-loop", action="store_true", help="bench TA calibration before the run: TA of each ue from the nr's TDD_ULOFF")
    ap.add_argument("--ta-seconds", type=float, default=2.0, help="--ta-loop: TDD_ULOFF polling time per round")
    ap.add_argument("--ta-rounds", type=int, default=3)
    ap.add_argument("--ta-target", type=int, default=0, help="--ta-loop: TDD_ULOFF offset to steer to (samples)")
    ap.add_argument("--auto-sigma2", action="store_true", help="set SIGMA2/W_SCALE on each receiver from its on-chip noise estimate "
                    "(RX_NOISE/RX_SIG, pilots per symbol from --band / --rs) after the calibration and update it every --sigma2-period s")
    ap.add_argument("--sigma2-period", type=float, default=1.0)
    ap.add_argument("--llr-per-nat", type=float, default=4.0, help="--auto-sigma2: LLR LSB per nat (W_SCALE = 2 A^2 c / sigma2)")
    ap.add_argument("--debug", action="store_true", help="print the decoded debug registers of every board at the end")
    ap.add_argument("--tx-steps", default="", help="TX attenuation steps during the run: NAME=T:DB[,T:DB...][;NAME=...] (seconds into the run, "
                    "dB relative to the start), e.g. B=4:-30,8:0")
    ap.add_argument("--agc-log", type=float, default=0.0, help="log every board's AGC state every this many seconds during the run (0 = off)")
    args, devices, ips = parse_link_args(ap)
    boards, nr, ues = start_link(args, devices, ips)
    if args.ta_loop:
        ta_loop(nr, ues, args.ta_seconds, args.ta_rounds, args.ta_target)
    if args.auto_sigma2:
        for brd in boards:
            brd.start_sigma2(args)
    for brd in boards:
        brd.r0 = brd.regs()
    dt = pull_all(boards, args.seconds, args)
    # Freeze counters while they still cover the DMA collection window. Chip diagnostics use slow SPI/SSH reads;
    # including that time would count uncollected blocks and under-report payload-attributed uplink delivery.
    for brd in boards:
        brd.stop()
    offs = uloff_by_owner(nr.p, slot_owners(boards), 1.0)
    agc_nr = pmt.agc_by_entry(nr.p, 1.0) if nr.agc else {}
    agc_chip = {b.name: (pmt.chip_gain_index(b.p), pmt.decode_agc_stat(b.p.get("AGC_STAT"))["cur"]) for b in boards if b.agc}
    for brd in boards:
        brd.shutdown()

    def d(brd: Board, k: str) -> int:
        return (brd.r1[k] - brd.r0[k]) & 0xFFFFFFFF

    def mbps(brd: Board, ok: int) -> float:
        """payload rate over the receiver's own register window (its two snapshots), not the pull time"""
        return ok * SEG * 8 / max(0.1, brd.r1["t"] - brd.r0["t"]) / 1e6

    print(f"\n{dt:.1f} s, MCS DL mod {args.mod} eblk {args.eblk}, UL mod {args.ul_mod} eblk {args.ul_eblk}, iters {args.iters}, "
          f"P {args.slots} GS {args.guard}, band 0x{args.band:02x}, rs {args.rs}")
    for brd in boards:
        st0, st1 = brd.r0["TDD_STAT"], brd.r1["TDD_STAT"]
        print(f"{brd.name} ({brd.role} 0x{brd.txmask:x}): tx frames ~{d(brd, 'TX_SYMBOLS') / 14:.0f}, "
              f"blocks {d(brd, 'TX_BLOCKS_SENT')} (idle {d(brd, 'TX_IDLE')}, underruns {d(brd, 'TX_UNDERRUNS')}) | rx re-syncs "
              f"{d(brd, 'RX_FRAMES')}, ok {d(brd, 'RX_OK')} bad {d(brd, 'RX_BAD')} idle {d(brd, 'RX_IDLE')}, overruns {d(brd, 'RX_OVERRUNS')}, "
              f"cfo_inc {brd.r1['RX_CFO']}, {sync_stat_str(brd)} | TDD_STAT {tdd_stat_str(st1, ROLE_OF[brd.role])}, "
              f"+{(st1 - st0) & 0xFFFF} {'superframes' if brd.nr else 'references'} in the window")
    print(f"{nr.name} TDD_ULOFF per ue: {uloff_summary(offs)}")
    for brd in boards:
        if brd.agc:
            ch, cp = agc_chip[brd.name]
            print(f"{brd.name} AGC: {((brd.r1['AGC_STAT'] >> 20) - (brd.r0['AGC_STAT'] >> 20)) & 0xFFF} CTRL_IN pulses in the window (mod 4096), "
                  f"chip index {ch} / fabric copy {cp}" + ("" if brd.nr else f" (ue gain index {pmt.decode_agc_stat(brd.r1['AGC_STAT'])['index']})"))
    if agc_nr:
        owners = slot_owners(boards)
        print(f"{nr.name} AGC index per ue slot: " + "; ".join(f"slot {s} ({owners.get(s, '?')}): {min(v)}..{max(v)}" for s, v in sorted(agc_nr.items())))
    results = []
    for ue in ues:                                       # downlink nr -> ue (broadcast: every ue receives the nr's blocks)
        ok, sent = d(ue, "RX_OK"), d(nr, "TX_BLOCKS_SENT")
        first, matched, compared = match_stream(bytes(ue.got), nr.payload)
        pct = 100 * ok / max(1, sent)
        results.append(("dl", nr.name, ue.name, pct, mbps(ue, ok)))
        print(f"DL {nr.name}->{ue.name}: tx blocks {sent} | rx blocks ok {ok} bad {d(ue, 'RX_BAD')}; delivered {ok}/{sent} ({pct:.1f} %), "
              f"{mbps(ue, ok):.3f} Mbit/s payload; {matched // SEG} segments of {nr.name}'s payload in {len(ue.got)} pulled bytes "
              f"({ue.timeouts} timeouts)")
    ok_nr = d(nr, "RX_OK")
    for ue in ues:                                       # uplink ue -> nr
        sent = d(ue, "TX_BLOCKS_SENT")
        first, matched, compared = match_stream(bytes(nr.got), ue.payload)
        if len(ues) == 1:
            ok, note = ok_nr, ""
        else:
            ok, note = matched // SEG, " (attributed by payload match: pulled bytes, a lower bound)"
        pct = 100 * ok / max(1, sent)
        results.append(("ul", ue.name, nr.name, pct, mbps(nr, ok)))
        print(f"UL {ue.name}->{nr.name}: tx blocks {sent} | rx blocks ok {ok} bad {d(nr, 'RX_BAD')}; delivered {ok}/{sent} ({pct:.1f} %){note}, "
              f"{mbps(nr, ok):.3f} Mbit/s payload; {matched // SEG} segments of {ue.name}'s payload in {len(nr.got)} pulled bytes "
              f"({nr.timeouts} timeouts)")
    print("RESULT " + " ".join(f"{k}:{a}->{b}={p:.1f}%/{m:.3f}Mbps" for k, a, b, p, m in results))
    if args.debug:
        for brd in boards:
            print(f"{brd.name} debug:")
            if all(k in brd.r1 for k in REGS):
                for line in decode_debug(brd.r1):
                    print("  " + line)


if __name__ == "__main__":
    main()
