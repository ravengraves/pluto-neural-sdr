#!/usr/bin/env python3
"""Full-link helper: apply a channel to the RTL transmitter dump and judge the RTL receiver's bytes.

  channel: reads sim/build/link_tx.hex, writes sim/build/link_rx.hex (+ link_meta.txt)
  check:   compares sim/build/link_rx_bytes.hex with sim/vectors/tx_chain_bytes.hex
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from ofdm_golden import apply_channel  # noqa: E402


def read_iq(path: str) -> np.ndarray:
    vals = []
    for line in open(path):
        v = int(line.strip(), 16)
        re, im = v >> 16, v & 0xFFFF
        re = re - 65536 if re >= 32768 else re
        im = im - 65536 if im >= 32768 else im
        vals.append(complex(re, im))
    return np.array(vals)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["channel", "check"])
    ap.add_argument("--build", default=os.path.join(HERE, "..", "build"))
    ap.add_argument("--vectors", default=os.path.join(HERE, "..", "vectors"))
    ap.add_argument("--snr", type=float, default=22.0)
    ap.add_argument("--cfo", type=float, default=0.15)
    ap.add_argument("--delay", type=int, default=301)
    ap.add_argument("--taps", default="1.0,0,0.25j,0,0.1")
    ap.add_argument("--n", type=int, default=1024)
    ap.add_argument("--seed", type=int, default=5)
    ap.add_argument("--sco", type=float, default=0.0, help="channel: receiver sample-clock offset in ppm (the stream is resampled by "
                    "1 + sco e-6: positive = the receiver's clock is slow, frames drift later)")
    ap.add_argument("--warm", type=int, default=6, help="check: leading payload segments that may be lost (receiver warm-up)")
    ap.add_argument("--lost", type=int, default=0, help="check: segments after the warm-up that may be lost (narrow band: the first frame on a "
                    "moved grid of the timing loop carries three weak symbols, which costs the first blocks of a high-rate MCS)")
    args = ap.parse_args()
    if args.cmd == "channel":
        x = read_iq(os.path.join(args.build, "link_tx.hex"))
        rng = np.random.default_rng(args.seed)
        taps = [complex(t) for t in args.taps.split(",")]
        y = apply_channel(x, args.delay, args.cfo, args.n, args.snr, taps, rng, pre_pad=2 * (args.n + 72))
        if args.sco:
            # resample by linear interpolation (the signal is oversampled: fine for a narrow band, ~-40 dB for full width)
            t = np.arange(0, len(y) - 1, 1.0 + args.sco * 1e-6)
            y = np.interp(t, np.arange(len(y)), y.real) + 1j * np.interp(t, np.arange(len(y)), y.imag)
        yi = np.clip(np.round(y.real), -32768, 32767).astype(int)
        yq = np.clip(np.round(y.imag), -32768, 32767).astype(int)
        with open(os.path.join(args.build, "link_rx.hex"), "w") as fh:
            for a, b in zip(yi, yq):
                fh.write(f"{a & 0xFFFF:04x}{b & 0xFFFF:04x}\n")
        sig = np.mean(np.abs(x) ** 2)
        sigma2_lin = 10 ** (-args.snr / 10)
        # equaliser noise term in |H|^2 units (Q4.26): channel-normalised; the RX grid scale differs from
        # the TX grid scale (FFT scaling), so provide sigma2 relative to a unit channel: sigma2 ~ noise/(signal per RE)
        with open(os.path.join(args.build, "link_meta.txt"), "w") as fh:
            fh.write(f"rx_len {len(yi)}\ntx_rms {math.sqrt(sig):.1f}\nsnr {args.snr}\ncfo {args.cfo}\ndelay {args.delay}\n")
            fh.write(f"sigma2_q {int(round(sigma2_lin * (1 << 26)))}\nw_scale {int(round(min(65535, 256 / sigma2_lin)))}\n")
        print(f"link channel: {len(x)} tx samples (rms {math.sqrt(sig):.0f}) -> {len(yi)} rx samples, SNR {args.snr} dB, CFO {args.cfo} SC, delay {args.delay}, SCO {args.sco} ppm")
    else:
        payload = bytes(int(l.strip(), 16) for l in open(os.path.join(args.vectors, "tx_chain_bytes.hex")))
        got = bytes(int(l.strip(), 16) for l in open(os.path.join(args.build, "link_rx_bytes.hex")) if l.strip())
        # find the longest prefix of payload (in 78-byte segments) present in `got` in order
        nseg_pay = len(payload) // 78
        seg_ok = 0
        pos = 0
        missing = []
        for s in range(nseg_pay):
            seg = payload[78 * s:78 * (s + 1)]
            idx = got.find(seg, pos)
            if idx < 0:
                missing.append(s)
            else:
                seg_ok += 1
                pos = idx + 78
        extra = len(got) - 78 * seg_ok
        # the RX bytes leave through 4-byte words: a block whose last word is still in the packer when the simulation ends shows up as
        # a truncated tail that is a prefix of the next expected segment; it counts as neither lost nor unmatched
        tail_ok = False
        if extra and missing and got[pos:] and payload[78 * missing[-1]:].startswith(got[pos:]) and len(got) - pos == extra:
            tail_ok = True; missing = missing[:-1]; extra = 0
        print(f"link check: {seg_ok}/{nseg_pay} payload segments received in order; missing {missing[:12]}{'...' if len(missing) > 12 else ''}; "
              f"{extra} unmatched bytes in the RX output ({len(got)} bytes total{', truncated last segment' if tail_ok else ''})")
        # the receiver's comb table needs four pilot symbols after reset, so the code blocks spanning the first
        # frame's symbols 1-4 (about five segments) are lost by design; everything after that must arrive (up to --lost of them)
        warm = [s for s in missing if s < args.warm]
        ok = (len(missing) - len(warm) <= args.lost) and extra == 0
        print(("PASS" if ok else "FAIL") + " link_check")
        sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
