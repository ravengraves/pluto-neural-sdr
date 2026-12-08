#!/usr/bin/env python3
"""Extract payload-labelled DEC examples from full-band TDD raw-IQ captures.

Capture/session splits are assigned before recording. This extractor never uses
receiver decisions as labels: systematic-bit correlation identifies the random
payload position, then the known LDPC encoder reconstructs every target point.
"""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
import sys

import h5py
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'host'), str(HERE.parent / 'sim/golden')]
import real_dec_eval as R
from band_golden import sync_grid16
from ofdm_golden import FrameParams
from chan_eq_golden import ChanEq
from fixed_fft_batch import fft_natural


def locate_frames(iq, band, thr=.45):
    """Normalized sync-TS matched filter; independent of board/network packages."""
    grid = sync_grid16(1024, 624, band)
    ref = np.fft.ifft(np.array([complex(a, b) for a, b in grid])) * 1024
    energy = np.sum(np.abs(ref)**2)
    length = 1 << 20
    rf = np.conj(np.fft.fft(ref, length))
    peaks = []
    for start in range(0, len(iq)-1024, length-1024):
        seg = iq[start:start+length]
        corr = np.fft.ifft(np.fft.fft(seg, length) * rf)[:len(seg)-1024]
        power = np.r_[0., np.cumsum(np.abs(seg)**2, dtype=np.float64)]
        window = power[1024:] - power[:-1024]
        metric = np.abs(corr) / (np.sqrt(np.maximum(window[:len(corr)], 0) * energy) + 1e-9)
        for i in np.flatnonzero(metric > thr):
            if metric[i] == metric[max(0, i-600):min(len(metric), i+600)].max() and (not peaks or start+i-peaks[-1]>600):
                peaks.append(start+int(i))
    return peaks


class PayloadLocator:
    """Correlate 496 systematic bits at every cyclic payload byte offset."""
    def __init__(self, payload):
        self.n = len(payload)
        bits = np.unpackbits(np.frombuffer(payload, dtype=np.uint8)).astype(np.float64) * 2 - 1
        self.nb = len(bits)
        self.length = 1 << math.ceil(math.log2(self.nb + 512))
        self.spectrum = np.fft.rfft(np.concatenate([bits, bits[:512]]), self.length)

    def locate(self, hard):
        bits = hard[:496].astype(np.float64) * 2 - 1
        corr = np.fft.irfft(self.spectrum * np.conj(np.fft.rfft(bits, self.length)), self.length)[:self.nb:8]
        best = int(np.argmax(corr))
        return (best - 15) % self.n, float(corr[best] / 496)


def complete_nr_grid(iq, attrs):
    """Confirm both NR starts in every interior superframe of a two-radio recording."""
    roles = str(attrs.get('plan', '')).split(',')
    if len(roles) != 2 or not roles[0].endswith('=nr:0x1:0x0') or not roles[1].endswith('=ue:0x0:0x1'):
        return False
    period = ((14 + int(attrs['guard'])) * int(attrs['p_slots']) + 14) * R.SYMLEN
    for threshold in (.45, .60):
        peaks = np.asarray(locate_frames(iq, 255, threshold), dtype=np.int64)
        pairs = peaks[:-1][np.abs(np.diff(peaks) - R.FRAME) <= 2]
        if (len(pairs) >= 2 and np.all(np.abs(np.diff(pairs) - period) <= 2)
                and pairs[0] <= period + 2 and len(iq) - 1024 - pairs[-1] <= period + R.FRAME + 2):
            return True
    return False


def extract(cap, out, max_frames=64, first_symbol=5, nr_only=False, fft_offset=32, cfo_smoothing=False, warmup_frames=0):
    with h5py.File(cap) as h:
        iq = h['iq'][:].astype(np.complex128)
        attrs = dict(h.attrs)
    if int(attrs.get('gaps', 0)) or not int(attrs.get('contiguous', 0)):
        if not nr_only or not complete_nr_grid(iq, attrs):
            raise ValueError('capture failed continuity checks')
    if int(attrs.get('band', 255)) != 255 or int(attrs.get('rs', 0)) != 0:
        raise ValueError('extractor supports full-band comb4 with sync TS')
    mod, eblk = int(attrs['mod']), int(attrs['eblk'])
    # First board in the capture plan is the NR: its random stream labels the DL.
    nr = str(attrs['plan']).split('=')[0]
    seed = int(dict(item.split('=') for item in str(attrs['seeds']).split(','))[nr])
    payload = R.payload_for(seed)
    locator = PayloadLocator(payload)
    fp = FrameParams(10, 72, 624, [1] * 5 + [0] * 5, rs=0, ts=1)
    R.FP = fp
    slots = R.data_slots()
    nbits = R.BITS[mod]
    blocks = len(slots) * nbits // (64 * eblk)
    known = blocks * 64 * eblk // nbits
    shift = int(attrs.get('rx_shift', 4))  # New captures retain the actual hardware shift.
    sigma = int(attrs.get('reg_sigma2', R.SIGMA2_BOARD))
    ws = int(attrs.get('reg_w_scale', R.W_SCALE_BOARD)) & 65535
    peaks = locate_frames(iq, 255, thr=.45)
    # Exclude capture edges; spread selected frames over the whole recording.
    peaks = [p for p in peaks if p >= R.CP + 32 and p + R.FRAME <= len(iq)]
    if nr_only:
        # Only NR slot 0 has back-to-back frames without a guard. Preserve both
        # members before equalizer processing; UE slots must not update state.
        paired = set()
        for previous, current in zip(peaks, peaks[1:]):
            if abs(current-previous-R.FRAME) <= 2:
                paired.update((previous, current))
        peaks = [p for p in peaks if p in paired]
        eligible = peaks[warmup_frames:]
        selected = set(eligible if len(eligible) <= max_frames else
                       [eligible[i] for i in np.linspace(0, len(eligible)-1, max_frames, dtype=int)])
    else:
        if len(peaks) > max_frames:
            peaks = [peaks[i] for i in np.linspace(0, len(peaks)-1, max_frames, dtype=int)]
        selected = set(peaks)
    eq = ChanEq(fp, sigma, ws)
    cfo_state = None
    cfo_history = []
    bounded_cfo = bool(int(attrs.get("reg_version", 0)) & 4)
    seeded_cfo = cfo_smoothing and bool(int(attrs.get('reg_version',0)) & 2) and 'reg_rx_cfo' in attrs
    if seeded_cfo:
        cfo_state=int(attrs['reg_rx_cfo'])
        if cfo_state>0x7fffffff:cfo_state-=1<<32
        cfo_history=[cfo_state,cfo_state]
    summary = {'capture': str(cap), 'seed': seed, 'mod': mod, 'eblk': eblk, 'peaks': len(peaks), 'accepted': 0, 'rejected': 0, 'frames': []}
    with h5py.File(out, 'w') as h:
        h.attrs.update(n=1024, cp=72, used=624, mod=mod, symbols=14, fs=float(attrs['fs']), eblk=eblk,
                       seed=seed, real=1, rs=0, ts=1, band=255, generator='physical_tdd_dataset', truth='random_payload',
                       capture=str(cap), rx_shift=shift, sigma2=sigma, feature_spec='v4',extract_schema=6,cfo_seeded_from_readback=int(seeded_cfo),cfo_initial_q32=cfo_state or 0,
                       cfo_replay=('median3_bounded_1over8' if bounded_cfo else 'legacy_1over8') if cfo_smoothing else 'per_frame',warmup_frames=warmup_frames)
        for key in ('feature_noise', 'feature_signal', 'reg_sigma2', 'reg_w_scale', 'session', 'split', 'run_id', 'rx_gain', 'tx_gain', 'lo', 'calibration_pairs_json', 'correction', 'live_decode_json'):
            if key in attrs:
                h.attrs[key] = attrs[key]
        h.create_group('frames')
        for p in peaks:
            # Choose a window inside the CP, as the hardware timing loop does.
            base = p - R.CP - fft_offset
            c = np.angle(np.sum(iq[p+512:p+1024] * np.conj(iq[p:p+512]))) / 512
            if cfo_smoothing:
                estimate = int(np.rint(c / (2*np.pi) * (1 << 32)))
                if cfo_state is None:
                    cfo_state = estimate
                    cfo_history = [estimate, estimate]
                elif bounded_cfo:
                    median = sorted([estimate, *cfo_history]) [1]
                    step = np.clip((median-cfo_state) >> 3, -32768, 32768)
                    cfo_state += int(step)
                    cfo_history = [estimate, cfo_history[0]]
                else:
                    cfo_state += (estimate-cfo_state) >> 3
                c = cfo_state * (2*np.pi) / (1 << 32)
            samples = iq[base:base+R.FRAME] * np.exp(-1j * c * np.arange(R.FRAME)) * (1 << shift)
            si = np.clip(np.rint(samples.real), -32768, 32767).astype(np.int64)
            sq = np.clip(np.rint(samples.imag), -32768, 32767).astype(np.int64)
            syms = []
            adc = np.stack((si, sq), axis=-1).reshape(14, R.SYMLEN, 2)[:, R.CP:]
            grids = (fft_natural(adc) >> 2).tolist()
            for l, grid in enumerate(grids):
                points = eq.process(grid, l, 0, rebase=(l == 1 and not nr_only))
                if l == 0:
                    continue
                syms.append(dict(l=l, y=np.array([grid[fp.k_of_u[u]] for u in range(624)], np.int32),
                                 eq=np.array([(v[2], v[3]) for v in points], np.int32),
                                 w=np.array([v[4] for v in points], np.int32), h_est=np.array([v[5] for v in points], np.int32),
                                 table=np.array(eq.h, np.int32), drift=int(eq.drift), noise_acc=int(eq.noise_acc), sig_acc=int(eq.sig_acc),
                                 pilot=np.array([fp.is_pilot(u, l) for u in range(624)], np.int8),
                                 age=np.array([fp.class_age(k, l) for k in range(4)], np.int32)))
            if p not in selected:
                continue
            # The systematic prefix identifies the first transmitted code block at any DMA phase.
            hard, _ = R.hard_bits(mod, np.concatenate([s['eq'][s['pilot'] == 0] for s in syms]))
            start, score = locator.locate(hard)
            if score < .32:
                summary['rejected'] += 1
                continue
            truth_bits = R.frame_bits_at(payload, start, blocks, eblk)
            x = R.bits_to_x(mod, truth_bits)
            xmap = np.zeros((14, 624, 2), np.int32)
            mask = np.zeros((14, 624), bool)
            for i, (l, u) in enumerate(slots[:known]):
                xmap[l, u] = x[i]
                mask[l, u] = True
            ber = float(np.mean(hard[:len(truth_bits)] != truth_bits))
            if ber > .35:
                summary['rejected'] += 1
                continue
            warm = [s for s in syms if s['l'] >= first_symbol]
            err = sum(np.sum((s['eq'][mask[s['l']]].astype(float) - xmap[s['l'], mask[s['l']]])**2) for s in warm)
            count = sum(int(mask[s['l']].sum()) for s in warm)
            evm = 10 * np.log10(max(err / max(count, 1) / 8192**2, 1e-12))
            group = h['frames'].create_group(str(summary['accepted']))
            group.attrs.update(snr_db=-evm, evm_db=evm, ber_hard=ber, start_seg=start, locate_score=score, rs=0, ts=1, band=255, capture_sample=p)
            g = group.create_group('symbols')
            g['sym'] = np.array([s['l'] for s in warm], np.int32)
            for key in ('y', 'eq', 'w', 'h_est', 'table', 'drift', 'noise_acc', 'sig_acc', 'age'):
                g.create_dataset(key, data=np.array([s[key] for s in warm]), compression='gzip')
            g['x'] = np.array([xmap[s['l']] for s in warm])
            g['pilot'] = np.array([np.where((s['pilot'] == 0) & ~mask[s['l']], 2, s['pilot']) for s in warm], np.int8)
            summary['accepted'] += 1
            summary['frames'].append(dict(sample=p, score=score, ber=ber, evm_db=float(evm), payload_start=start))
            print(f"{Path(cap).name}: frame {summary['accepted']} score {score:.3f} BER {ber:.4f} EVM {evm:.2f}", flush=True)
    Path(str(out)+'.json').write_text(json.dumps(summary, indent=2)+'\n')
    if summary['accepted'] < 8:
        raise ValueError(f'insufficient independently labelled frames: {summary}')
    return summary


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cap', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--max-frames', type=int, default=64)
    args = ap.parse_args()
    extract(args.cap, args.out, args.max_frames)
