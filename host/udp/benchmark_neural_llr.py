"""Counterbalanced low-power uplink trials with a fixed plane image on the receiver."""

import argparse
from contextlib import ExitStack
import hashlib
import json
import math
from statistics import mean
from pathlib import Path
import random
import signal
import socket
import subprocess
import sys
import time

import iio

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from load_neural_llr import load, check_program_activation
from kbd_image import DEFAULT_MODELS, read_kbd, hw_compat, HARDCLIP_MAJOR
from provision_neural import checked_bundle
from counter_delta import counter_delta
from pluto_ctl import CtlClient
from pluto_modem_test import setup_bnn
from pluto_regs import Pluto

REGS = [
    'RX_OK',
    'RX_BAD',
    'RX_IDLE',
    'RX_FRAMES',
    'RX_OVERRUNS',
    'TX_UNDERRUNS',
    'TX_BLOCKS_SENT',
    'BNN_CTRL',
    'BNN_STATUS',
    'MCS',
    'SIGMA2',
    'W_SCALE',
    'BAND_CFG',
    'TDD_STAT',
    'TDD_CFG',
    'TDD_TXMASK',
    'TDD_RXMASK',
    'RX_NOISE',
    'RX_SIG',
    'VERSION',
    'PLANE_ACTIVATION',
    'LINK_CTRL_STATUS',
]


def snapshot(client):
    return dict(zip(REGS, client.reg_get_many(REGS)))


def read_pilot_sample(client, previous_blocks, begin):
    counters = ['RX_OK', 'RX_BAD', 'RX_IDLE', 'RX_NOISE', 'RX_SIG', 'RX_NOISE']
    ok, bad, idle, noise, signal, check = client.reg_get_many(counters)
    blocks = ok + bad + idle
    # The two pilot looks each include noise. The signal register has an
    # extra one-bit right shift, hence estimated |H|^2/sigma^2 = 2*S/N - 1.
    ratio = 2 * signal / noise - 1 if noise else 0
    fresh = blocks != previous_blocks
    snr_db = None
    if fresh and check == noise and ratio > 0:
        snr_db = 10 * math.log10(ratio)
    sample = dict(elapsed_s=time.monotonic() - begin, rx_noise=noise, rx_sig=signal,
                  rx_noise_check=check, blocks_advanced=fresh, snr_db=snr_db)
    return sample, blocks


def stop(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def enable_schedule(gain_index, cycles, plane_enabled, baseline_only, mixed):
    if mixed:
        modes = (0, 1, 4, 5)
        return [
            modes[(offset + cycle + gain_index) % 4]
            for cycle in range(cycles)
            for offset in (0, 1, 3, 2)
        ]
    states = [0] if baseline_only else ([0, 4, 4, 0] if gain_index % 2 == 0 else [4, 0, 0, 4])
    return [state | int(plane_enabled) for state in states * cycles]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--receiver', required=True, help='hub receiving measured uplink')
    ap.add_argument('--sender', required=True, help='rover transmitting measured uplink')
    ap.add_argument('--model', type=Path, help='explicit decoder program; default selected modulation of hardclip bundle')
    ap.add_argument('--mod', type=int, choices=(0,1,2), default=1)
    ap.add_argument('--models', type=Path, default=DEFAULT_MODELS)
    ap.add_argument('--plane', type=Path)
    ap.add_argument(
        '--mix-enables', action='store_true', help='counterbalance both independent model enables'
    )
    ap.add_argument('--gains', required=True, nargs='+', type=float)
    ap.add_argument('--reference-gain', type=float, default=-12)
    ap.add_argument('--seconds', type=float, default=4)
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument(
        '--baseline-only', action='store_true', help='power scouting using the classical demapper'
    )
    ap.add_argument('--schedule-offset', type=int,
                    help='rotate enable order by sorted gain index plus this run offset')
    ap.add_argument('--cycles', type=int, default=1, help='four-phase comparisons per gain')
    ap.add_argument('--seed', type=int, default=90713)
    args = ap.parse_args()
    if (
        args.receiver == args.sender
        or args.seconds < 1
        or args.cycles < 1
        or any(not -89.75 <= g <= 0 for g in [*args.gains, args.reference_gain])
    ):
        ap.error('invalid endpoints, duration or RF gain')
    if args.model is None:
        args.model = args.models / f'mod{args.mod}.json'
    if args.mix_enables and args.plane is None:
        args.plane = args.model.parent/'joint_plane.kbd'
    if args.mix_enables and (not args.plane or args.baseline_only):
        ap.error('--mix-enables requires a plane and a decoder')
    model = json.loads(args.model.read_text())
    args.out.mkdir(parents=True, exist_ok=False)
    clients = [CtlClient(ip) for ip in [args.receiver, args.sender]]
    before = [snapshot(c) for c in clients]
    check_program_activation(model,before[0]['VERSION'],before[0].get('PLANE_ACTIVATION',0))
    if before[0]['VERSION'] >> 16 == HARDCLIP_MAJOR:
        if args.plane and args.plane.parent.resolve()!=args.model.parent.resolve():
            raise ValueError('hardclip benchmark requires a paired model directory')
        checked_bundle(args.model.parent,before[0]['VERSION'],before[0].get('PLANE_ACTIVATION',0))
    if args.plane:
        error=hw_compat(before[0]['VERSION'],read_kbd(args.plane)[0],
                        plane_activation=before[0].get('PLANE_ACTIVATION',0))
        if error:raise ValueError(error)
    if any(c.reg_get(2) for c in clients):
        raise RuntimeError('trial requires two idle modems')
    result = dict(
        receiver=args.receiver,
        sender=args.sender,
        seed=args.seed,
        started_unix=time.time(),
        frequency_hz=906000000,
        reference_gain_db=args.reference_gain,
        model_sha256=hashlib.sha256(args.model.read_bytes()).hexdigest(),
        plane_sha256=hashlib.sha256(args.plane.read_bytes()).hexdigest() if args.plane else None,
        setup=before,
        commands=[],
        phases=[],
    )

    def save():
        (args.out / 'trial.json').write_text(json.dumps(result, indent=2) + '\n')

    with ExitStack() as stack:
        for c in clients:
            stack.callback(c.close)
        sink = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        sink.bind(('127.0.0.1', 5001))
        sink.setblocking(False)
        src = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        proc = []
        setup_bnn(Pluto(args.receiver, ctl='udp'), str(args.plane) if args.plane else None)
        if not args.baseline_only:
            load(clients[0], model)
        # Disable the decoder and plane after both bridges have stopped.
        stack.callback(clients[0].reg_set, 40, before[0]['BNN_CTRL'] & ~7)
        for side, role, ip, gain, port in [
            (1, 'rover', args.sender, args.gains[0], 6000),
            (0, 'hub', args.receiver, args.reference_gain, 5000),
        ]:
            cmd = [
                str(HERE / 'build/kbnn_udp'),
                '--role',
                role,
                '--frame-profile',
                'fixed',
                '--ip',
                ip,
                '--listen',
                f'127.0.0.1:{port}',
                '--forward',
                f'127.0.0.1:{port+1}',
                '--freq',
                '906000000',
                '--mod',
                str(model['mod']),
                '--eblk',
                '20',
                '--iters',
                '6',
                '--repeat',
                '1',
                '--band',
                '255',
                '--slots',
                '15',
                '--tx-gain',
                str(gain),
                '--plane',
                'on' if side == 0 and args.plane else 'off',
                '--decoder',
                'on' if side == 0 and not args.baseline_only else 'off',
            ]
            log = stack.enter_context((args.out / f'{role}.log').open('w'))
            node = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
            proc.append(node)
            stack.callback(stop, node)
            result['commands'].append(cmd)
            time.sleep(0.6)
        time.sleep(3)

        def healthy():
            if any(p.poll() is not None for p in proc):
                raise RuntimeError('bridge exited, inspect node logs')
            if clients[1].reg_get('TDD_STAT') >> 31 != 1:
                raise RuntimeError('UE lost reference')

        healthy()
        ctx = iio.Context('ip:' + args.sender)
        tx = ctx.find_device('ad9361-phy').find_channel('voltage0', True)
        original = tx.attrs['hardwaregain'].value.split()[0]
        stack.callback(setattr, tx.attrs['hardwaregain'], 'value', original)
        plane_ctrl = clients[0].reg_get(40) & ~4
        for gi, gain in enumerate(args.gains):
            tx.attrs['hardwaregain'].value = str(gain)
            time.sleep(2)
            schedule_index = gi if args.schedule_offset is None else (
                sorted(args.gains).index(gain) + args.schedule_offset
            )
            states = enable_schedule(
                schedule_index, args.cycles, bool(args.plane), args.baseline_only, args.mix_enables
            )
            for phase, enables in enumerate(states):
                healthy()
                ctrl = (plane_ctrl & ~5) | enables
                clients[0].reg_set(40, ctrl)
                time.sleep(0.4)
                a = snapshot(clients[0])
                if a['BNN_CTRL'] != ctrl:
                    raise RuntimeError('enable readback')
                while True:
                    try:
                        sink.recv(65535)
                    except BlockingIOError:
                        break
                # Reuse the payload sequence across the arms of each comparison.
                payload_seed = (
                    args.seed + gi * max(50, 2 * args.cycles) + phase // (4 if args.mix_enables else 2)
                )
                rng = random.Random(payload_seed)
                expected = set()
                seen = set()
                received_bytes = 0
                wall_begin = time.time()
                begin = time.monotonic()
                count = int(args.seconds * 100)
                pilot_samples = []
                last_blocks = sum(a[k] for k in ('RX_OK', 'RX_BAD', 'RX_IDLE'))
                for i in range(count):
                    data = rng.randbytes(256)
                    expected.add(data)
                    src.sendto(data, ('127.0.0.1', 6000))
                    # One batched read per 100 ms, inside the measurement window.
                    if i % 10 == 5:
                        sample, last_blocks = read_pilot_sample(clients[0], last_blocks, begin)
                        pilot_samples.append(sample)
                    time.sleep(max(0, begin + (i + 1) * 0.01 - time.monotonic()))
                    while True:
                        try:
                            packet = sink.recv(65535)
                        except BlockingIOError:
                            break
                        if packet in expected and packet not in seen:
                            received_bytes += len(packet)
                            seen.add(packet)
                dt = time.monotonic() - begin
                b = snapshot(clients[0])
                timely_bytes = received_bytes
                time.sleep(0.15)
                while True:
                    try:
                        packet = sink.recv(65535)
                    except BlockingIOError:
                        break
                    if packet in expected:
                        seen.add(packet)
                healthy()
                delta = {k: counter_delta(a[k],b[k]) for k in REGS[:7]}
                total = delta['RX_OK'] + delta['RX_IDLE'] + delta['RX_BAD']
                if not total:
                    raise RuntimeError('no observed blocks')
                pilot_db = [sample['snr_db'] for sample in pilot_samples if sample['snr_db'] is not None]
                row = dict(
                    pilot_samples=pilot_samples,
                    snr_valid_samples=len(pilot_db),
                    mean_snr_db=mean(pilot_db) if pilot_db else None,
                    mod=model['mod'],
                    gain=float(tx.attrs['hardwaregain'].value.split()[0]),
                    plane=bool(enables & 1),
                    decoder=bool(enables & 4),
                    before=a,
                    after=b,
                    delta=delta,
                    crc_bler=delta['RX_BAD'] / total,
                    blocks=total,
                    start_unix=wall_begin,
                    phase=phase,
                    seed=payload_seed,
                    duration_s=dt,
                    packets_sent=count,
                    packets_received=len(seen),
                    payload_bytes=256,
                    goodput_kbps=8 * timely_bytes / dt / 1000,
                )
                result['phases'].append(row)
                save()
                print(gain, enables, delta['RX_BAD'], total, len(seen), count, flush=True)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    main()
