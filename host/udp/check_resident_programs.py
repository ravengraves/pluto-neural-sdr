"""Exercise preloaded neural programs over a live uplink with host-controlled MCS."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import random
import socket
import subprocess
import time

from benchmark_neural_llr import HERE, CtlClient, snapshot, stop


def receive_window(sender, sink, count, seed):
    rng = random.Random(seed)
    payloads = [rng.randbytes(256) for _ in range(count)]
    received = set()
    start = time.monotonic()
    for index, data in enumerate(payloads):
        sender.sendto(data, ('127.0.0.1', 6000))
        time.sleep(max(0, start + .01 * (index + 1) - time.monotonic()))
    sink.settimeout(.25)
    while True:
        try:
            received.add(sink.recv(65535))
        except socket.timeout:
            break
    return len(received.intersection(payloads))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receiver', required=True)
    parser.add_argument('--sender', required=True)
    parser.add_argument('--erased-mod', type=int, choices=(0, 1, 2),
                        help='modulation preloaded with an all-zero diagnostic program; expect no payloads')
    parser.add_argument('--gain', type=float, default=-18)
    parser.add_argument('--settle', type=float, default=.6, help='seconds between MCS writes and first payload')
    parser.add_argument('--packets', type=int, default=100)
    parser.add_argument('--sequence', nargs='+', type=int, choices=(0, 1, 2), default=[0, 2, 1, 0, 1, 2, 0])
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if args.sender == args.receiver or args.packets < 1 or args.settle < 0 or not -89.75 <= args.gain <= 0:
        parser.error('invalid radio addresses, packet count or gain')
    args.out.mkdir(parents=True, exist_ok=False)
    with ExitStack() as stack:
        rx, tx = (CtlClient(ip) for ip in (args.receiver, args.sender))
        for c in (rx, tx):
            stack.callback(c.close)
            if c.reg_get('MODE'):
                raise RuntimeError('radio is already in use')
        if rx.reg_get('BNN_STATUS') & 0xf000 != 0xf000 or not rx.reg_get('VERSION') & 32:
            raise RuntimeError('load and verify all three programs before running')
        for c in (rx, tx):
            for reg in ('MCS', 'RX_MCS', 'BNN_CTRL'):
                stack.callback(c.reg_set, reg, c.reg_get(reg))
        sink = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        src = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        sink.bind(('127.0.0.1', 5001))
        sink.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, args.packets * 1024)
        nodes = []
        for ip, role, port in ((args.sender, 'rover', 6000), (args.receiver, 'hub', 5000)):
            log = stack.enter_context((args.out / f'{role}.log').open('w'))
            neural = 'on' if role == 'hub' else 'off'
            cmd = [str(HERE / 'build/kbnn_udp'), '--role', role, '--ip', ip, '--frame-profile', 'fixed', '--listen', f'127.0.0.1:{port}',
                   '--forward', f'127.0.0.1:{port+1}', '--freq', '906000000', '--mod', '0', '--eblk', '20',
                   '--iters', '6', '--repeat', '1', '--band', '255', '--slots', '15',
                   '--tx-gain', str(args.gain), '--plane', neural, '--decoder', neural]
            node = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
            nodes.append(node)
            stack.callback(stop, node)
            time.sleep(.6)
        time.sleep(3)
        if any(n.poll() is not None for n in nodes) or not tx.reg_get('TDD_STAT') >> 31:
            raise RuntimeError('bridge startup or uplink acquisition failed')
        # Keep the reference downlink on QPSK while varying the uplink.
        base = tx.reg_get('MCS') & ~3
        tx.reg_set('RX_MCS', 0x80000000 | base)
        report = dict(gain_db=args.gain, settle_seconds=args.settle, erased_mod=args.erased_mod, versions=[rx.reg_get('VERSION'), tx.reg_get('VERSION')], phases=[])
        for phase, mod in enumerate(args.sequence):
            rx.reg_set('RX_MCS', 0x80000000 | base | mod)
            tx.reg_set('MCS', base | mod)
            time.sleep(args.settle)
            a = snapshot(rx)
            seen = receive_window(src, sink, args.packets, 60571 + phase)
            b = snapshot(rx)
            counts = {k: (b[k]-a[k]) & 0xffffffff for k in ('RX_OK', 'RX_IDLE', 'RX_BAD', 'RX_OVERRUNS')}
            row = dict(mod=mod, received=seen, sent=args.packets, receiver_mcs=rx.reg_get('RX_MCS'),
                       sender_mcs=tx.reg_get('MCS'), ctrl=b['BNN_CTRL'], status=b['BNN_STATUS'], **counts)
            report['phases'].append(row)
            (args.out / 'results.json').write_text(json.dumps(report, indent=2) + '\n')
            print(row, flush=True)
            if (row['receiver_mcs'] != (0x80000000 | base | mod) or row['sender_mcs'] != (base | mod)
                    or b['BNN_CTRL'] & 5 != 5 or b['BNN_STATUS'] & 0xf000 != 0xf000
                    or not tx.reg_get('TDD_STAT') >> 31 or counts['RX_OVERRUNS']
                    or (mod == args.erased_mod and seen != 0)
                    or (mod != args.erased_mod and (not seen or not counts['RX_OK']))
                    or any(n.poll() is not None for n in nodes)):
                raise RuntimeError(f'live switching check failed in phase {phase}')


if __name__ == '__main__':
    main()
