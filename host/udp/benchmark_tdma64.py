"""Measure sustained three-radio UDP payload goodput on a live 64-QAM TDMA link."""
import argparse
import csv
from contextlib import ExitStack
import json
import math
from pathlib import Path
import random
import socket
import subprocess
import time

from check_frame_profile import HERE, stop, wait_for
from link_control import FrameProfile, LinkControl


PORTS = (5100, 6100, 7100)
# (receiver, sender); the first two paths carry the same broadcast payloads.
PATHS = ((1, 0), (2, 0), (0, 1), (0, 2))
LABELS = ('nr_ue1', 'nr_ue2', 'ue1_nr', 'ue2_nr')


def trial(src, sinks, mbps, size, seconds, seed):
    # Keep traffic flowing during warmup. Start the clock before the first measured send
    # and stop it before draining queued packets. Late deliveries cannot inflate goodput.
    rng = random.Random(seed)
    spacing = size * 8 / (mbps * 1e6)
    count = math.ceil(seconds / spacing)
    warm = math.ceil(2 / spacing)
    batches = [[rng.randbytes(size) for _ in PORTS] for _ in range(warm + count)]
    owner = {pkt: (sender, seq) for seq, batch in enumerate(batches[warm:])
             for sender, pkt in enumerate(batch)}
    seen = [set() for _ in PATHS]
    late = [set() for _ in PATHS]

    def receive(after_window):
        for rx, sock in enumerate(sinks):
            while True:
                try:
                    pkt = sock.recv(65535)
                except BlockingIOError:
                    break
                if pkt in owner:
                    sender, seq = owner[pkt]
                    path = (rx, sender)
                    if path not in PATHS:
                        raise RuntimeError(f'unexpected UDP path {path}')
                    i = PATHS.index(path)
                    (late if after_window or time.monotonic() >= end else seen)[i].add(seq)

    start = time.monotonic()
    begin = start + warm * spacing
    end = begin + seconds
    sent = 0
    for seq, batch in enumerate(batches):
        target = start + seq * spacing
        while time.monotonic() < target:
            receive(False)
            time.sleep(min(.001, max(0, target - time.monotonic())))
        if time.monotonic() >= end:
            break
        for port, pkt in zip(PORTS, batch):
            src.sendto(pkt, ('127.0.0.1', port))
        if seq >= warm:
            sent += 1
    if sent < .99 * count:
        raise RuntimeError(f'host sent {sent} of {count} planned packets per sender')
    while time.monotonic() < end:
        receive(False)
        time.sleep(.0005)
    while time.monotonic() < end + 2:
        receive(True)
        time.sleep(.001)
    unit = size * 8 / seconds / 1e6
    common = len(seen[0] & seen[1])
    result = dict(seed=seed, offered_mbps_each=mbps, sent_each=sent, seconds=seconds,
                  udp_payload_bytes=size, common_downlink_packets=common,
                  aggregate_mbps=(common + len(seen[2]) + len(seen[3])) * unit)
    for i, label in enumerate(LABELS):
        result[label + '_packets'] = len(seen[i])
        result[label + '_mbps'] = len(seen[i]) * unit
        result[label + '_loss_pct'] = 100 * (1 - len(seen[i] | late[i]) / sent)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for role in ('nr', 'ue1', 'ue2'):
        p.add_argument('--' + role, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--frames', choices=('2/1/1', '2/2/2', '4/4/4'), default='2/1/1',
                   help='TX frames per superframe for NR, UE1 and UE2')
    p.add_argument('--neural', choices=('off', 'on', 'paired'), default='off',
                   help='enable the resident receiver, or alternate matched off/on trials')
    p.add_argument('--tx-gain', type=float, default=-12)
    p.add_argument('--eblk', type=int, default=20)
    p.add_argument('--band', type=lambda v: int(v, 0), default=255)
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--runs', type=int, default=3)
    p.add_argument('--seed', type=int, default=804637)
    p.add_argument('--payload', type=int, default=1200)
    p.add_argument('--loads', type=float, nargs='+', default=[.25, .75, 1.5, 3, 6])
    args = p.parse_args()
    ips = (args.nr, args.ue1, args.ue2)
    if (len(set(ips)) != 3 or args.runs < 1 or args.seconds < 1
            or not 16 <= args.payload <= 1472 or not math.isfinite(args.seconds)
            or any(not math.isfinite(v) or v <= 0 for v in args.loads)):
        p.error('invalid endpoints, run length, payload size or offered loads')
    nr, ue1, ue2 = map(int, args.frames.split('/'))
    # Slot zero contains the NR synchronization pair. Each later slot carries one frame.
    slots = nr + ue1 + ue2 - 1
    down = (1 << (nr - 1)) - 1
    up1 = ((1 << ue1) - 1) << (nr - 1)
    up2 = ((1 << ue2) - 1) << (nr - 1 + ue1)
    profile = FrameProfile(2, args.eblk, 6, 1, args.band, 0, 1, slots)
    args.out.mkdir(parents=True, exist_ok=False)
    masks = [(down, up1 | up2), (up1, down), (up2, down)]
    with ExitStack() as stack:
        nodes = [stack.enter_context(LinkControl(ip)) for ip in ips]
        if any(n.client.reg_get('MODE') for n in nodes):
            raise RuntimeError('three idle radios required')
        versions = [n.client.reg_get('VERSION') for n in nodes]
        def verify_neural(node, mode):
            state = node.status()
            enabled = mode == 'on'
            if (state['neural_pending'] or any(state[key] != enabled for key in
                    ('requested_plane', 'requested_decoder', 'applied_plane', 'applied_decoder'))
                    or (enabled and not (state['matching_plane'] and state['matching_decoder']))):
                raise RuntimeError(f'neural readback mismatch: {state}')
            return state

        initial_mode = 'off' if args.neural == 'paired' else args.neural
        commands = {}
        procs = []
        sinks = []
        for port in PORTS:
            sink = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            sink.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1048576)
            sink.bind(('127.0.0.1', port + 1))
            sink.setblocking(False)
            sinks.append(sink)
        src = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        for node in nodes:
            stack.callback(node.client.reg_set, 'BNN_CTRL', node.client.reg_get('BNN_CTRL'))
        for i in (1, 2, 0):
            cmd = [str(HERE / 'build/kbnn_udp'), '--role', 'rover' if i else 'hub',
                   '--frame-profile', 'auto', '--ip', ips[i], '--freq', '906000000',
                   '--tx-gain', str(args.tx_gain), '--band', hex(args.band),
                   '--plane', initial_mode, '--decoder', initial_mode, '--slots', str(slots),
                   '--tx-mask', str(masks[i][0]), '--rx-mask', str(masks[i][1]),
                   '--mod', '2', '--eblk', str(args.eblk), '--iters', '6', '--repeat', '1',
                   '--listen', f'127.0.0.1:{PORTS[i]}', '--forward', f'127.0.0.1:{PORTS[i]+1}']
            commands[i] = cmd
            log = stack.enter_context((args.out / f'node{i}.log').open('w'))
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
            stack.callback(stop, proc)
            procs.append(proc)
            wait_for(lambda: nodes[i].client.reg_get('MODE') == 1, 20, f'node {i} startup')
        (args.out / 'setup.json').write_text(json.dumps(dict(
            profile=vars(profile), versions=versions, commands=commands), indent=2) + '\n')
        with (args.out / 'results.csv').open('x', newline='') as f:
            writer = None
            for run in range(args.runs):
                for index in range(len(args.loads)):
                    k = (index + run) % len(args.loads)
                    for i, node in enumerate(nodes):
                        node.wait_peer(profile, timeout=15)
                        mask = node.ownership()
                        if (mask.tx, mask.rx) != masks[i]:
                            raise RuntimeError(f'wrong slot masks for {ips[i]}')
                    counters = ('RX_OK', 'RX_BAD', 'RX_IDLE', 'RX_OVERRUNS', 'TX_UNDERRUNS', 'BNN_STATUS')
                    modes = ('off', 'on') if args.neural == 'paired' else (args.neural,)
                    if args.neural == 'paired' and (run + k) % 2:
                        modes = modes[::-1]
                    for mode in modes:
                        if args.neural == 'paired':
                            for node in nodes:
                                node.set_neural(plane=mode == 'on', decoder=mode == 'on', timeout=10)
                            time.sleep(.5)
                        states = [verify_neural(node, mode) for node in nodes]
                        before = [node.client.reg_get_many(counters) for node in nodes]
                        row = trial(src, sinks, args.loads[k], args.payload, args.seconds,
                                    args.seed + run * len(args.loads) + k)
                        if any(proc.poll() is not None for proc in procs):
                            raise RuntimeError('bridge exited during trial')
                        for i, label in enumerate(('nr', 'ue1', 'ue2')):
                            after = nodes[i].client.reg_get_many(counters)
                            for name, a, b in zip(counters, before[i], after):
                                if name == 'BNN_STATUS':
                                    row[label + '_bnn_status'] = f'{b:#010x}'
                                    if versions[i] >> 16 == 9 and b & 2:
                                        raise RuntimeError(f'compact decoder FIFO overflow at {ips[i]}')
                                else:
                                    row[label + '_' + name.lower()] = (b - a) & 0xffffffff
                            verify_neural(nodes[i], mode)
                            row[label + '_plane'] = int(states[i]['applied_plane'])
                            row[label + '_decoder'] = int(states[i]['applied_decoder'])
                        row['frames'] = args.frames
                        row['neural'] = mode
                        row['run'] = run + 1
                        if writer is None:
                            writer = csv.DictWriter(f, fieldnames=row)
                            writer.writeheader()
                        writer.writerow(row)
                        f.flush()
                        print(run + 1, mode, args.loads[k], round(row['aggregate_mbps'], 3), flush=True)



if __name__ == '__main__':
    main()
