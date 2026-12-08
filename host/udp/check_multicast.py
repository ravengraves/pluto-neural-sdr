"""Measure the six directed paths, live read-mask changes and host group filtering."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import random
import socket
import subprocess
import time

from check_frame_profile import HERE, stop, wait_for
from check_three_radio_tdma import measure as measure_raw
from link_control import FrameProfile, LinkControl, SlotOwnership


ADDRESSES = (17, 43, 201)
GROUPS = (0, 7, 9)
PORTS = (5100, 6100, 7100)
READ_MASKS = (6, 5, 3)
REGISTERS = ('NODE_ADDRESS', 'ACTIVE_TX_MASK', 'ACTIVE_RX_MASK', 'TDD_STAT',
             'RX_OK', 'RX_BAD', 'AGC_STAT', 'RX_NOISE', 'RX_SIG', 'RX_OVERRUNS', 'TX_UNDERRUNS')


def measure(source, sinks, count, seed):
    rng = random.Random(seed)
    common = rng.randbytes(128)
    packets = [[common, *[rng.randbytes(128) for _ in range(count - 1)]] for _ in PORTS]
    received = [[set() for _ in PORTS] for _ in PORTS]
    duplicates = 0
    started = time.monotonic()
    for j in range(count):
        for i, port in enumerate(PORTS):
            source.sendto(packets[i][j], ('127.0.0.1', port))
        time.sleep(.06)
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        for i, sink in enumerate(sinks):
            while True:
                try:
                    datagram = sink.recv(65535)
                except BlockingIOError:
                    break
                if len(datagram) < 6 or datagram[:4] != b'KUA1' or datagram[4] not in ADDRESSES:
                    raise RuntimeError(f'invalid application header on receiver {i}')
                sender = ADDRESSES.index(datagram[4])
                payload = datagram[6:]
                if datagram[5] != GROUPS[sender] or payload not in packets[sender]:
                    raise RuntimeError(f'group, source address or payload mismatch on receiver {i}')
                duplicates += payload in received[i][sender]
                received[i][sender].add(payload)
        time.sleep(.01)
    return [[len(seen) for seen in row] for row in received], duplicates, time.monotonic() - started


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for role in ('nr', 'ue1', 'ue2'):
        parser.add_argument('--' + role, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--packets', type=int, default=30)
    parser.add_argument('--tx-gains', type=float, nargs=3, metavar=('NR', 'UE1', 'UE2'), default=(-18, -18, -18))
    args = parser.parse_args()
    ips = (args.nr, args.ue1, args.ue2)
    if len(set(ips)) != 3 or args.packets < 2:
        parser.error('three distinct radio IPs and at least two packets are required')
    args.out.mkdir(parents=True, exist_ok=False)
    profile = FrameProfile(0, 20, 6, 1, 0x18, 0, 1, 3)
    report = dict(ips=ips, addresses=ADDRESSES, groups=GROUPS, offered_per_sender=args.packets,
                  payload_bytes=128, tx_gains_db=args.tx_gains, frequency_hz=906000000,
                  profile=vars(profile), commands=[], phases=[])
    with ExitStack() as stack:
        links = [stack.enter_context(LinkControl(ip)) for ip in ips]
        if any(link.client.reg_get('MODE') or not link.status()['multicast_capable']
               for link in links):
            raise RuntimeError('all three radios must be idle and support addressed frames')
        source = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        sinks = []
        for port in PORTS:
            sink = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            sink.bind(('127.0.0.1', port + 1))
            sink.setblocking(False)
            sinks.append(sink)

        logs = {}

        def start(i, group=None, legacy=False):
            cmd = [str(HERE/'build/kbnn_udp'), '--role', 'hub' if i == 0 else 'rover',
                   '--frame-profile', 'auto', '--ip', ips[i], '--band', '0x18',
                   '--listen', f'127.0.0.1:{PORTS[i]}', '--forward', f'127.0.0.1:{PORTS[i]+1}',
                   '--tx-gain', str(args.tx_gains[i]), '--tx-mask', str(1 << i),
                   '--rx-mask', str(1 if legacy and i else READ_MASKS[i])]
            if not legacy:
                cmd += ['--rx-format', 'tagged', '--node-address', str(ADDRESSES[i]), '--tx-group', str(GROUPS[i])]
            if i == 0:
                cmd += ['--slots', '3', '--mod', '0', '--eblk', '20', '--iters', '6', '--repeat', '1']
            if group is not None:
                cmd += ['--join-group', str(group)]
            report['commands'].append(cmd)
            logs[i] = args.out/f'node{i}-{len(report["commands"])}.log'
            log = stack.enter_context(logs[i].open('w'))
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
            stack.callback(stop, proc)
            def running():
                if proc.poll() is not None:
                    raise RuntimeError(f'bridge {i} exited, see {log.name}')
                return links[i].client.reg_get('MODE') == 1
            wait_for(running, 25, f'node {i} startup')
            return proc

        procs = {}
        for i in (1, 2, 0):
            procs[i] = start(i)
        for phase in ('all_slots', 'swapped_slots', 'ue1_lead_only', 'ue1_broadcast_only', 'legacy'):
            expected_tx = [1, 2, 4]
            expected_rx = list(READ_MASKS)
            if phase == 'swapped_slots':
                links[1].set_slots(SlotOwnership(0, 1))
                links[2].set_slots(SlotOwnership(2, 5))
                links[1].set_slots(SlotOwnership(4, 3))
                expected_tx = [1, 4, 2]
                expected_rx = [6, 3, 5]
            if phase == 'ue1_lead_only':
                links[1].set_slots(SlotOwnership(0, 1))
                links[2].set_slots(SlotOwnership(4, 3))
                links[1].set_slots(SlotOwnership(2, 1))
                expected_rx[1] = 1
            if phase == 'ue1_broadcast_only':
                stop(procs[1])
                wait_for(lambda: links[1].client.reg_get('MODE') == 0, 10, 'UE1 to release board')
                procs[1] = start(1, group=0)
            if phase == 'legacy':
                for proc in procs.values():
                    stop(proc)
                for i in (1, 2, 0):
                    procs[i] = start(i, legacy=True)
                expected_rx = [6, 1, 1]
            for link in links:
                link.wait_peer(profile, timeout=25)
            time.sleep(1)
            def snapshot():
                return [dict(zip(REGISTERS, link.client.reg_get_many(REGISTERS))) for link in links]
            before = snapshot()
            for i, regs in enumerate(before):
                if (regs['ACTIVE_TX_MASK'], regs['ACTIVE_RX_MASK'], regs['NODE_ADDRESS'] & 255) != (
                        expected_tx[i], expected_rx[i], 0 if phase == 'legacy' else ADDRESSES[i]):
                    raise RuntimeError(f'node {i} addressing or slot-mask readback mismatch')
            seed = 7361 + len(report['phases'])
            if phase == 'legacy':
                started = time.monotonic()
                counts = measure_raw(source, sinks, PORTS, args.packets, seed)
                duration = time.monotonic() - started
                duplicates = None  # The legacy helper counts unique raw payloads.
            else:
                counts, duplicates, duration = measure(source, sinks, args.packets, seed)
            filtered = None
            if phase == 'ue1_broadcast_only':
                counters = [int(field.split('=')[1]) for line in logs[1].read_text().splitlines()
                            if line.startswith('STAT ') for field in line.split() if field.startswith('filtered_cells=')]
                filtered = max(counters, default=0)
            report['phases'].append(dict(phase=phase, received_by_receiver_sender=counts,
                                         ue1_group_filtered_cells=filtered,
                                         duplicates=duplicates, window_seconds=duration,
                                         payload_bits_per_second=[[round(n*128*8/duration, 1) for n in row]
                                                                  for row in counts],
                                         before=before, after=snapshot(),
                                         pids=[procs[i].pid for i in range(3)]))
            (args.out/'results.json').write_text(json.dumps(report, indent=2) + '\n')
            print(phase, counts, flush=True)
            if filtered == 0:
                raise RuntimeError('no CRC-valid group cells reached the UE1 host filter')
            if duplicates:
                raise RuntimeError('a sent application datagram was delivered twice')
            for i, row in enumerate(counts):
                for j, n in enumerate(row):
                    allowed = i != j and bool(expected_rx[i] & expected_tx[j])
                    if phase == 'ue1_broadcast_only' and i == 1 and j == 2:
                        allowed = False
                    if (allowed and n * 2 < args.packets) or (not allowed and n):
                        raise RuntimeError(f'{phase}: unexpected count {n} at receiver {i} from {j}')
    print('PASS direct addressed multicast, live mask, source and group filtering')


if __name__ == '__main__':
    main()
