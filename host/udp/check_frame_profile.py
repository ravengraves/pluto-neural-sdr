"""Start a UE once, change only the on-air NR profile, and verify both UDP directions."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import json
from pathlib import Path
import random
import socket
import subprocess
import sys
import time

from benchmark_neural_llr import HERE, CtlClient, stop
from link_control import FrameProfile, LinkControl, SlotOwnership, assign_slots, swap_roles


def wait_for(condition, timeout, name):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(.05)
    raise RuntimeError(f'timeout waiting for {name}')


def start_node(stack, ip, role, out, extra, neural):
    port = 5000 if role == 'hub' else 6000
    executable = ([sys.executable, str(HERE/'start_ue.py')] if role == 'rover' else
                  [str(HERE/'build/kbnn_udp'), '--role', role])
    cmd = [*executable, '--ip', ip, '--listen', f'127.0.0.1:{port}',
           '--forward', f'127.0.0.1:{port+1}', '--tx-gain', '-18', '--plane', neural, '--decoder', neural, *extra]
    log = stack.enter_context(out.open('w'))
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
    stack.callback(stop, proc)
    return cmd, proc


def transfer(src, sinks, count, seed):
    rng = random.Random(seed)
    expected = [set(), set()]
    seen = [set(), set()]
    for i in range(count):
        for direction, port in enumerate((6000, 5000)):
            packet = rng.randbytes(192)
            expected[direction].add(packet)
            src.sendto(packet, ('127.0.0.1', port))
        time.sleep(.04)
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        for i, sink in enumerate(sinks):
            try:
                while True:
                    pkt = sink.recv(65535)
                    if pkt in expected[i]:
                        seen[i].add(pkt)
            except BlockingIOError:
                pass
        if all(len(v) == count for v in seen):
            break
        time.sleep(.01)
    return [len(v) for v in seen]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--nr', required=True)
    parser.add_argument('--ue', required=True)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--neural', choices=['on','off'], default='on')
    parser.add_argument('--packets', type=int, default=30)
    args = parser.parse_args()
    if args.nr == args.ue or args.packets < 1:
        parser.error('two radios and at least one packet required')
    args.out.mkdir(parents=True, exist_ok=False)
    report = dict(phases=[])
    with ExitStack() as stack:
        nr, ue = CtlClient(args.nr), CtlClient(args.ue)
        for c in (nr, ue):
            stack.callback(c.close)
            if c.reg_get('MODE') or c.reg_get('VERSION') & 0xc0 != 0xc0:
                raise RuntimeError('both radios must be idle and support the live NR profile')
        src = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        sinks = []
        for port in (5001, 6001):
            s = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            s.bind(('127.0.0.1', port))
            s.setblocking(False)
            sinks.append(s)
        report['ue_command'], rover = start_node(stack, args.ue, 'rover', args.out/'ue.log',
                                                  ['--band','0xff','--tx-mask', '0x6', '--rx-mask','1'], args.neural)
        wait_for(lambda: ue.reg_get('MODE') == 1, 15, 'UE startup')
        time.sleep(.5)
        if ue.reg_get('BOOT_STATUS') & 1:
            raise RuntimeError('UE acquired a profile with NR off')
        # Each NR starts with a different profile. The UE bridge stays up.
        for ix, (mod, e, iters, rep, band, rs, guard, slots) in enumerate([
                (0, 20, 6, 1, 255, 0, 1, 3),
                (1, 24, 8, 2, 24, 1, 2, 4),
                (2, 20, 6, 4, 8, 0, 1, 3)]):
            wanted = mod | e<<2 | iters<<8 | (rep.bit_length()-1)<<13 | rs<<15 | band<<16 | guard<<24 | (slots-1)<<27
            with ExitStack() as trial:
                options = ['--mod',str(mod),'--eblk',str(e),'--iters',str(iters),'--repeat',str(rep),'--band',str(band),
                           '--rs',str(rs),'--guard',str(guard),'--slots',str(slots)]
                command, hub = start_node(trial, args.nr, 'hub', args.out/f'nr-{ix}.log', options, args.neural)

                def acquired():
                    if hub.poll() is not None or rover.poll() is not None:
                        raise RuntimeError('bridge exited during acquisition')
                    return ue.reg_get('BOOT_STATUS') & 1 and ue.reg_get('BOOT_PROFILE')==wanted and ue.reg_get('TDD_STAT')>>31

                if ix:
                    time.sleep(0.4)
                    if ue.reg_get('BOOT_STATUS') & 1:
                        raise RuntimeError('UE accepted a mismatched band')
                    with LinkControl(args.ue) as uc:
                        uc.set_ue_band(band)
                wait_for(acquired, 20, f'profile {wanted:#010x}')
                time.sleep(1)
                phases = [set(), set()]
                groups = [set(), set()]
                deadline = time.monotonic()+2
                while time.monotonic()<deadline:
                    for peer, client in enumerate((ue, nr)):
                        status = client.reg_get('BOOT_STATUS')
                        if status & 1 and ((status >> 7) & 1) == peer:
                            phases[peer].add((status >> 1) & 3)
                            groups[peer].add((status >> 3) & 15)
                    if all(v == set(range(rep)) for v in phases) and all(len(v)>1 for v in groups):
                        break
                    time.sleep(.002)
                sample_regs = ['BOOT_STATUS','TX_BLOCKS_SENT','RX_OK','RX_BAD']
                nr_initial = nr.reg_get_many(sample_regs)
                initial = ue.reg_get_many(sample_regs)
                counts = transfer(src, sinks, args.packets, 70152+ix)
                final = ue.reg_get_many(sample_regs)
                nr_final = nr.reg_get_many(sample_regs)
                def block_counts(before, after):
                    good = (after[2]-before[2]) & 0xffffffff
                    bad = (after[3]-before[3]) & 0xffffffff
                    return dict(good=good,bad=bad,bler=bad/(good+bad) if good+bad else None)
                row = dict(nr_command=command, ue_profile=ue.reg_get('BOOT_PROFILE'), expected=wanted, before=initial, after=final,
                           uplink=counts[0], downlink=counts[1], peer_phases=[sorted(p) for p in phases], peer_groups=[sorted(g) for g in groups],
                           sent_per_direction=args.packets, uplink_blocks=block_counts(nr_initial,nr_final), downlink_blocks=block_counts(initial,final))
                report['phases'].append(row)
                (args.out/'results.json').write_text(json.dumps(report, indent=2)+'\n')
                print(row, flush=True)
                if (not acquired() or min(counts)*2 < args.packets or any(p != set(range(rep)) for p in phases)
                        or any(len(g)<2 for g in groups)):
                    raise RuntimeError('profile readback or payload delivery failed')
                if ix == 2:
                    profile = FrameProfile(0, 24, 8, 1, 24, 1, 2, 4)
                    wanted = profile.pack()
                    with LinkControl(args.nr) as nc, LinkControl(args.ue) as uc, ThreadPoolExecutor(1) as worker:
                        stream_count = max(75,args.packets)
                        stream = worker.submit(transfer,src,sinks,stream_count,70155)
                        time.sleep(.25)
                        nc.apply_profile(profile)
                        nc.apply_profile(profile)
                        wait_for(lambda: not ue.reg_get('BOOT_STATUS') & 1, 5, 'UE band rejection')
                        uc.set_ue_band(profile.band)
                        uc.wait_peer(profile)
                        nc.wait_peer(profile)
                        toggles = []
                        for plane, decoder in [(False, False), (True, False), (False, True), (True, True)]:
                            nstate = nc.set_neural(plane=plane,decoder=decoder)
                            ustate = uc.set_neural(plane=decoder,decoder=plane)
                            toggles.append(dict(nr=nstate,ue=ustate))
                        during = stream.result()
                        original_nr, original_ue = nc.ownership(), uc.ownership()
                        nr_slots, ue_slots = SlotOwnership(3, 4), SlotOwnership(4, 3)
                        moving = worker.submit(transfer,src,sinks,stream_count,70156)
                        time.sleep(.2)
                        assign_slots(nc,uc,nr_slots,ue_slots)
                        if nc.ownership() != nr_slots or uc.ownership() != ue_slots:
                            raise RuntimeError('slot ownership readback failed')
                        movement_counts = moving.result()
                        swap_roles(nc,uc,profile=profile,new_nr_slots=nr_slots,new_ue_slots=ue_slots)
                        after_swap = transfer(src,sinks,args.packets,70157)
                        swapped = dict(old_nr=nc.status(),old_ue=uc.status(),received_host_ports=after_swap)
                        if min(after_swap)*2 < args.packets or not all(movement_counts):
                            raise RuntimeError(f'payload delivery after slot/role switch: {swapped}')
                        swap_roles(uc,nc,profile=profile,new_nr_slots=original_nr,new_ue_slots=original_ue)
                        counts = transfer(src,sinks,args.packets,70158)
                        report['live_change'] = dict(expected=wanted, ue_profile=ue.reg_get('BOOT_PROFILE'),
                            stream_sent=stream_count, stream_received_ul_dl=during, final_sent=args.packets,
                            final_received_ul_dl=counts, nr_pid=hub.pid, ue_pid=rover.pid, neural=toggles,
                            slot_change_received=movement_counts, reversed_roles=swapped)
                    (args.out/'results.json').write_text(json.dumps(report,indent=2)+'\n')
                    print('live change',report['live_change'],flush=True)
                    if not acquired() or not all(during) or min(counts)*2 < args.packets:
                        raise RuntimeError('live NR profile change failed')
            wait_for(lambda: not ue.reg_get('BOOT_STATUS') & 1, 10, 'UE to invalidate the expired profile')
    print('PASS UE inherited three NR profiles and delivered traffic in both directions')


if __name__ == '__main__':
    main()
