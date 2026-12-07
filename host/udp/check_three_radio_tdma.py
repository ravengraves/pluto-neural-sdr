"""Verify two independently attributed uplinks and a broadcast downlink with three Pluto radios."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import random
import socket
import subprocess
import sys
import time

from check_frame_profile import HERE, stop, wait_for
from link_control import FrameProfile, LinkControl, SlotOwnership


def measure(src, sinks, ports, count, seed):
    rng = random.Random(seed)
    packets = [[rng.randbytes(128) for _ in range(count)] for _ in ports]
    owner = {packet: i for i, sent in enumerate(packets) for packet in sent}
    seen = [[set() for _ in ports] for _ in ports]
    for j in range(count):
        for i, port in enumerate(ports):
            src.sendto(packets[i][j], ('127.0.0.1', port))
        time.sleep(.06)
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        for i,sink in enumerate(sinks):
            try:
                while True:
                    pkt = sink.recv(65535)
                    if pkt in owner:
                        seen[i][owner[pkt]].add(pkt)
            except BlockingIOError:
                pass
        time.sleep(.01)
    return [[len(messages) for messages in receiver] for receiver in seen]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('nr','ue1','ue2'):
        p.add_argument('--'+name, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--packets', type=int, default=30)
    p.add_argument('--tx-gain', type=float, default=-18)
    args=p.parse_args()
    ips=[args.nr,args.ue1,args.ue2]
    if len(set(ips)) != 3 or args.packets < 1:
        p.error('three distinct radios and a positive packet count are required')
    args.out.mkdir(parents=True, exist_ok=False)
    ports=(5100,6100,7100)
    profile=FrameProfile(0,20,6,1,0x18,0,1,3)
    report=dict(profile=profile.pack(),offered_per_sender=args.packets,tx_gain=args.tx_gain,phases=[])
    with ExitStack() as stack:
        nodes=[stack.enter_context(LinkControl(ip)) for ip in ips]
        if any(n.client.reg_get('MODE') for n in nodes):
            raise RuntimeError('three idle radios required')
        src=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
        sinks=[]
        for port in ports:
            sink=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
            sink.bind(('127.0.0.1',port+1))
            sink.setblocking(False)
            sinks.append(sink)
        procs={}
        for i in (1,2,0):
            if i:
                cmd=[sys.executable,str(HERE/'start_ue.py'),'--tx-mask',hex(1<<i),'--rx-mask','1']
            else:
                cmd=[str(HERE/'build/kbnn_udp'),'--role','hub','--frame-profile','auto','--slots','3',
                     '--tx-mask','1','--rx-mask','6','--mod','0','--eblk','20','--iters','6','--repeat','1']
            cmd+=['--ip',ips[i],'--listen',f'127.0.0.1:{ports[i]}','--forward',f'127.0.0.1:{ports[i]+1}',
                  '--plane','on','--decoder','on','--band','0x18','--tx-gain',str(args.tx_gain)]
            log=stack.enter_context((args.out/f'node{i}.log').open('w'))
            proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
            stack.callback(stop,proc)
            procs[i]=proc
            wait_for(lambda: nodes[i].client.reg_get('MODE')==1,20,f'node {i} startup')
        for node in nodes:
            node.wait_peer(profile,timeout=15)
        for ix in range(2):
            if ix:
                # Release UE1's old slot, move UE2 into it, then grant UE1 the vacated slot.
                for i,tx in ((1,0),(2,2),(1,4)):
                    nodes[i].set_slots(SlotOwnership(tx,1))
            ownership=[node.ownership() for node in nodes]
            if [(o.tx,o.rx) for o in ownership] != [(1,6),((4 if ix else 2),1),((2 if ix else 4),1)]:
                raise RuntimeError(f'unexpected active masks {ownership}')
            time.sleep(.4)
            counts=measure(src,sinks,ports,args.packets,914552+ix)
            row=dict(active_masks=[vars(o) for o in ownership],received_by_receiver_sender=counts,
                     pids=[procs[i].pid for i in range(3)])
            report['phases'].append(row)
            (args.out/'results.json').write_text(json.dumps(report,indent=2)+'\n')
            print(row,flush=True)
            if min(counts[0][1],counts[0][2],counts[1][0],counts[2][0])*2 < args.packets:
                raise RuntimeError('fewer than half of offered packets delivered on one or more paths')
            if counts[1][2] or counts[2][1] or any(counts[i][i] for i in range(3)):
                raise RuntimeError('payload reached an unexpected receiver')
            if any(proc.poll() is not None for proc in procs.values()):
                raise RuntimeError('bridge exited during TDMA test')
    print('PASS three-radio TDMA and live UE slot exchange')


if __name__=='__main__':
    main()
