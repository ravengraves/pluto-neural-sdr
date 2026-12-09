#!/usr/bin/env python3
"""Matched compact-receiver waterfall sweeps with raw pilot telemetry.

One directed link is swept at a time; the opposite transmitter remains at
the strong reference gain. Complete off/on pairs are the resumable unit.
"""
import argparse
import csv
from contextlib import ExitStack
import hashlib
import json
import math
import os
from pathlib import Path
import random
import socket
from statistics import mean
import subprocess
import time

import iio

from benchmark_neural_llr import snapshot, stop
from link_control import FrameProfile, LinkControl

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PORTS = (5100, 6100)
ADDRESSES = (17, 43)
MASKS = ((1, 6), (6, 1))
MODS = ('QPSK', '16-QAM', '64-QAM')
DIRECTIONS = ('NR to UE', 'UE to NR')
RX = ('RX_OK', 'RX_IDLE', 'RX_BAD')
SAMPLE = (*RX, 'RX_NOISE', 'RX_SIG', 'RX_NOISE', 'LINK_CTRL_STATUS', 'BNN_STATUS')
FIELDS = ('run', 'modulation', 'direction', 'gain_index', 'tx_gain_db', 'mode', 'seed',
          'start_unix', 'duration_s', 'observed_blocks', 'bad_blocks', 'bler',
          'udp_offered', 'udp_received', 'mean_snr_db', 'mean_rx_sig', 'mean_rx_noise',
          'snr_samples', 'counter_resets', 'counter_coverage_s', 'rx_overruns',
          'tx_underruns', 'engine_overflow', 'reference_ok', 'neural_active', 'history_active')


def atomic_json(path, value):
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(value, indent=1) + '\n')
    temp.replace(path)


def calibrate_grid(points, levels):
    """Pick a uniform gain grid spanning measured decode/acquisition transition."""
    points = sorted(points, key=lambda r: r['tx_gain_db'])
    good = [r for r in points if r['udp_received'] / r['udp_offered'] >= .80
            and r['bler'] is not None and r['bler'] <= .08]
    if not good:
        good = [r for r in points if r['udp_received'] / r['udp_offered'] >= .65]
    if not good:
        raise RuntimeError('scout never acquired a usable link')
    strong = min(r['tx_gain_db'] for r in good)
    weak = [r for r in points if r['tx_gain_db'] < strong and
            (r['udp_received'] / r['udp_offered'] <= .15 or
             (r['bler'] is not None and r['bler'] >= .65))]
    low = max((r['tx_gain_db'] for r in weak), default=points[0]['tx_gain_db'])
    step = max(.5, math.ceil(4 * (strong - low + 1) / (levels - 1)) / 4)
    start = round(4 * ((strong + low) / 2 - (levels - 1) * step / 2)) / 4
    return [start + i * step for i in range(levels)]


class BenchLink:
    def __init__(self, args, mod, log_dir, stack):
        self.args, self.mod = args, mod
        self.links = [stack.enter_context(LinkControl(ip)) for ip in (args.hub, args.ue)]
        self.clients = [link.client for link in self.links]
        for client in self.clients:
            version, mode, status, abi = client.reg_get_many(['VERSION','MODE','BNN_STATUS',61])
            if version != 0x9ffff or mode or status & 0xf000 != 0xf000 or abi != 0x52424431:
                raise RuntimeError(f'expected idle compact receiver, got {version:#x}/{mode}/{status:#x}/{abi:#x}')
            client.reg_set('BNN_CTRL', 0xf00)
        self.sinks = []
        for port in PORTS:
            sock = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1048576)
            sock.bind(('127.0.0.1', port + 1)); sock.setblocking(False)
            self.sinks.append(sock)
        self.src = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        self.contexts = [iio.Context('ip:'+ip) for ip in (args.hub, args.ue)]
        self.gains = [context.find_device('ad9361-phy').find_channel('voltage0', True).attrs['hardwaregain']
                      for context in self.contexts]
        self.procs = []
        commands = []
        for i in (1, 0):
            cmd = [str(HERE/'build/kbnn_udp'), '--role', 'rover' if i else 'hub',
                   '--ip', (args.hub,args.ue)[i], '--listen', f'127.0.0.1:{PORTS[i]}',
                   '--forward', f'127.0.0.1:{PORTS[i]+1}', '--node-address', str(ADDRESSES[i]),
                   '--rx-format','tagged','--frame-profile','auto','--nn-mode','off',
                   '--tx-gain',str(args.reference_gain),'--band','255','--freq','906000000',
                   '--tx-mask',str(MASKS[i][0]),'--rx-mask',str(MASKS[i][1]),
                   '--plane','off','--decoder','off']
            if i == 0:
                cmd += ['--slots','3','--guard','1','--mod',str(mod),'--eblk','20','--iters','6','--repeat','1']
            commands.append(cmd)
            log = stack.enter_context((log_dir/f'node{i}.log').open('a'))
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
            self.procs.append(proc); stack.callback(stop, proc)
            time.sleep(.9)
        self.profile = FrameProfile(mod,20,6,1,255,0,1,3)
        for i,link in enumerate(self.links):
            link.wait_peer(self.profile,timeout=25)
            owner=link.ownership()
            if (owner.tx,owner.rx)!=MASKS[i]:
                raise RuntimeError(f'mask mismatch {owner}')
        atomic_json(log_dir/'commands.json',commands)

    def gain(self, sender, value):
        self.gains[sender].value = str(value)
        if float(self.gains[sender].value.split()[0]) != value:
            raise RuntimeError('TX gain readback mismatch')

    def reference(self):
        for i in range(2):
            self.gain(i,self.args.reference_gain)

    @staticmethod
    def drain(sock):
        while True:
            try:
                yield sock.recv(2048)
            except BlockingIOError:
                return

    def phase(self, sender, gain, enabled, seed, seconds, scout=False):
        receiver = 1-sender
        # Commit enable changes with both radios referenced, then establish
        # target gain. Every recorded arm follows the same preconditioning.
        self.reference()
        if not scout:
            time.sleep(.25)
            for link in self.links:
                link.set_neural(history=False,decoder=enabled,timeout=10)
            for link in self.links:
                state=link.status()
                if state['neural_pending'] or state['matching_decoder'] != enabled or state['history_active'] != enabled:
                    raise RuntimeError(f'neural mode failed to apply: {state}')
        self.gain(sender,gain)
        time.sleep(.65 if scout else self.args.settle)
        for sock in self.sinks:
            list(self.drain(sock))
        before=[snapshot(c) for c in self.clients]
        count=round(seconds*100)
        rng=[random.Random(seed + i*100_000_000) for i in range(2)]
        expected=[set(),set()];seen=[set(),set()]
        samples=[]
        start=time.monotonic();wall=time.time()

        def collect():
            for i,sock in enumerate(self.sinks):
                prefix=b'KUA1'+bytes([ADDRESSES[1-i],0])
                for msg in self.drain(sock):
                    if msg[:6]==prefix and msg[6:] in expected[1-i]:
                        seen[i].add(msg[6:])

        for j in range(count):
            for i in range(2):
                packet=rng[i].randbytes(256);expected[i].add(packet)
                self.src.sendto(packet,('127.0.0.1',PORTS[i]))
            if j%10==5:
                v=self.clients[receiver].reg_get_many(SAMPLE)
                samples.append(dict(elapsed_s=time.monotonic()-start,
                                    counters=dict(zip(RX,v[:3])),rx_noise=v[3],
                                    rx_sig=v[4],rx_noise_check=v[5],
                                    link_status=v[6],bnn_status=v[7]))
            time.sleep(max(0,start+(j+1)*.01-time.monotonic()))
            collect()
        after=[snapshot(c) for c in self.clients]
        elapsed=time.monotonic()-start
        timely=len(seen[receiver])
        deadline=time.monotonic()+(.2 if scout else .6)
        while time.monotonic()<deadline:
            collect()
            if all(len(s)==count for s in seen):
                break
            time.sleep(.01)
        if any(p.poll() is not None for p in self.procs):
            raise RuntimeError('a bridge exited')

        # Integrate RX-only counter intervals. The opposite TX can lose its
        # reference and restart its own counter without invalidating RX counts.
        totals=dict.fromkeys(RX,0);previous=before[receiver];prev_t=0.;coverage=0.;resets=0
        for sample in samples+[dict(elapsed_s=elapsed,counters={k:after[receiver][k] for k in RX})]:
            dt=sample['elapsed_s']-prev_t
            diff={k:sample['counters'][k]-previous[k] for k in RX}
            valid=dt>0 and all(v>=0 for v in diff.values()) and sum(diff.values())<=30000*dt+128
            if valid:
                coverage+=dt
                for k in RX:totals[k]+=diff[k]
            else:
                resets+=1
            if 'rx_noise' in sample:
                noise=sample['rx_noise'];ratio=2*sample['rx_sig']/noise-1 if noise else 0
                sample['snr_db']=10*math.log10(ratio) if valid and sum(diff.values()) and ratio>0 and noise==sample['rx_noise_check'] else None
            previous=sample['counters'];prev_t=sample['elapsed_s']
        observed=sum(totals.values())
        usable=[s for s in samples if s['snr_db'] is not None]
        overrun=after[receiver]['RX_OVERRUNS']-before[receiver]['RX_OVERRUNS']
        underrun=after[sender]['TX_UNDERRUNS']-before[sender]['TX_UNDERRUNS']
        overflow=bool(after[receiver]['BNN_STATUS']&2 or any(s['bnn_status']&2 for s in samples))
        if overrun or underrun or overflow:
            print(f'WARNING measured overflow/underrun {overrun}/{underrun}/{overflow}',flush=True)
        status=after[receiver]['LINK_CTRL_STATUS']
        return dict(modulation=MODS[self.mod],direction=DIRECTIONS[sender],tx_gain_db=gain,
                    mode='on' if enabled else 'off',seed=seed,start_unix=wall,duration_s=elapsed,
                    observed_blocks=observed,bad_blocks=totals['RX_BAD'],
                    bler=totals['RX_BAD']/observed if observed else None,
                    udp_offered=count,udp_received=len(seen[receiver]),udp_timely=timely,
                    mean_snr_db=mean(s['snr_db'] for s in usable) if usable else None,
                    mean_rx_sig=mean(s['rx_sig'] for s in usable) if usable else None,
                    mean_rx_noise=mean(s['rx_noise'] for s in usable) if usable else None,
                    snr_samples=len(usable),counter_resets=resets,counter_coverage_s=coverage,
                    rx_overruns=overrun,tx_underruns=underrun,engine_overflow=int(overflow),reference_ok=int(bool(after[1]['TDD_STAT']>>31)),
                    neural_active=int(bool(status&4096)),history_active=int(bool(status&2048)),
                    before=before,after=after,samples=samples)


def scout(args):
    grid_file=args.out/'gain_grid.json'
    if grid_file.exists():
        grid=json.loads(grid_file.read_text())
    else:
        grid={}
    for mod in range(3):
        if str(mod) in grid:
            continue
        log_dir=args.out/f'scout_mod{mod}';log_dir.mkdir(exist_ok=True)
        with ExitStack() as stack:
            link=BenchLink(args,mod,log_dir,stack)
            grids=[]
            for sender in range(2):
                points=[]
                seed=args.seed+1000*mod+100*sender
                weak_streak=0
                for gain in range(-18,-67,-2):
                    r=link.phase(sender,float(gain),False,seed+len(points),.65,scout=True)
                    points.append(r)
                    print('scout',MODS[mod],DIRECTIONS[sender],gain,r['bler'],r['udp_received'],flush=True)
                    ratio=r['udp_received']/r['udp_offered']
                    weak_streak=weak_streak+1 if ratio<.08 else 0
                    if weak_streak>=3:
                        break
                provisional=calibrate_grid(points,args.levels)
                # Revisit half-dB settings around the transition in the
                # coarse grid. Random order reduces sequence bias.
                fine=[q/2 for q in range(round((provisional[0]-1)*2),round((provisional[-1]+1)*2)+1)
                      if -65<=q/2<=-12]
                random.Random(seed).shuffle(fine)
                for gain in fine:
                    points.append(link.phase(sender,gain,False,seed+len(points),.65,scout=True))
                chosen=calibrate_grid(points,args.levels)
                grids.append(chosen)
                atomic_json(log_dir/f'direction{sender}.json',dict(points=points,chosen=chosen))
                print('selected',MODS[mod],DIRECTIONS[sender],chosen,flush=True)
            grid[str(mod)]=grids
            atomic_json(grid_file,grid)
    return grid


def load_pairs(path):
    out={}
    if path.exists():
        # A host interruption can leave only the final journal line partial.
        # Recover the fully fsynced pairs, then regenerate the phase CSV.
        data=path.read_bytes()
        if data and not data.endswith(b'\n'):
            end=data.rfind(b'\n')+1
            path.with_suffix('.partial').write_bytes(data[end:])
            with path.open('r+b') as f:f.truncate(end)
            data=data[:end]
        for line in data.splitlines():
            pair=json.loads(line)
            key=tuple(pair['key'])
            if key in out or len(pair['rows'])!=2 or {r['mode'] for r in pair['rows']}!={'off','on'}:
                raise RuntimeError('inconsistent pair journal')
            if pair['rows'][0]['seed']!=pair['rows'][1]['seed']:
                raise RuntimeError('unmatched pair seed')
            out[key]=pair
    return out


def write_csv(path,pairs):
    temp=path.with_suffix('.tmp')
    with temp.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=FIELDS,extrasaction='ignore',lineterminator='\n')
        w.writeheader()
        for p in pairs.values():
            w.writerows(p['rows'])
    temp.replace(path)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--hub',required=True);p.add_argument('--ue',required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--runs',type=int,default=31);p.add_argument('--levels',type=int,default=12)
    p.add_argument('--seconds',type=float,default=2.0);p.add_argument('--settle',type=float,default=1.0)
    p.add_argument('--reference-gain',type=float,default=-12.)
    p.add_argument('--seed',type=int,default=902_006_000)
    a=p.parse_args()
    if a.hub==a.ue or a.runs<1 or a.levels<2 or a.seconds<1:
        p.error('distinct radios and positive run/grid settings required')
    a.out.mkdir(exist_ok=True,parents=True)
    settings=dict(runs=a.runs,levels=a.levels,seconds=a.seconds,settle=a.settle,seed=a.seed,
                  reference_gain=a.reference_gain,hub=a.hub,ue=a.ue,version='0x0009ffff',frequency_hz=906000000,
                  mode_definition={'off':'raw equalizer + conventional max-log','on':'history+spatial smoothing + compact runtime BNN'},
                  model_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                                for p in sorted((ROOT/'nn/models/compact_history').glob('*.rbd'))})
    plan=a.out/'plan.json'
    if plan.exists() and json.loads(plan.read_text())!=settings:
        raise RuntimeError('resume plan differs')
    atomic_json(plan,settings)
    grid=scout(a)
    journal=a.out/'pairs.jsonl';pairs=load_pairs(journal)
    write_csv(a.out/'phases.csv',pairs)
    total=a.runs*len(MODS)*2*a.levels
    print(f'campaign {len(pairs)}/{total} completed pairs',flush=True)
    with journal.open('a') as jf,(a.out/'phases.csv').open('a',newline='') as cf:
        writer=csv.DictWriter(cf,fieldnames=FIELDS,extrasaction='ignore',lineterminator='\n')
        for run in range(1,a.runs+1):
            for offset in range(3):
                mod=(run-1+offset)%3
                todo=[(run,mod,sender,g) for sender in range(2) for g in range(a.levels)
                      if (run,mod,sender,g) not in pairs]
                if not todo:
                    continue
                folder=a.out/f'run{run:02d}_mod{mod}';folder.mkdir(exist_ok=True)
                order=list(range(a.levels));random.Random(a.seed+100*run+mod).shuffle(order)
                # Interleave direction and gain in the common randomized order.
                with ExitStack() as stack:
                    link=BenchLink(a,mod,folder,stack)
                    for gi in order:
                        for sender in ((0,1) if (run+mod+gi)%2==0 else (1,0)):
                            key=(run,mod,sender,gi)
                            if key in pairs:
                                continue
                            seed=a.seed+run*10000+mod*1000+sender*100+gi
                            gain=grid[str(mod)][sender][gi]
                            rows=[]
                            for mode in ((False,True) if (run+mod+sender+gi)%2==0 else (True,False)):
                                row=link.phase(sender,gain,mode,seed,a.seconds)
                                row.update(run=run,gain_index=gi)
                                rows.append(row)
                            record=dict(key=list(key),rows=rows)
                            jf.write(json.dumps(record,separators=(',',':'))+'\n');jf.flush();os.fsync(jf.fileno())
                            writer.writerows(rows);cf.flush()
                            pairs[key]=record
                            print(f'{len(pairs)}/{total} r{run} {MODS[mod]} {DIRECTIONS[sender]} {gain:+.2f}dB '+
                                  ' '.join(f"{r['mode']}:{r['bad_blocks']}/{r['observed_blocks']} UDP {r['udp_received']}" for r in rows),flush=True)
    assert len(pairs)==total
    atomic_json(a.out/'COMPLETE.json',dict(pairs=total,phases=2*total,finished_unix=time.time(),
                                          journal_sha256=hashlib.sha256(journal.read_bytes()).hexdigest()))
    print('COMPLETE',flush=True)


if __name__=='__main__':
    main()
