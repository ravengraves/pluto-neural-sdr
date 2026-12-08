"""Collect a bidirectional 1:1 TDMA waterfall on addressed multicast firmware."""
import argparse
from contextlib import ExitStack
import hashlib
import json
import math
from pathlib import Path
import random
import socket
from statistics import mean
import subprocess
import sys
import time

import iio

def save(path,data):
    tmp=path.with_suffix('.new');tmp.write_text(json.dumps(data,indent=1)+'\n');tmp.replace(path)

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def drain(sock):
    packets=[]
    while True:
        try:packets.append(sock.recv(2048))
        except BlockingIOError:return packets

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--release',type=Path,required=True);p.add_argument('--models',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--grid',type=Path,required=True)
    p.add_argument('--hub',required=True);p.add_argument('--ue',required=True)
    p.add_argument('--activation',choices=['tanh','hardclip'],required=True)
    p.add_argument('--scout',action='store_true');p.add_argument('--runs',type=int,nargs='+',default=[1,2,3,4,5])
    p.add_argument('--seed',type=int,default=455310000)
    args=p.parse_args()
    if args.hub==args.ue:p.error('distinct radios required')
    args.out.mkdir(exist_ok=True,parents=True)
    sys.path[:0]=[str(args.release/'host/udp'),str(args.release/'host')]
    from benchmark_neural_llr import snapshot,stop,enable_schedule
    from link_control import LinkControl,FrameProfile
    from pluto_modem_test import setup_bnn
    from pluto_regs import Pluto
    from load_neural_llr import load
    ips=[args.hub,args.ue];ports=[5100,6100];addrs=[17,43];masks=[(1,6),(6,1)]
    model_hash={p:digest(args.models/p) for p in ('joint_plane.kbd','mod0.json','mod1.json','mod2.json')}
    hw_major=8 if args.activation=='hardclip' else 7
    grid=json.loads(args.grid.read_text()) if args.grid.is_file() else {}
    groups=[(0,m) for m in range(3)] if args.scout else [(r,(m+r-1)%3) for r in args.runs for m in range(3)]
    for run,mod in groups:
        key=str(mod)
        folder=args.out/(('scout' if args.scout else f'run{run}')+f'_m{mod}')
        folder.mkdir(exist_ok=True);output=folder/'trial.json'
        if output.exists() and json.loads(output.read_text()).get('complete'):continue
        rec=dict(run=run,mod=mod,activation=args.activation,radio_ips=ips,addresses=addrs,slots=3,
                 tx_masks=[1,6],rx_masks=[6,1],model_sha=model_hash,phases=[],commands=[],complete=False)
        with ExitStack() as stack:
            links=[stack.enter_context(LinkControl(ip)) for ip in ips];ctls=[l.client for l in links]
            sinks=[]
            for port in ports:
                s=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
                s.bind(('127.0.0.1',port+1));s.setblocking(False);sinks.append(s)
            src=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
            ctx=[iio.Context('ip:'+ip) for ip in ips]
            gain=[c.find_device('ad9361-phy').find_channel('voltage0',True).attrs['hardwaregain'] for c in ctx]
            for i,c in enumerate(ctls):
                version,mode,mc,act=c.reg_get_many(['VERSION','MODE',60,61])
                if mode or version>>16!=hw_major or mc>>16!=0x4d43 or (hw_major==8 and act!=0x48430421):
                    raise RuntimeError(f'wrong image or busy radio {ips[i]}: {version:#x}/{mode}/{mc:#x}/{act:#x}')
                telemetry=c.reg_get('LINK_CTRL_STATUS')
                if hw_major==8 and not telemetry&(1<<14):raise RuntimeError('session counter firmware required')
                rec.setdefault('hardware',[]).append(dict(version=version,multicast=mc,activation=act,link_status=telemetry))
                if not args.scout:
                    setup_bnn(Pluto(ips[i],ctl='udp'),str(args.models/'joint_plane.kbd'))
                    load(c,json.loads((args.models/f'mod{mod}.json').read_text()))
                stack.callback(c.reg_set,'BNN_CTRL',0xf00)
            procs=[]
            for i in [1,0]:
                cmd=[str(args.release/'host/udp/build/kbnn_udp'),'--role',['hub','rover'][i],'--ip',ips[i],
                     '--listen',f'127.0.0.1:{ports[i]}','--forward',f'127.0.0.1:{ports[i]+1}',
                     '--node-address',str(addrs[i]),'--rx-format','tagged','--frame-profile','auto',
                     '--nn-mode','off','--tx-gain','-12','--band','255','--freq','906000000',
                     '--tx-mask',str(masks[i][0]),'--rx-mask',str(masks[i][1]),'--plane','off','--decoder','off']
                if i==0:cmd+=['--slots','3','--guard','1','--mod',str(mod),'--eblk','20','--iters','6','--repeat','1']
                rec['commands'].append(cmd)
                log=stack.enter_context((folder/f'node{i}.log').open('a'))
                proc=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT);procs.append(proc);stack.callback(stop,proc)
                time.sleep(.9)
            profile=FrameProfile(mod,20,6,1,255,0,1,3)
            for i,l in enumerate(links):
                l.wait_peer(profile,timeout=25)
                if tuple(ctls[i].reg_get_many(['ACTIVE_TX_MASK','ACTIVE_RX_MASK']))!=masks[i]:raise RuntimeError('slot allocation')
            def setg(i,g):
                gain[i].value=str(g)
                if float(gain[i].value.split()[0])!=g:raise RuntimeError('TX gain readback')
            def phase(gs,bits,seed,seconds):
                for i,c in enumerate(ctls):
                    ctrl=c.reg_get('BNN_CTRL');c.reg_set('BNN_CTRL',(ctrl&~5)|bits)
                time.sleep(.4 if not args.scout else .12)
                before=[snapshot(c) for c in ctls]
                def enables_applied():
                    for c in ctls:
                        ctrl,status=c.reg_get_many(['BNN_CTRL','LINK_CTRL_STATUS'])
                        if (ctrl&5)!=bits or (((status>>8)&1)|(((status>>9)&1)<<2))!=bits:
                            return False
                    return True
                recovered=False
                if not enables_applied():
                    # A receiver without an active peer profile may need a strong frame
                    # to commit its requested mode. Never measure during this reacquisition.
                    for i in range(2):setg(i,-12)
                    deadline=time.monotonic()+5
                    while not enables_applied():
                        if time.monotonic()>=deadline:
                            raise RuntimeError(f'neural request {bits} failed at strong reference: {[c.reg_get_many(["BNN_CTRL","LINK_CTRL_STATUS","BOOT_STATUS"]) for c in ctls]}')
                        time.sleep(.04)
                    for i in range(2):setg(i,gs[i])
                    time.sleep(1.8);recovered=True
                before=[snapshot(c) for c in ctls]
                for s in sinks:drain(s)
                rng=[random.Random(seed+100_000_000*i) for i in range(2)]
                expected=[set(),set()];seen=[set(),set()];samples=[[],[]]
                fields=('RX_OK','RX_IDLE','RX_BAD','RX_OVERRUNS','TX_UNDERRUNS','RX_FRAMES','TX_BLOCKS_SENT')
                previous=[v.copy() for v in before]
                totals=[dict.fromkeys(fields,0) for _ in ips]
                covered=[0.,0.]; epochs=[0,0]; stamp=[time.monotonic() for _ in ips]
                def count(i,v):
                    now=time.monotonic();dt=now-stamp[i]
                    delta={k:v[k]-previous[i][k] for k in fields}
                    # Profile reacquisition resets counters mid-window. Reject that sample interval
                    # rather than interpreting a backwards change as a 32-bit rollover.
                    valid=all(0<=delta[k]<=max(256,30000*dt+128) for k in fields)
                    if valid:
                        covered[i]+=dt
                        for k in fields:totals[i][k]+=delta[k]
                    else:epochs[i]+=1
                    previous[i]=v;stamp[i]=now
                    return valid and sum(delta[k] for k in ('RX_OK','RX_IDLE','RX_BAD'))>0
                start=time.monotonic();wall=time.time()
                for j in range(round(seconds*100)):
                    for i in range(2):
                        data=rng[i].randbytes(256);expected[i].add(data);src.sendto(data,('127.0.0.1',ports[i]))
                    if j%10==5:
                        for i,c in enumerate(ctls):
                            raw=c.reg_get_many([*fields,'LINK_CTRL_STATUS','RX_NOISE','RX_SIG','RX_NOISE'])
                            v=dict(zip(fields,raw));fresh=count(i,v)
                            noise,signal,check=raw[-3:];ratio=2*signal/noise-1 if noise else 0
                            snr=10*math.log10(ratio) if fresh and noise==check and ratio>0 else None
                            samples[i].append(dict(elapsed_s=time.monotonic()-start,rx_noise=noise,rx_sig=signal,
                                                   rx_noise_check=check,snr_db=snr,counters=v,link_status=raw[len(fields)]))
                    time.sleep(max(0,start+(j+1)*.01-time.monotonic()))
                    for i,s in enumerate(sinks):
                        for pkt in drain(s):
                            if len(pkt)>=6 and pkt[:6]==b'KUA1'+bytes([addrs[1-i],0]) and pkt[6:] in expected[1-i]:
                                seen[i].add(pkt[6:])
                after=[snapshot(c) for c in ctls]
                for i,v in enumerate(after):count(i,v)
                elapsed=time.monotonic()-start
                timely=[len(v) for v in seen]
                # Let the final tagged packets clear the bridges at the same gain/mode.
                # The PHY counter and SNR window already ended at the snapshots above.
                if not args.scout:
                    deadline=time.monotonic()+.60
                    while time.monotonic()<deadline:
                        for i,sock in enumerate(sinks):
                            for pkt in drain(sock):
                                if pkt[:6]==b'KUA1'+bytes([addrs[1-i],0]) and pkt[6:] in expected[1-i]:
                                    seen[i].add(pkt[6:])
                        if all(len(v)==round(seconds*100) for v in seen):break
                        time.sleep(.015)
                if any(c.poll() is not None for c in procs):raise RuntimeError('bridge exited')
                result=[]
                for i in range(2):
                    delta=totals[i]
                    n=delta['RX_OK']+delta['RX_BAD']+delta['RX_IDLE']
                    snr=[s['snr_db'] for s in samples[i] if s['snr_db'] is not None]
                    result.append(dict(receiver=i,source=1-i,gain_db=gs[1-i],seed=seed+100_000_000*(1-i),bits=bits,
                                       start_unix=wall,duration=elapsed,n=n,bad=delta['RX_BAD'],bler=delta['RX_BAD']/n if n else None,
                                       mean_snr_db=mean(snr) if snr else None,samples=samples[i],delta=delta,
                                       reference=bool(after[1]['TDD_STAT']>>31),sent=len(expected[1-i]),timely=timely[i],delivered=len(seen[i]),
                                       strong_reacquisition=recovered,counter_resets=epochs[i],counter_coverage_s=covered[i],before=before[i],after=after[i]))
                return result
            if args.scout:
                all_points=[];chosen=[]
                for tx in range(2):
                    setg(1-tx,-12)
                    points=[]
                    def scout_at(g):
                        gs=[-12.,-12.];gs[tx]=g;setg(tx,g);time.sleep(.65)
                        r=phase(gs,0,args.seed+1000*mod+20*tx,.65)[1-tx]
                        points.append(r);return r
                    # Use unambiguous packet identity to locate link dropout. CRC BLER
                    # only counts blocks that reach the decoder when headers are required.
                    weak_streak=0
                    for g in range(-14,-65,-2):
                        v=scout_at(float(g))
                        weak_streak=weak_streak+1 if v['delivered']/v['sent']<.08 else 0
                        if weak_streak>=3:break
                    clean=[v for v in points if v['delivered']/v['sent']>=.85]
                    if not clean: raise RuntimeError(f'no usable link for TX {tx}')
                    strong=min(v['gain_db'] for v in clean)
                    weak=max((v['gain_db'] for v in points if v['gain_db']<strong and v['delivered']/v['sent']<.15),default=min(v['gain_db'] for v in points))
                    setg(tx,-12);time.sleep(.8)
                    fine=[scout_at(q/2) for q in range(round((strong+2)*2),round((weak-1)*2)-1,-1)]
                    start_gain=min((v['gain_db'] for v in fine if v['delivered']/v['sent']>.90),default=strong)
                    stop_gain=max((v['gain_db'] for v in fine if v['gain_db']<start_gain and v['delivered']/v['sent']<.15),default=weak)
                    step=max(.5,math.ceil((start_gain-stop_gain+1)/8*4)/4)
                    center=round((start_gain+stop_gain)*2)/4
                    gains=[center+(q-4)*step for q in range(9)]
                    chosen.append(gains);all_points+=points;setg(tx,-12);time.sleep(.6)
                rec.update(scout=all_points,gains=chosen);grid[key]=chosen;save(args.grid,grid)
            else:
                gains=grid[key]
                rec['gains']=gains
                if output.is_file():
                    prior=json.loads(output.read_text())
                    for k in ('activation','run','mod','addresses','model_sha','gains'):
                        if prior[k]!=rec[k]:raise RuntimeError(f'resume setting changed: {k}')
                    rec['phases']=prior['phases']
                completed={gi for gi in range(9) if sum(x['gain_index']==gi for x in rec['phases'])==8}
                order=list(range(9));random.Random(args.seed+100*run+mod).shuffle(order)
                for gi in order:
                    if gi in completed:continue
                    gs=[x[gi] for x in gains]
                    for i in range(2):setg(i,gs[i])
                    time.sleep(1.8)
                    for bits in enable_schedule(gi+run,1,True,False,True):
                        seed=args.seed+10000*run+1000*mod+10*gi
                        rows=phase(gs,bits,seed,2)
                        for r in rows:r.update(gain_index=gi)
                        rec['phases']+=rows
                    save(output,rec)
            rec['complete']=True;save(output,rec)
            print(folder.name,'complete',flush=True)

if __name__=='__main__':main()
