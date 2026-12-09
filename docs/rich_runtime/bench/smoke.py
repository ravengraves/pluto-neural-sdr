"""Short bidirectional bench test of the resident compact demapper."""
from contextlib import ExitStack
import argparse
import json
from pathlib import Path
import random
import socket
import subprocess
import sys
import time

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--release',type=Path,required=True)
p.add_argument('--out',type=Path,required=True)
p.add_argument('--hub',required=True);p.add_argument('--ue',required=True)
args=p.parse_args();args.out.mkdir(parents=True,exist_ok=True)
sys.path[:0]=[str(args.release/'host'),str(args.release/'host/udp')]
from benchmark_neural_llr import snapshot,stop
from link_control import LinkControl,FrameProfile

def drain(sock):
    while True:
        try:yield sock.recv(2048)
        except BlockingIOError:return

records=[]
ips=[args.hub,args.ue];ports=[5100,6100];addrs=[17,43];masks=[(1,6),(6,1)]
for mod in range(3):
    with ExitStack() as stack:
        links=[stack.enter_context(LinkControl(ip)) for ip in ips]
        for link in links:
            assert link.rich_demod
            assert link.client.reg_get('MODE')==0
            assert link.client.reg_get('BNN_STATUS')&0xf000==0xf000
            link.client.reg_set('BNN_CTRL',0xf00)
        sinks=[]
        for port in ports:
            sink=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
            sink.bind(('127.0.0.1',port+1));sink.setblocking(False);sinks.append(sink)
        source=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
        procs=[]
        for i in [1,0]:
            command=[str(args.release/'host/udp/build/kbnn_udp'),'--role',['hub','rover'][i],'--ip',ips[i],
                '--listen',f'127.0.0.1:{ports[i]}','--forward',f'127.0.0.1:{ports[i]+1}',
                '--node-address',str(addrs[i]),'--rx-format','tagged','--frame-profile','auto',
                '--nn-mode','off','--tx-gain','-12','--band','255','--freq','906000000',
                '--tx-mask',str(masks[i][0]),'--rx-mask',str(masks[i][1]),'--plane','off','--decoder','off']
            if i==0:command+=['--slots','3','--guard','1','--mod',str(mod),'--eblk','20','--iters','6','--repeat','1']
            log=stack.enter_context((args.out/f'mod{mod}_node{i}.log').open('w'))
            proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT);procs.append(proc);stack.callback(stop,proc)
            time.sleep(.9)
        profile=FrameProfile(mod,20,6,1,255,0,1,3)
        for link in links:link.wait_peer(profile,timeout=20)
        for name,history,decoder in [('off',False,False),('history',True,False),('compact',False,True)]:
            for link in links:link.set_neural(history=history,decoder=decoder,timeout=8)
            time.sleep(.5)
            statuses=[link.status() for link in links]
            assert all(s['history_active']==(history or decoder) and s['matching_decoder']==decoder for s in statuses),statuses
            before=[snapshot(link.client) for link in links]
            for sink in sinks:list(drain(sink))
            rng=[random.Random(800000+100*mod+i) for i in range(2)]
            expected=[set(),set()];seen=[set(),set()]
            start=time.monotonic()
            def collect():
                for i,sink in enumerate(sinks):
                    for packet in drain(sink):
                        if packet[:6]==b'KUA1'+bytes([addrs[1-i],0]) and packet[6:] in expected[1-i]:
                            seen[i].add(packet[6:])
            for j in range(200):
                for i in range(2):
                    data=rng[i].randbytes(256);expected[i].add(data);source.sendto(data,('127.0.0.1',ports[i]))
                time.sleep(max(0,start+(j+1)*.01-time.monotonic()));collect()
            after=[snapshot(link.client) for link in links]
            deadline=time.monotonic()+.6
            while time.monotonic()<deadline:
                collect()
                if all(len(s)==200 for s in seen):break
                time.sleep(.01)
            if any(proc.poll() is not None for proc in procs):raise RuntimeError('bridge exit')
            for i in range(2):
                d={k:after[i][k]-before[i][k] for k in ['RX_OK','RX_IDLE','RX_BAD','RX_OVERRUNS','TX_UNDERRUNS']}
                assert all(v>=0 for v in d.values()),d
                assert (after[i]['BNN_STATUS']&2)==0 and d['RX_OVERRUNS']==d['TX_UNDERRUNS']==0,(after[i],d)
                n=d['RX_OK']+d['RX_IDLE']+d['RX_BAD']
                row=dict(modulation=mod,receiver=i,source=1-i,mode=name,sent=200,received=len(seen[i]),observed=n,bad=d['RX_BAD'],bler=d['RX_BAD']/n if n else None,delta=d,before=before[i],after=after[i],status=statuses[i])
                records.append(row)
                print(mod,name,'rx',i,'UDP',len(seen[i]),'of 200','blocks',n,'bad',d['RX_BAD'],flush=True)
            (args.out/'results.json').write_text(json.dumps(records,indent=2)+'\n')
            if name=='compact' and any(len(s)<180 for s in seen):raise RuntimeError('compact strong-link delivery failed')
