"""Append 1:1 campaign aggregates with distinct firmware/activation and direction tags."""
import csv
import json
import sys
from collections import defaultdict
from duplex_counters import read_trial
from pathlib import Path
from statistics import mean,stdev
MODE_KEYS={0:'both_off',1:'plane_only',4:'decoder_only',5:'both_on'}
def fmt(x):return f'{x:.6f}' if x is not None else ''
def summarize(root):
    groups=defaultdict(list)
    for p in sorted(root.glob('run*_m*/trial.json')):
        d=read_trial(p)
        assert d['complete'] and len(d['phases'])==72
        for r in d['phases']:
            tx='downlink' if r['source']==0 else 'uplink'
            group=(d['activation'],tx,d['mod'],r['gain_index'],r['gain_db'],r['bits'])
            groups[group].append((d['run'],r))
    out=[]
    for (act,tx,m,index,gain,bits),items in sorted(groups.items()):
        items.sort(key=lambda x:x[0]);assert [run for run,_ in items]==[1,2,3,4,5]
        rows=[r for _,r in items]; rate=[100*r['bler'] for r in rows if r['n']]
        bad=sum(r['bad'] for r in rows);n=sum(r['n'] for r in rows); sent=sum(r['sent'] for r in rows);got=sum(r['delivered'] for r in rows)
        db=[r['mean_snr_db'] for r in rows if r['mean_snr_db'] is not None]
        samples=[s for r in rows for s in r['samples'] if s['snr_db'] is not None]
        out.append(dict(modulation=('QPSK','16-QAM','64-QAM')[m],relative_tx_power=f'grid{index+1}',tx_gain_db=gain,
            receiver_mode=MODE_KEYS[bits],runs=len(rate),mean_bler_pct=fmt(mean(rate) if rate else None),sd_bler_pct_points=fmt(stdev(rate) if len(rate)>1 else None),
            total_bad_blocks=bad,total_observed_blocks=n,pooled_bler_pct=fmt(100*bad/n if n else None),total_udp_sent=sent,total_verified_udp_received=got,
            udp_delivery_pct=fmt(100*got/sent),mean_verified_goodput_kbps=fmt(mean(r['timely']*256*8/r['duration']/1000 for r in rows)),
            total_rx_overruns=sum(r['delta']['RX_OVERRUNS'] for r in rows),campaign=f'multicast_1to1_{act}_{tx}',mean_snr_db=fmt(mean(db) if db else None),
            sd_snr_db=fmt(stdev(db) if len(db)>1 else None),mean_rx_sig=fmt(mean(s['rx_sig'] for s in samples) if samples else None),
            mean_rx_noise=fmt(mean(s['rx_noise'] for s in samples) if samples else None),snr_phases=len(db),snr_valid_samples=len(samples),
            **{f'run{run}_bler_pct':fmt(100*r['bler'] if r['n'] else None) for run,r in items}))
    assert len(out)==216
    return out
if __name__=='__main__':
    ledger=Path(sys.argv[1]);rows=[]
    for arg in sys.argv[2:]:rows.extend(summarize(Path(arg)))
    tags={r['campaign'] for r in rows}
    with ledger.open() as f:
        rd=csv.DictReader(f);fields=rd.fieldnames;old=[r for r in rd if r['campaign'] not in tags]
    temp=ledger.with_suffix('.new')
    with temp.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields,lineterminator='\n');w.writeheader();w.writerows(old+rows)
    temp.replace(ledger)
