"""Audit phase metadata, timing, paired seeds and two-radio frame ownership."""
import hashlib,json,sys
from duplex_counters import read_trial
from pathlib import Path
from collections import Counter, defaultdict
p=Path(sys.argv[1]);counts=Counter();all_seeds={};shas=[];stats=defaultdict(Counter);span=[]
for f in sorted(p.glob('run*_m*/trial.json')):
 d=read_trial(f);assert d['complete'] and len(d['phases'])==72
 assert d['tx_masks']==[1,6] and d['rx_masks']==[6,1] and d['slots']==3
 assert d['hardware'][0]['version']==d['hardware'][1]['version']
 if d['activation']=='hardclip':
  assert all(h['version']==0x8ffff and h['activation']==0x48430421 and h['link_status']&(1<<14) for h in d['hardware'])
 else:assert all(h['version']==0x7ffff for h in d['hardware'])
 assert all(h['multicast']>>16==0x4d43 for h in d['hardware'])
 counts[d['run'],d['mod']]+=1;arm=defaultdict(list)
 for r in d['phases']:
  src=r['source'];key=(d['run'],d['mod'],src,r['gain_index'])
  assert r['receiver']==1-src and d['gains'][src][r['gain_index']]==r['gain_db']
  assert r['sent']==200 and 0<=r['timely']<=r['delivered']<=r['sent']
  assert r['n']==sum(r['delta'][k] for k in ['RX_OK','RX_BAD','RX_IDLE']) and 0<=r['bad']<=r['n']<60000
  assert len(r['samples'])==20 and 1.90<=r['duration']<=2.4
  assert (r['before']['BNN_CTRL']&5)==(r['after']['BNN_CTRL']&5)==r['bits']
  assert r['after']['TDD_TXMASK']==d['tx_masks'][r['receiver']] and r['after']['TDD_RXMASK']==d['rx_masks'][r['receiver']]
  assert all_seeds.setdefault(r['seed'],key)==key
  s=stats[('NR to UE','UE to NR')[src]]
  s.update(windows=1,observed=r['n'],bad=r['bad'],zero_observed=int(not r['n']),reference_lost=int(not r['reference']),
    no_snr=int(r['mean_snr_db'] is None),counter_resets=r['counter_resets'],tx_counter_resets=r['tx_counter_resets'],rx_overruns=r['delta']['RX_OVERRUNS'],tx_underruns=r['delta']['TX_UNDERRUNS'],
    udp_offered=r['sent'],udp_received=r['delivered'])
  span.extend([r['start_unix'],r['start_unix']+r['duration']])
  arm[src,r['gain_index']].append((r['seed'],r['bits']))
 for rows in arm.values():assert len(rows)==4 and len({v[0] for v in rows})==1 and {v[1] for v in rows}=={0,1,4,5}
 for file in [f,*sorted(f.parent.glob('node*.log'))]:
  shas.append(f'{hashlib.sha256(file.read_bytes()).hexdigest()}  {file.relative_to(p)}')
assert set(counts)=={(run,m) for run in range(1,6) for m in range(3)} and all(v==1 for v in counts.values())
report=dict(complete_trials=len(counts),start_unix=min(span),end_unix=max(span),unique_payload_seeds=len(all_seeds),directions=stats)
(p/'verification.json').write_text(json.dumps(report,indent=2)+'\n')
(p/'SHA256SUMS').write_text('\n'.join(shas)+'\n')
print(json.dumps(report))
