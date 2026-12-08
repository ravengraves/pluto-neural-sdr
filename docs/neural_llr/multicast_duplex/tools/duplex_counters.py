"""Integrate RX decoder counters independently of the reverse-direction TX counter."""
import json
import math
from statistics import mean

RX=('RX_OK','RX_IDLE','RX_BAD')

def read_trial(path):
    trial=json.loads(path.read_text())
    for row in trial['phases']:
        before=row['before'];elapsed=0.; coverage=0.;resets=0;tx_resets=0
        totals=dict.fromkeys(RX,0)
        snr=[]
        # The last snapshot closes the counter window; only midwindow samples carry pilots.
        records=[(s['elapsed_s'],s['counters'],s) for s in row['samples']]
        records.append((row['duration'],row['after'],None))
        for now,after,sample in records:
            dt=now-elapsed
            assert 0<dt<.35
            diffs={k:after[k]-before[k] for k in RX}
            valid=all(v>=0 for v in diffs.values()) and sum(diffs.values())<=30000*dt+128
            if valid:
                coverage+=dt
                for k,v in diffs.items():totals[k]+=v
            else:resets+=1
            if after['TX_BLOCKS_SENT']<before['TX_BLOCKS_SENT']:tx_resets+=1
            if sample is not None:
                noise=sample['rx_noise']
                ratio=2*sample['rx_sig']/noise-1 if noise else 0
                v=10*math.log10(ratio) if valid and sum(diffs.values()) and noise==sample['rx_noise_check'] and ratio>0 else None
                sample['snr_db']=v
                if v is not None:snr.append(v)
            before=after;elapsed=now
        row['delta'].update(totals)
        row['n']=sum(totals.values());row['bad']=totals['RX_BAD']
        row['bler']=row['bad']/row['n'] if row['n'] else None
        row['mean_snr_db']=mean(snr) if snr else None
        row['counter_resets']=resets;row['counter_coverage_s']=coverage;row['tx_counter_resets']=tx_resets
    return trial
