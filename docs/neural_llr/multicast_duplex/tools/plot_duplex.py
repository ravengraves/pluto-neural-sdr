"""Plot 1:1 duplex receiver waterfall measurements from raw trials or a published CSV."""
import argparse
import csv
from collections import defaultdict
import json
import math
from duplex_counters import read_trial
from pathlib import Path
from statistics import mean,stdev

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import t

MODS=('QPSK','16-QAM','64-QAM')
MODES={0:('Both off','#555555','o'),1:('Plane only','#be6d22','^'),
       4:('Soft demapper only','#386e9e','s'),5:('Both on','#20826b','D')}
DIRECTIONS=('NR to UE','UE to NR')

def write_csv(path,rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n');w.writeheader();w.writerows(rows)

def read_trials(src):
    phases=[]
    for path in sorted(src.glob('run*_m*/trial.json')):
        r=read_trial(path)
        if not r['complete']:raise ValueError(f'incomplete trial: {path}')
        assert r['tx_masks']==[1,6] and r['rx_masks']==[6,1] and r['slots']==3
        assert len(r['phases'])==72
        keys=set()
        for x in r['phases']:
            key=x['gain_index'],x['receiver'],x['bits'];assert key not in keys;keys.add(key)
            assert x['sent']==200 and x['n']==sum(x['delta'][k] for k in ('RX_OK','RX_IDLE','RX_BAD'))
            assert (x['before']['BNN_CTRL']&5)==(x['after']['BNN_CTRL']&5)==x['bits']
            phases.append(dict(activation=r['activation'],direction=DIRECTIONS[x['source']],modulation=MODS[r['mod']],run=r['run'],
                gain_index=x['gain_index'],gain_db=x['gain_db'],bits=x['bits'],mode=MODES[x['bits']][0],seed=x['seed'],
                observed=x['n'],bad=x['bad'],bler=x['bler'],snr_db=x['mean_snr_db'],snr_reads=sum(s['snr_db'] is not None for s in x['samples']),
                counter_resets=x['counter_resets'],tx_counter_resets=x['tx_counter_resets'],counter_coverage_s=x['counter_coverage_s'],reference_ok=int(x['reference']),udp_offered=x['sent'],udp_timely=x['timely'],udp_received=x['delivered'],rx_overruns=x['delta']['RX_OVERRUNS'],
                tx_underruns=x['delta']['TX_UNDERRUNS'],duration=x['duration'],start_unix=x['start_unix'],version=hex(r['hardware'][x['receiver']]['version']),
                activation_abi=hex(r['hardware'][x['receiver']]['activation']),model_sha=r['model_sha'][f"mod{r['mod']}.json"],plane_sha=r['model_sha']['joint_plane.kbd']))
    return phases

def read_csv(path):
    with path.open() as f:rows=list(csv.DictReader(f))
    for r in rows:
        for k in ('run','gain_index','bits','seed','observed','bad','snr_reads','counter_resets','tx_counter_resets','reference_ok','udp_offered','udp_timely','udp_received','rx_overruns','tx_underruns'):r[k]=int(r[k])
        for k in ('gain_db','bler','snr_db','duration','counter_coverage_s','start_unix'):r[k]=float(r[k]) if r[k] else None
    return rows

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('out',type=Path);a=p.parse_args()
    a.out.mkdir(exist_ok=True,parents=True)
    phases=read_trials(a.source) if a.source.is_dir() else read_csv(a.source)
    if not phases:raise ValueError('no complete trials')
    write_csv(a.out/'phases.csv',phases)
    settings=defaultdict(list);bins=defaultdict(list);observations={}
    for r in phases:
        d,m,b,g=r['direction'],r['modulation'],r['bits'],r['gain_db']
        settings[d,m,b,g].append(r)
        if r['observed'] and r['snr_db'] is not None:bins[d,m,b,math.floor(r['snr_db']*2)].append(r)
        key=(d,m,r['run'],g,b);assert key not in observations;observations[key]=r
    power=[];snr=[];paired=[]
    for (d,m,b,g),rs in sorted(settings.items()):
        vs=[r['bler'] for r in rs if r['observed']]
        power.append(dict(direction=d,modulation=m,bits=b,gain_db=g,runs=len(rs),counter_resets=sum(r['counter_resets'] for r in rs),counter_coverage_s=sum(r['counter_coverage_s'] for r in rs),udp_packet_loss=1-sum(r['udp_received'] for r in rs)/sum(r['udp_offered'] for r in rs),decodable_windows=len(vs),mean_bler=mean(vs) if vs else '',
              sd_bler=stdev(vs) if len(vs)>1 else '',reference_losses=sum(not r['reference_ok'] for r in rs),udp_received=sum(r['udp_received'] for r in rs)))
    for (d,m,b,bin_id),rs in sorted(bins.items()):
        n=sum(r['observed'] for r in rs);bad=sum(r['bad'] for r in rs)
        snr.append(dict(direction=d,modulation=m,bits=b,bin_lo=bin_id/2,windows=len(rs),runs=len({r['run'] for r in rs}),
                        snr_db=mean(r['snr_db'] for r in rs),blocks=n,bad=bad,bler=bad/n,udp_offered=sum(r['udp_offered'] for r in rs),udp_received=sum(r['udp_received'] for r in rs)))
    for d in DIRECTIONS:
        for m in MODS:
            rs=[r for r in phases if (r['direction'],r['modulation'])==(d,m)]
            gains=sorted({r['gain_db'] for r in rs})
            for b in [1,4,5]:
                diffs=[];gain_counts=[]
                for run in sorted({r['run'] for r in rs}):
                    arm=[(observations[d,m,run,g,b],observations[d,m,run,g,0]) for g in gains]
                    arm=[(x,y) for x,y in arm if x['observed'] and y['observed']]
                    if not arm:continue
                    gain_counts.append(len(arm))
                    assert all(x['seed']==y['seed'] for x,y in arm)
                    diffs.append(mean(100*(x['bler']-y['bler']) for x,y in arm))
                n=len(diffs);avg=mean(diffs) if diffs else None;sd=stdev(diffs) if n>1 else None
                width=t.ppf(.975,n-1)*sd/math.sqrt(n) if n>1 else None
                paired.append(dict(direction=d,modulation=m,bits=b,mode_minus_off_n=n,min_matched_gains=min(gain_counts,default=0),max_matched_gains=max(gain_counts,default=0),mean_pp=avg,sd_pp=sd,
                    low95_pp=avg-width if width is not None else '',high95_pp=avg+width if width is not None else ''))
    write_csv(a.out/'tx_gain_summary.csv',power);write_csv(a.out/'pilot_snr_bins.csv',snr);write_csv(a.out/'mode_vs_off.csv',paired)
    # Set a common axis from measurement resolution. A one-error window can
    # have SE == mean; roundoff in mean-SE must not add spurious log decades.
    largest_count = max([sum(x['observed'] for x in rows) for rows in settings.values()]
                        + [r['blocks'] for r in snr] + [1])
    lower_bler = min(1e-5, 10.0 ** math.floor(math.log10(0.5 / largest_count)))
    for axis_name in ('tx_gain','pilot_snr'):
        fig,axs=plt.subplots(2,3,figsize=(7.16,4.15),sharey='row')
        for i,d in enumerate(DIRECTIONS):
            for j,m in enumerate(MODS):
                ax=axs[i,j];ax.set_yscale('log');ax.spines[['top','right']].set_visible(False)
                ax.set_ylim(lower_bler,1.25)
                ax.grid(axis='y',color='.86',lw=.45);ax.tick_params(labelsize=7)
                ax.set_title(m if i==0 else '',fontsize=9)
                if i==1:ax.set_xlabel('TX hardware gain (dB)' if axis_name=='tx_gain' else 'Pilot SNR (dB)',fontsize=8)
                if j==0:ax.set_ylabel(d+'\nBlock error rate',fontsize=8)
                for b,(label,color,mk) in MODES.items():
                    if axis_name=='tx_gain':
                        pts=[r for r in power if (r['direction'],r['modulation'],r['bits'])==(d,m,b)]
                        xs=[];ys=[]
                        for r in pts:
                            val=r['mean_bler']
                            xs.append(r['gain_db']);ys.append(val if val else np.nan)
                            if val==0:
                                tot=sum(x['observed'] for x in settings[d,m,b,r['gain_db']]);ax.scatter(r['gain_db'],1/tot,color='none',edgecolors=color,marker='v',s=13)
                            elif val and r['sd_bler']!='' and r['decodable_windows']>1:
                                se=r['sd_bler']/math.sqrt(r['decodable_windows'])
                                # Whiskers crossing zero cannot be represented on the log axis.
                                if val-se>val*1e-12:ax.vlines(r['gain_db'],val-se,min(1,val+se),lw=.45,color=color,alpha=.65)
                    else:
                        pts=[r for r in snr if (r['direction'],r['modulation'],r['bits'])==(d,m,b) and r['windows']>=3]
                        xs=[];ys=[];prev=None
                        for r in pts:
                            if prev is not None and r['bin_lo']!=prev+.5:xs.append(np.nan);ys.append(np.nan)
                            prev=r['bin_lo'];xs.append(r['snr_db']);ys.append(r['bler'] or np.nan)
                            if not r['bad']:ax.scatter(r['snr_db'],1/r['blocks'],color='none',edgecolors=color,marker='v',s=13)
                    ax.plot(xs,ys,marker=mk,color=color,ms=2.8,lw=.9,label=label)
        fig.legend(*axs[0,0].get_legend_handles_labels(),loc='upper center',frameon=False,ncol=4,fontsize=8)
        fig.subplots_adjust(left=.115,right=.985,top=.85,bottom=.10,wspace=.14,hspace=.24)
        for ext in ('svg','pdf'):fig.savefig(a.out/f'duplex_{axis_name}.{ext}')
        plt.close(fig)

    # Acquisition failures can suppress decoded blocks. Show the independent application
    # observation for each RX mode from uniquely matched UDP sequences, including outages.
    fig,axs=plt.subplots(2,3,figsize=(7.16,4.0),sharey=True)
    for i,d in enumerate(DIRECTIONS):
        for j,m in enumerate(MODS):
            ax=axs[i,j]
            for b,(label,color,mk) in MODES.items():
                pts=[r for r in power if (r['direction'],r['modulation'],r['bits'])==(d,m,b)]
                ax.plot([r['gain_db'] for r in pts],[100*r['udp_packet_loss'] for r in pts],marker=mk,color=color,ms=3,lw=1,label=label)
            if not i:ax.set_title(m,fontsize=9)
            if i:ax.set_xlabel('TX hardware gain (dB)',fontsize=8)
            if not j:ax.set_ylabel(d+'\nUDP loss (%)',fontsize=8)
            ax.set_ylim(-2,102);ax.tick_params(labelsize=7);ax.spines[['top','right']].set_visible(False);ax.grid(axis='y',lw=.45,color='.86')
    fig.legend(*axs[0,0].get_legend_handles_labels(),loc='upper center',ncol=4,frameon=False,fontsize=8)
    fig.subplots_adjust(left=.115,right=.985,top=.85,bottom=.10,wspace=.14,hspace=.24)
    for ext in ('svg','pdf'):fig.savefig(a.out/f'duplex_udp_delivery.{ext}')
    plt.close(fig)

if __name__=='__main__':main()
