"""Summarize paired radio trials and draw SNR curves from measured windows."""
import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
from statistics import mean,stdev
import numpy as np
from scipy.stats import t
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def write(path,rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
        w.writeheader();w.writerows(rows)

def interval(xs):
    m=mean(xs);s=stdev(xs)
    width=t.ppf(.975,len(xs)-1)*s/math.sqrt(len(xs))
    return dict(n_runs=len(xs),mean_pp=m,stdev_pp=s,low95_pp=m-width,high95_pp=m+width)

modnames=['QPSK','16-QAM','64-QAM']

def load_trials(campaign):
    plan=json.loads((campaign/'plan.json').read_text())
    phases=[];folders=['qpsk','qam16','qam64']
    for group in plan:
        label,run,m=(group[k] for k in ('label','run','mod'))
        trial=campaign/label/f'run{run}_{folders[m]}'/'trial.json'
        r=json.loads(trial.read_text())
        assert r['model_sha256']==group['model_hashes'][f'mod{m}.json'] and r['plane_sha256']==group['model_hashes']['joint_plane.kbd']
        for v in r['phases']:
            bits=int(v['plane'])+4*int(v['decoder'])
            assert v['mod']==m
            n=v['blocks'];d=v['delta'];bad=d['RX_BAD']
            assert n==bad+d['RX_IDLE']+d['RX_OK'] and n>0 and 1.9<v['duration_s']<2.3
            assert v['packets_sent']==200 and d['RX_OVERRUNS']==0 and 0<=v['snr_valid_samples']<=20
            row=dict(bundle=label,run=run,modulation=modnames[m],gain_db=v['gain'],receiver_mode={0:'off',1:'plane',4:'decoder',5:'both'}[bits],
                     seed=v['seed'],start_unix=v['start_unix'],duration_s=v['duration_s'],observed_blocks=n,bad_blocks=bad,bler=bad/n,
                     mean_snr_db=v['mean_snr_db'],snr_reads=v['snr_valid_samples'],model_sha256=r['model_sha256'],plane_sha256=r['plane_sha256'])
            phases.append(row)
    return phases

def load_csv(path):
    with path.open() as f:
        rows=list(csv.DictReader(f))
    for r in rows:
        for k in ('run','seed','observed_blocks','bad_blocks','snr_reads'):
            r[k]=int(r[k])
        for k in ('gain_db','start_unix','duration_s','bler'):
            r[k]=float(r[k])
        r['mean_snr_db']=float(r['mean_snr_db']) if r['mean_snr_db'] else None
    return rows

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path,help='Raw campaign directory or published on_air_phases.csv');p.add_argument('out',type=Path)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    phases=load_trials(a.source) if a.source.is_dir() else load_csv(a.source)
    indexed={}
    mode_bits={'off':0,'plane':1,'decoder':4,'both':5}
    for r in phases:
        k=(modnames.index(r['modulation']),r['run'],r['gain_db'],mode_bits[r['receiver_mode']],r['bundle'])
        assert k not in indexed
        indexed[k]=r
    runs=sorted({r['run'] for r in phases})
    gains={m:sorted({r['gain_db'] for r in phases if r['modulation']==name}) for m,name in enumerate(modnames)}
    for m in range(3):
        for run in runs:
            for g in gains[m]:
                assert len({indexed[m,run,g,b,l]['seed'] for l in ('incumbent','selected') for b in (0,1,4,5)})==1
    write(a.out/'on_air_phases.csv',phases)
    rows=[]
    for m in range(3):
        for desc,b1,l1,b0,l0 in [('selected both minus incumbent both',5,'selected',5,'incumbent'),('selected both minus same-trial off',5,'selected',0,'selected'),('incumbent both minus same-trial off',5,'incumbent',0,'incumbent'),('selected off minus incumbent off',0,'selected',0,'incumbent')]:
            differences=[100*mean(indexed[m,r,g,b1,l1]['bler']-indexed[m,r,g,b0,l0]['bler'] for g in gains[m]) for r in runs]
            rows.append(dict(modulation=modnames[m],comparison=desc,**interval(differences)))
        differences=[
            100*mean(
                (indexed[m,r,g,5,'selected']['bler']-indexed[m,r,g,0,'selected']['bler'])
                -(indexed[m,r,g,5,'incumbent']['bler']-indexed[m,r,g,0,'incumbent']['bler'])
                for g in gains[m]
            )
            for r in runs
        ]
        rows.append(dict(modulation=modnames[m],comparison='selected minus incumbent change relative to own off window',**interval(differences)))
    write(a.out/'paired_results.csv',rows)
    # Use the same half-dB bins for each series; omit sparse bins and break lines across holes.
    bins=defaultdict(list)
    for r in phases:
        if r['mean_snr_db'] is None: continue
        bins[r['modulation'],r['bundle'],r['receiver_mode'],math.floor(2*r['mean_snr_db'])].append(r)
    summaries=[]
    for (m,l,b,i),v in sorted(bins.items()):
        n=sum(r['observed_blocks'] for r in v);bad=sum(r['bad_blocks'] for r in v)
        summaries.append(dict(modulation=m,bundle=l,mode=b,bin_lo_db=i/2,windows=len(v),observed_blocks=n,bad_blocks=bad,
                              mean_snr_db=mean(r['mean_snr_db'] for r in v),bler=bad/n))
    write(a.out/'on_air_snr_bins.csv',summaries)
    fig,axes=plt.subplots(1,3,figsize=(7.12,2.6),sharey=True)
    for m,ax in zip(modnames,axes):
        for l,b,label,color,mk in [('incumbent','off','Previous, off','#939393','x'),('selected','off','Tuned, off','#4b4b4b','o'),('incumbent','both','Previous, both on','#ad591d','s'),('selected','both','Tuned, both on','#076f74','D')]:
            pts=[r for r in summaries if (r['modulation'],r['bundle'],r['mode'])==(m,l,b) and r['windows']>=3]
            xs=[];ys=[];prev=None
            for r in pts:
                if prev is not None and r['bin_lo_db']!=prev+.5:xs.append(np.nan);ys.append(np.nan)
                prev=r['bin_lo_db'];x=r['mean_snr_db']
                if r['bad_blocks']==0:ax.scatter(x,1/r['observed_blocks'],facecolors='none',edgecolors=color,marker='v',s=14);xs.append(np.nan);ys.append(np.nan)
                else: xs.append(x);ys.append(r['bler'])
            ax.plot(xs,ys,marker=mk,color=color,lw=1,ms=3,label=label)
        ax.set_yscale('log');ax.grid(axis='y',color='.86',lw=.45);ax.set_xlabel(f'{m} pilot SNR (dB)',fontsize=8)
        ax.spines[['top','right']].set_visible(False);ax.tick_params(labelsize=7)
    axes[0].set_ylabel('Block error rate',fontsize=8)
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.99),ncol=4,frameon=False,fontsize=8)
    fig.subplots_adjust(left=.09,bottom=.19,right=.99,top=.84,wspace=.10)
    for ext in ('svg','pdf'):fig.savefig(a.out/f'tuned_on_air_waterfall.{ext}')
    plt.close(fig)

if __name__=='__main__':main()
