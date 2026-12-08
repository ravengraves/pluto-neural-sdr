"""Match hard-clip and quantized-tanh campaigns on radio direction, run, TX gain and payload seed."""
import csv
from collections import defaultdict
import math
from pathlib import Path
from statistics import mean,stdev
import sys
from scipy.stats import t
ref,clip,out=map(Path,sys.argv[1:])
def read(p):
    with p.open() as f:
        return {(r['direction'],r['modulation'],int(r['run']),float(r['gain_db']),int(r['bits'])):r for r in csv.DictReader(f)}
a,b=read(ref),read(clip)
assert a.keys()==b.keys()
assert all(a[k]['seed']==b[k]['seed'] for k in a)
groups=defaultdict(list);paired=[]
for d,m in sorted({k[:2] for k in a}):
    runs=sorted({k[2] for k in a if k[:2]==(d,m)})
    for run in runs:
        gains=sorted({k[3] for k in a if k[:3]==(d,m,run)})
        selected=[]
        for g in gains:
            vals=[r[d,m,run,g,mode] for r in (a,b) for mode in (0,5)]
            if all(v['bler'] for v in vals):
                o,tan,o2,hard=(100*float(v['bler']) for v in vals)
                selected.append((o,tan,o2,hard))
        if not selected:continue
        off1,on1,off2,on2=map(mean,zip(*selected))
        for label,value in [('hardclip_both_minus_hardclip_off',on2-off2),('tanh_both_minus_tanh_off',on1-off1),('hardclip_minus_tanh_both',on2-on1),('hardclip_minus_tanh_change_relative_to_off',(on2-off2)-(on1-off1))]:
            groups[d,m,label].append((value,len(selected)))
for (d,m,label),v in groups.items():
    values,counts=zip(*v);n=len(values);avg=mean(values);sd=stdev(values) if n>1 else None
    half=t.ppf(.975,n-1)*sd/math.sqrt(n) if sd is not None else None
    paired.append(dict(direction=d,modulation=m,comparison=label,paired_runs=n,min_matched_gains=min(counts),max_matched_gains=max(counts),mean_pp=avg,stdev_pp=sd,low95_pp=avg-half if half is not None else None,high95_pp=avg+half if half is not None else None))
with out.open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=paired[0],lineterminator='\n');w.writeheader();w.writerows(paired)
