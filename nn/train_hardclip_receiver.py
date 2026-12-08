"""Optimizer sweep for the ROM-free hard-clipped correction output.

Selection uses the already established physical training/validation split
only. No test split is read; all variants are experimental and are not
the previously frozen deployed reference.
"""
import argparse
import copy
import json
import math
from pathlib import Path

import numpy as np
import torch

from receiver import Network, FPGADecoder, MODES, read_kbd, dump, PLUTO
from tune_waterfall_receiver import ledger, load, probe, score_fast, summary, rank, append_csv
from activation_ablation import model_rx, saturation, write_variant, read, digest, PLANE_MODES

PROBE_SEED = 20261209
STEPS = (0, 8, 16, 32, 48, 64, 96, 128)
SCHEDULES = [
    dict(name='fixed005_b64_T4', lr=.05, batch=64, decay=False, temperature=4., robust=False),
    dict(name='cosine010_b128_T4', lr=.10, batch=128, decay=True, temperature=4., robust=False),
    dict(name='cosine005_b256_T4', lr=.05, batch=256, decay=True, temperature=4., robust=False),
    dict(name='cosine020_b128_T2', lr=.20, batch=128, decay=True, temperature=2., robust=False),
    dict(name='cosine010_b128_robust', lr=.10, batch=128, decay=True, temperature=4., robust=True),
]

def objective(post,target,cfg):
    margin=post*(1-2*target.float())
    per_word=torch.nn.functional.softplus(torch.logsumexp(-margin/cfg['temperature'],dim=1))
    if cfg['robust']:
        # Limit influence of very weak/unrecoverable blocks while retaining
        # a nonzero gradient for near-decision-boundary blocks.
        per_word=3*(-torch.expm1(-per_word/3))
    return per_word.mean()

def train_trial(net,model,cfg,sc,seed,mod,decoder,train,val,trp,vap,out):
    trial=f'{sc["name"]}_seed{seed}'
    rx=model_rx(net,model,cfg)
    rx.w.requires_grad_(False);rx.b.requires_grad_(False)
    gen=torch.Generator(device='cuda').manual_seed(seed)
    opt=torch.optim.Adam([rx.ab],lr=sc['lr'])
    candidates=[]
    curve=out/'curves.csv'
    batch_curve=out/'optimizer_losses.csv'
    for step in range(max(STEPS)+1):
        if step in STEPS:
            probes={}
            for split,ds in [('train',trp),('validation',vap)]:
                scores=score_fast(rx,decoder,ds,modes=PLANE_MODES)
                probes[split]=summary(scores)
                entries=[]
                for i,(p,n) in enumerate(PLANE_MODES):
                    for r in scores:
                        entries.append(dict(mod=mod,activation=cfg['name'],trial=sc['name'],seed=seed,step=step,
                                            split=split,plane=int(p),neural=int(n),capture=r['capture'],
                                            link=r['link'],receiver=r['receiver'],blocks=r['blocks'],
                                            errors=r['errors'][i],loss_sum=r['loss_sum'][i],objective_temperature=4.))
                append_csv(curve,entries)
            candidates.append((rank(probes['validation']),step,copy.deepcopy(rx.state_dict())))
            print('checkpoint',mod,trial,step,probes,flush=True)
        if step==max(STEPS):break
        lr=sc['lr']*(.05+.95*.5*(1+math.cos(math.pi*step/max(STEPS)))) if sc['decay'] else sc['lr']
        opt.param_groups[0]['lr']=lr
        ids=torch.randint(len(train[0]),(sc['batch'],),device='cuda',generator=gen)
        x,y=train[0][ids],train[1][ids]
        neural=torch.randperm(len(x),device='cuda',generator=gen)[:,None]%2==0
        loss=objective(decoder(rx(x,True,neural),ste=True)[0],y,sc)
        opt.zero_grad()
        loss.backward()
        norm=torch.nn.utils.clip_grad_norm_([rx.ab],2.,error_if_nonfinite=True)
        opt.step()
        append_csv(batch_curve,[dict(mod=mod,trial=sc['name'],seed=seed,step=step+1,lr=lr,
                                    batch=sc['batch'],objective=float(loss.detach()),gradient_norm=float(norm.detach()),
                                    temperature=sc['temperature'],robust=int(sc['robust']))])
    # Select full-validation finalists using fixed probe exact BLER.
    chosen=[candidates[0]]+sorted([c for c in candidates if c[1]>0],key=lambda c:(c[0],c[1]))[:2]
    if chosen[-1][1]!=max(STEPS) and chosen[-2][1]!=max(STEPS):
        chosen.append(candidates[-1])
    # Always evaluate step64 for fixed schedule; matches simple baseline horizon.
    if sc['name']=='fixed005_b64_T4' and 64 not in [c[1] for c in chosen]:
        chosen.append(next(c for c in candidates if c[1]==64))
    finalists=[]
    for _,step,state in chosen:
        rx.load_state_dict(state)
        result=score_fast(rx,decoder,val)
        s=summary(result)
        dump(out/f'{trial}_{step}_validation.json',result)
        finalists.append((rank(s),step,state,s))
        print('full_validation',mod,trial,step,s,flush=True)
    _,step,state,vs=min(finalists,key=lambda f:(f[0],f[1]))
    rx.load_state_dict(state)
    ts=summary(score_fast(rx,decoder,train))
    result=dict(schedule=sc,seed=seed,step=step,validation=vs,train=ts,
                sat_train=saturation(rx,train,cfg),sat_validation=saturation(rx,val,cfg),
                finalists=[dict(step=f[1],validation=f[3]) for f in finalists])
    print('trial_selected',mod,trial,result,flush=True)
    return result,state

def run(args):
    mod=args.mod
    cfg=next(c for c in read(args.ablation/f'mod{mod}/calibration.json')['selected'] if c['kind']=='hardclip')
    out=args.out/f'mod{mod}'
    out.mkdir(parents=True,exist_ok=False)
    rows=ledger(args.campaign)
    initial=args.initial/'joint_plane.kbd'
    _,trunk,aux=read_kbd(initial)
    meta=read(initial.with_suffix('.json'))
    hdr,ttrunk,taux=read_kbd(args.tuned/'joint_plane.kbd')
    assert trunk==ttrunk
    meta2=read(args.tuned/'joint_plane.json')
    net=Network(ttrunk,taux)
    model=read(args.tuned/f'mod{mod}.json')
    train=load(args.campaign,rows,initial,meta['v3'],mod,'train',args.workers)
    val=load(args.campaign,rows,initial,meta['v3'],mod,'val',args.workers)
    trp=probe(train,PROBE_SEED+mod,32)
    vap=probe(val,PROBE_SEED+mod+100,32)
    decoder=FPGADecoder(6,20).cuda()
    first_seed=PROBE_SEED+mod
    repeat_seed=PROBE_SEED+1000+mod
    dump(out/'inputs.json',dict(mod=mod,activation=cfg,schedules=SCHEDULES,
        probe_seed=PROBE_SEED+mod,probe_blocks_per_capture=32,steps=STEPS,
        first_seed=first_seed,repeat_seed=repeat_seed,train=train[2],validation=val[2],
        initialization={p.name:digest(p) for p in args.tuned.iterdir() if p.is_file()},
        calibration_sha256=digest(args.ablation/f'mod{mod}/calibration.json'),test_opened=False))
    results=[]
    for sc in SCHEDULES:
        result,state=train_trial(net,model,cfg,sc,first_seed,mod,decoder,train,val,trp,vap,out)
        results.append((result,state))
    winner_result,winner_state=min(results,key=lambda r:(rank(r[0]['validation']),r[0]['step']))
    # The repeat is an independent stability check, not an opportunity to
    # cherry-pick seeds or replace the primary winner. Both are disclosed.
    repeat_result,_=train_trial(net,model,cfg,winner_result['schedule'],repeat_seed,mod,decoder,train,val,trp,vap,out)
    rx=model_rx(net,model,cfg)
    rx.load_state_dict(winner_state)
    folder=out/'variant'
    reloaded=write_variant(folder,cfg,rx,model,hdr,ttrunk,taux.copy(),meta2,mod,args.tuned)
    with torch.no_grad():
        for p,n in MODES:
            neural=torch.tensor(n,device='cuda')
            assert torch.equal(rx(vap[0],p,neural),reloaded(vap[0],p,neural))
    dump(folder/'variant.json',dict(config=cfg,mod=mod,winner=winner_result,
        independent_repeat=repeat_result,experimental=True,test_opened=False,
        exact_forward_parity=True,hardware_requirements='ROM-free hardclip build with matching shifts; not existing firmware'))
    files=sorted(folder.iterdir())
    (folder/'SHA256SUMS').write_text(''.join(f'{digest(p)}  {p.name}\n' for p in files))
    dump(out/'summary.json',dict(mod=mod,config=cfg,results=[r[0] for r in results],
        winner=winner_result,repeat=repeat_result,test_opened=False))
    print('winner',mod,winner_result['schedule']['name'],winner_result['step'],winner_result['validation'],flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('campaign',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--ablation',type=Path,required=True)
    p.add_argument('--tuned',type=Path,required=True)
    p.add_argument('--initial',type=Path,default=PLUTO/'nn/models/bidirectional_waterfall')
    p.add_argument('--mod',type=int,choices=range(3),required=True)
    p.add_argument('--workers',type=int,default=6)
    run(p.parse_args())
