"""Train and validate exportable receiver programs, with a separate sealed test phase.

The default input is the hardclip release bundle; pass --initial with the
legacy tanh bundle to reproduce archival selection. The plane KBD header
selects the exact activation for all training, export and test forwards.

All trials share the same deterministic stratified training/validation probes,
and all finalists are ranked by their full validation decoded-error counts.
The test command refuses to run unless every modulation program is frozen.
"""
import argparse
import copy
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys
import time

import h5py
import numpy as np
import torch
from torch import nn

from receiver import (PLUTO, MODES, Network, Receiver, FPGADecoder, digest,
                      dump, read_kbd, write_kbd, save_plane_metadata, matrix,
                      frame_inputs, raw_llr, quant, smooth_block_loss)
from prepare_bler_data import verify_plan
from simulation_data import sim_examples, generator
from neural_llr import compile_program
from kbd_image import DEFAULT_MODELS

SEED = 20261208
TRIALS = [
    dict(name='ref_lr020', lr=.20, threshold_lr=0., temperature=4.),
    dict(name='head_lr005', lr=.05, threshold_lr=0., temperature=4.),
    dict(name='binary_lr010', lr=.10, threshold_lr=.09, temperature=8.),
    dict(name='binary_lr030', lr=.30, threshold_lr=.18, temperature=4.),
]
CHECKPOINTS = (0, 8, 16, 32, 48, 64, 96, 128)
EVAL_BATCH = 512

def read(p):
    return json.loads(p.read_text())

def ledger(root):
    plan = read(root/'capture_plan.json')
    verify_plan(plan)
    rows = read(root/'capture_manifest.json')
    index = {r['id']:r for r in rows}
    assert len(rows) == len(plan)
    for x in plan:
        assert all(index[x['id']].get(k)==v for k,v in x.items())
    return rows

def _read_run(item):
    root, r, plane, config, sample_train = item
    hdr, trunk, aux = read_kbd(plane)
    network = Network.from_header(hdr, trunk, aux)
    mod, name = r['mod'], r['id']
    mats = [matrix(network,64,252,256), matrix(network,320,256,256),
            matrix(network,576+128*mod,256,128)]
    cache = root/'blocks_fpga'/(name+'.npz')
    frames = root/'frames_fpga'/(name+'.h5')
    assert digest(root/'raw'/(name+'.h5')) == r['sha256']
    data, targets = [], []
    with h5py.File(frames) as h, np.load(cache) as z:
        assert int(h.attrs['seed']) == int(z['seed']) == r['seed']
        keys=sorted(h['frames'],key=int)
        if sample_train:
            keys=[keys[i] for i in np.linspace(0,len(keys)-1,min(12,len(keys)),dtype=int)]
        frame_ids, target, raw, power, wscale = (z[k] for k in ('frame','target','raw','power','nominal_wscale'))
        for key in keys:
            g=h['frames'][key]['symbols']
            hit=frame_ids==int(key)
            arr=frame_inputs(g,network,mats,config,mod)
            gold=raw_llr(mod,g['eq'][:])[g['pilot'][:]!=1].reshape(-1)[:hit.sum()*1280]
            assert np.array_equal(gold,raw[hit].ravel())
            assert np.array_equal(arr[:,3],((power[hit].astype('int64')*int(wscale))>>8).clip(0,65535))
            data.append(arr)
            targets.append(target[hit])
    x,y=np.concatenate(data),np.concatenate(targets)
    assert len(x)==len(y)>0
    proof=dict(capture=name,blocks=len(y),seed=r['seed'],link=r['nr']+r['ue'],receiver=r['ue'],
               cache_sha256=digest(cache),frame_sha256=digest(frames))
    return x,y,proof

def load(root, rows, plane, config, mod, split, workers=6, old=False):
    items = [(root,r,plane,config,old) for r in rows
             if r['mod']==mod and r['split']==split and (root/'blocks_fpga'/(r['id']+'.npz')).exists()]
    assert items
    with ProcessPoolExecutor(max_workers=workers) as pool:
        outputs=list(pool.map(_read_run,items))
    data, targets, runs=zip(*outputs)
    result=torch.as_tensor(np.concatenate(data),device='cuda'),torch.as_tensor(np.concatenate(targets),device='cuda'),list(runs)
    print('load',mod,split,root.name,len(result[0]),len(runs),flush=True)
    return result

class TunableReceiver(Receiver):
    """Hard binary hidden cutpoints with a local triangular STE in backward only."""
    def __init__(self, net, model, learn):
        super().__init__(net,model)
        self.learn = learn
        layer=model['layers'][0]
        n=len(layer['thresholds'])
        assert layer['bipolar_weights']=='all_positive'
        assert layer['dot_thresholds']==list(range(2-n,n+1,2))
        self.cutpoints=nn.Parameter(torch.tensor(layer['thresholds'],dtype=torch.float),requires_grad=learn)
        self.register_buffer('magnitude',torch.arange(-128,128,dtype=torch.float).abs()[:,None])
    def tables(self):
        if not self.learn:
            return super().tables()
        cut=quant(self.cutpoints)
        d=self.magnitude-cut
        hard=2*(d>=0).float()-1
        soft=(d/2).clamp(-1,1)
        h=hard+(soft-soft.detach())
        v=(h @ quant(self.w.clamp(-128,127)).transpose(-1,-2)+quant(self.b)[:,None,:])/(2**self.shift)
        rounded=v+(torch.floor(v+.5)-v).detach()
        return (rounded.clamp(0,32)*self.sign[:,None]).clamp(-32,31).transpose(-1,-2)
    @torch.no_grad()
    def project(self):
        if self.learn:
            # Integer breakpoints with strictly increasing order; retain fractional latent updates.
            t=self.cutpoints
            n=len(t)
            for i in range(n):
                t[i].clamp_(min=0 if i==0 else t[i-1]+1,max=128-(n-1-i))
    def export(self,aux,base):
        if self.learn:
            self.model['layers'][0]['thresholds']=self.cutpoints.detach().round().int().cpu().tolist()
        return super().export(aux,base)

def probe(ds, seed, n=12):
    rng=np.random.default_rng(seed)
    ids=[]; runs=[]; offset=0
    for r in ds[2]:
        k=min(n,r['blocks'])
        ids.extend(offset+rng.choice(r['blocks'],size=k,replace=False))
        runs.append(dict(r,blocks=k))
        offset+=r['blocks']
    idx=torch.tensor(ids,device='cuda')
    return ds[0][idx],ds[1][idx],runs

@torch.no_grad()
def score_fast(rx, decoder, ds, modes=MODES):
    data,target,runs=ds
    # Batch across capture boundaries; retain exact errors and objective per run.
    bad,loss=[],[]
    for plane,neural in modes:
        errs=[]; losses=[]
        for start in range(0,len(data),EVAL_BATCH):
            stop=min(start+EVAL_BATCH,len(data))
            y=target[start:stop]
            post=decoder(rx(data[start:stop],plane,torch.tensor(neural,device=data.device)))[0]
            errs.append(((post<0)!=y).any(1))
            margin=post*(1-2*y.float())
            losses.append(torch.nn.functional.softplus(torch.logsumexp(-margin/4,dim=1)))
        bad.append(torch.cat(errs).cpu().numpy())
        loss.append(torch.cat(losses).cpu().numpy())
    offset=0; result=[]
    for r in runs:
        end=offset+r['blocks']
        result.append(dict(r,errors=[int(x[offset:end].sum()) for x in bad],
                           loss_sum=[float(x[offset:end].sum(dtype=np.float64)) for x in loss]))
        offset=end
    return result

def summary(rows):
    return dict(blocks=sum(r['blocks'] for r in rows),
                errors=np.sum([r['errors'] for r in rows],axis=0).tolist(),
                loss_sum=np.sum([r['loss_sum'] for r in rows],axis=0).tolist())

def rank(s):
    e=s['errors']
    return e[-1],sum(e[:-1])

def append_csv(path, rows):
    with path.open('a',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        if f.tell()==0:writer.writeheader()
        writer.writerows(rows)

def export(rx,aux,hdr,trunk,metadata,plane,out,mod,seed):
    aux=aux.copy()
    program=rx.export(aux,metadata['multihead']['affine_base'][mod])
    dump(out/'program.json',program)
    write_kbd(out/'plane.kbd',hdr,trunk,aux)
    save_plane_metadata(out/'plane.kbd',plane,metadata,seed)
    hdr2,trunk2,aux2=read_kbd(out/'plane.kbd')
    reloaded=Receiver(Network.from_header(hdr2,trunk2,aux2),program).cuda()
    np.testing.assert_array_equal(rx.affine().detach().cpu().numpy(),reloaded.affine().detach().cpu().numpy())
    np.testing.assert_array_equal(rx.tables().detach().cpu().numpy(),reloaded.tables().detach().cpu().numpy())
    return reloaded

def train(args):
    torch.manual_seed(SEED+args.mod)
    mod=args.mod
    out=args.out/f'mod{mod}'
    out.mkdir(parents=True,exist_ok=False)
    rows=ledger(args.campaign)
    hist=ledger(args.historical) if args.historical else []
    seeds={s for r in rows for s in (r['seed'],r['seed']+1)}
    assert not seeds.intersection(s for r in hist for s in (r['seed'],r['seed']+1))
    plane=args.initial/'joint_plane.kbd'
    hdr,trunk,aux=read_kbd(plane)
    incumbent=Network.from_header(hdr,trunk,aux)
    meta=read(plane.with_suffix('.json'))
    model=read(args.initial/f'mod{mod}.json')
    if args.identity_init:
        # The 64-QAM program contains all magnitude thresholds 1..32, so
        # the clipped conventional demapper is exactly representable.
        assert mod==2 and model['layers'][0]['thresholds'][:32]==list(range(1,33))
        head=model['layers'][-1]
        assert head['shift']>=1
        weights=np.zeros((3,4,len(model['layers'][0]['thresholds'])),dtype=int)
        weights[...,:32]=2**(head['shift']-1)
        head['weights']=weights.tolist()
        head['bias']=np.full((3,4),32*2**(head['shift']-1),dtype=int).tolist()
        target=np.arange(256,dtype=np.uint8).view(np.int8).clip(-32,31)
        assert np.array_equal(compile_program(model),np.broadcast_to(target,(3,4,256)))
    train_ds=load(args.campaign,rows,plane,meta['v3'],mod,'train',args.workers)
    val_ds=load(args.campaign,rows,plane,meta['v3'],mod,'val',args.workers)
    old=load(args.historical,hist,plane,meta['v3'],mod,'train',args.workers,True) if hist else None
    sim=None
    if args.simulation:
        sim_plan=read(args.simulation/'capture_plan.json')
        allphysical=seeds.union(s for r in hist for s in (r['seed'],r['seed']+1))
        sim=sim_examples(args.simulation,sim_plan,mod,64,np.random.default_rng(SEED+mod),generator(),allphysical)
    dump(out/'inputs.json',dict(seed=SEED+mod,train=train_ds[2],validation=val_ds[2],historical=old[2] if old else [],
                               simulation=sim[2] if sim else [],manifest=digest(args.campaign/'capture_manifest.json'),
                               initial={p.name:digest(p) for p in args.initial.iterdir() if p.is_file()}, identity_init=args.identity_init,
                               trials=TRIALS,checkpoints=CHECKPOINTS,probe_per_capture=12))
    trprobe=probe(train_ds,SEED+mod)
    vaprobe=probe(val_ds,SEED+mod+100)
    decoder=FPGADecoder(6,20).cuda()
    incumbent_rx=Receiver(incumbent,model).cuda()
    baseline=score_fast(incumbent_rx,decoder,val_ds)
    dump(out/'baseline.json',baseline)
    print('baseline',mod,summary(baseline),flush=True)
    finalists=[dict(trial='identity_start' if args.identity_init else 'incumbent',step=0,validation=summary(baseline),state=None,config=None)]
    # Same training minibatches per trial.
    def pick(ds,n,g):
        ids=torch.randint(len(ds[0]),(n,),generator=g,device='cuda')
        return ds[0][ids],ds[1][ids]
    base_probe={split:score_fast(incumbent_rx,decoder,ds) for split,ds in [('train',trprobe),('validation',vaprobe)]}
    for cfg in TRIALS:
        rx=TunableReceiver(incumbent,model,cfg['threshold_lr']>0).cuda()
        initial=rx.tables().detach()
        identity=torch.arange(-128,128,device='cuda').clamp(-32,31)
        fixed=(initial==identity).all(dim=-1).all(dim=0)
        groups=[dict(params=[rx.ab,rx.w,rx.b],lr=cfg['lr'])]
        if rx.learn:groups.append(dict(params=[rx.cutpoints],lr=cfg['threshold_lr']))
        opt=torch.optim.Adam(groups)
        gen=torch.Generator(device='cuda').manual_seed(SEED+mod)
        candidates=[]
        for step in range(max(CHECKPOINTS)+1):
            if step in CHECKPOINTS:
                split_rows={split:base_probe[split] if step==0 else score_fast(rx,decoder,ds) for split,ds in [('train',trprobe),('validation',vaprobe)]}
                for split,result in split_rows.items():
                    records=[]
                    for m,(plane_on,neural_on) in enumerate(MODES):
                        for r in result:
                            records.append(dict(mod=mod,trial=cfg['name'],step=step,split=split,plane=int(plane_on),neural=int(neural_on),
                                                capture=r['capture'],link=r['link'],receiver=r['receiver'],blocks=r['blocks'],errors=r['errors'][m],loss_sum=r['loss_sum'][m],
                                                objective_temperature=4.))
                    append_csv(out/'curves.csv',records)
                vs=summary(split_rows['validation'])
                candidates.append((rank(vs),step,copy.deepcopy(rx.state_dict())))
                print('checkpoint',mod,cfg['name'],step,summary(split_rows['train']),vs,flush=True)
            if step==max(CHECKPOINTS):break
            x,y=pick(train_ds,64,gen)
            if old:
                ox,oy=pick(old,16,gen)
                x,y=torch.cat((x,ox)),torch.cat((y,oy))
            mode=torch.randperm(len(x),generator=gen,device='cuda')[:,None]%4
            loss=smooth_block_loss(decoder(rx(x,mode!=0,mode!=1),ste=True)[0],y.float(),cfg['temperature'])
            if sim:
                sx,sy=pick(sim,8,gen)
                v,bins,pairs=sx.unbind(1)
                sl=smooth_block_loss(decoder(rx.soft_outputs(v.float(),bins,pairs),ste=True)[0],sy.float(),cfg['temperature'])
                loss=.875*loss+.125*sl
            opt.zero_grad()
            loss.backward()
            # No identity bins are protected for the threshold trial because
            # sharing cutpoints makes that constraint incompatible with fitting.
            if not rx.learn and not args.identity_init:
                rx.w.grad[:,fixed]=0
                rx.b.grad[:,fixed]=0
            torch.nn.utils.clip_grad_norm_(rx.parameters(),2.,error_if_nonfinite=True)
            opt.step();rx.project()
        # Full validation for the two best nonzero checkpoints and final step.
        # All candidates are chosen on validation alone.
        selected=sorted([x for x in candidates if x[1]>0],key=lambda x:(x[0],x[1]))[:2]
        if selected[-1][1]!=max(CHECKPOINTS) and selected[0][1]!=max(CHECKPOINTS):
            selected.append(candidates[-1])
        for _,step,state in selected:
            rx.load_state_dict(state)
            full=score_fast(rx,decoder,val_ds)
            dump(out/f'{cfg["name"]}_{step}_validation.json',full)
            finalists.append(dict(trial=cfg['name'],step=step,validation=summary(full),state=state,config=cfg))
            print('full',mod,cfg['name'],step,summary(full),flush=True)
    winner=min(finalists,key=lambda x:(rank(x['validation']),x['step']))
    cfg=winner['config']
    rx=TunableReceiver(incumbent,model,bool(cfg and cfg['threshold_lr'])).cuda()
    if winner['state'] is not None:rx.load_state_dict(winner['state'])
    frozen=out/'selected'
    frozen.mkdir()
    reread=export(rx,aux,hdr,trunk,meta,plane,frozen,mod,SEED+mod)
    # Compare exported forward channel values on all the validation probe.
    with torch.no_grad():
        for p,n in MODES:
            nn_on=torch.tensor(n,device='cuda')
            assert torch.equal(rx(vaprobe[0],p,nn_on),reread(vaprobe[0],p,nn_on))
    selection={k:v for k,v in winner.items() if k!='state'}
    selection['finalists']=[{k:v for k,v in f.items() if k!='state'} for f in finalists]
    selection['export_parity']=True
    dump(out/'selection.json',selection)
    print('selected',mod,selection['trial'],selection['step'],selection['validation'],flush=True)

def seal(args):
    plane=args.initial/'joint_plane.kbd'
    hdr,trunk,aux=read_kbd(plane)
    meta=read(plane.with_suffix('.json'))
    dest=args.out/'frozen'
    dest.mkdir(exist_ok=False)
    selections=[]
    for mod in range(3):
        source=args.out/f'mod{mod}'
        selection=read(source/'selection.json')
        if mod==2 and args.alternate_mod2:
            alt=args.alternate_mod2/'mod2'
            alternate=read(alt/'selection.json')
            assert alternate['export_parity']
            both=dict(incumbent_start=selection,identity_start=alternate)
            if (rank(alternate['validation']),alternate['step']) < (rank(selection['validation']),selection['step']):
                source,selection=alt,alternate
            selection=copy.deepcopy(selection)
            selection['branch_selections']=both
        assert selection['export_parity']
        selected_hdr,a,b=read_kbd(source/'selected/plane.kbd')
        assert a==trunk and selected_hdr['hw_version_min']==hdr['hw_version_min']
        start=meta['multihead']['affine_base'][mod]
        for address in range(start,start+256):
            aux[address]=b[address]
        (dest/f'mod{mod}.json').write_bytes((source/'selected/program.json').read_bytes())
        selections.append(selection)
    candidate=dest/'joint_plane.kbd'
    write_kbd(candidate,hdr,trunk,aux)
    save_plane_metadata(candidate,plane,meta,SEED)
    dump(dest/'selection.json',selections)
    files=sorted(dest.iterdir())
    (dest/'SHA256SUMS').write_text(''.join(f'{digest(p)}  {p.name}\n' for p in files))
    print('sealed',dest,flush=True)

def test(args):
    dest=args.out/'frozen'
    for line in (dest/'SHA256SUMS').read_text().splitlines():
        hash_,name=line.split()
        assert digest(dest/name)==hash_
    mod=args.mod
    plane=args.initial/'joint_plane.kbd'
    hdr,trunk,aux=read_kbd(plane)
    net=Network.from_header(hdr,trunk,aux)
    meta=read(plane.with_suffix('.json'))
    hdr2,trunk2,aux2=read_kbd(dest/'joint_plane.kbd')
    assert trunk==trunk2 and hdr2['hw_version_min']==hdr['hw_version_min']
    new=Network.from_header(hdr2,trunk2,aux2)
    ds=load(args.campaign,ledger(args.campaign),plane,meta['v3'],mod,'test',args.workers)
    decoder=FPGADecoder(6,20).cuda()
    results={}
    for label,n,root in [('previous',net,args.initial),('selected',new,dest)]:
        rx=Receiver(n,read(root/f'mod{mod}.json')).cuda()
        results[label]=score_fast(rx,decoder,ds)
        print('test',mod,label,summary(results[label]),flush=True)
    dump(args.out/f'test{mod}.json',results)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('phase',choices=['train','seal','test'])
    p.add_argument('campaign',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--mod',type=int,choices=range(3))
    p.add_argument('--initial',type=Path,default=DEFAULT_MODELS)
    p.add_argument('--historical',type=Path)
    p.add_argument('--simulation',type=Path)
    p.add_argument('--workers',type=int,default=6)
    p.add_argument('--alternate-mod2',type=Path,help='compare an independent validation-only 64-QAM branch during sealing')
    p.add_argument('--identity-init',action='store_true',
                   help='64-QAM only: initialize exactly conventional soft head for a separate validation trial')
    a=p.parse_args()
    if a.phase!='seal':assert a.mod is not None
    if a.identity_init:
        assert a.phase=='train' and a.mod==2
        TRIALS[:]=[
            dict(name='identity_lr005',lr=.05,threshold_lr=0.,temperature=4.),
            dict(name='identity_lr010',lr=.10,threshold_lr=0.,temperature=8.),
        ]
    {'train':train,'seal':seal,'test':test}[a.phase](a)
