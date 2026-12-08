"""Validation-only ablation of the correction plane output activation.

The activation experiment never opens the previously observed test split.
The unchanged incumbent and frozen tuned programs are fixed controls.
A signed-int8 activation code is dequantized by a left shift into the
existing signed16 Q2.13 correction interface. Hard clipping is ROM-free.
"""
import argparse
import copy
import json
from pathlib import Path

import numpy as np
import torch

from receiver import (Receiver, Network, FPGADecoder, MODES, read_kbd, write_kbd,
                      dump, digest, PLUTO, smooth_block_loss, save_plane_metadata)
from tune_waterfall_receiver import (read, ledger, load, probe, score_fast, summary,
                                     rank, append_csv, EVAL_BATCH)

SEED = 20261209
PLANE_MODES = MODES[2:]
STEPS = (0, 8, 16, 32, 48, 64)
# All shifts are powers of two. clip16 keeps full signed8 range, ±2048
# Q2.13 units; clip32 uses a reduced ±77-code saturation (±2464 units),
# matching the historical ±2458 Q2.13 correction bound.
CONFIGS = [
    dict(name='legacy16', kind='legacy', out_shift=0, input_shift=0, low=-32768, high=32767),
    *[dict(name=f'clip16_x{1<<s}', kind='hardclip',out_shift=4,input_shift=s,low=-128,high=127)
      for s in range(3)],
    *[dict(name=f'clip32_x{1<<s}',kind='hardclip',out_shift=5,input_shift=s,low=-77,high=77)
      for s in range(2)],
    dict(name='qtanh16',kind='qtanh',out_shift=4,input_shift=0,low=-128,high=127),
    dict(name='qtanh32',kind='qtanh',out_shift=5,input_shift=0,low=-128,high=127),
]

def activation(cfg):
    y=np.arange(-512,512,dtype=np.int64)
    if cfg['kind']=='legacy':
        from bnn_dec_golden import tanh_rom
        codes=np.array(tanh_rom(),dtype=np.int64)
        pre=codes.copy()
    elif cfg['kind']=='hardclip':
        pre=y << cfg['input_shift']
        codes=pre.clip(cfg['low'],cfg['high'])
    elif cfg['kind']=='qtanh':
        pre=np.floor(2457.6*np.tanh(y/64)/(1<<cfg['out_shift'])+.5).astype(np.int64)
        codes=pre.clip(cfg['low'],cfg['high'])
    else:
        raise ValueError(cfg)
    output=codes << cfg['out_shift']
    assert output.min()>=-32768 and output.max()<=32767
    if cfg['kind']!='legacy':
        assert codes.min()>=-128 and codes.max()<=127
    return codes,output,(pre<cfg['low'])|(pre>cfg['high'])

def model_rx(net,model,cfg,device='cuda'):
    rx=Receiver(net,model).to(device)
    codes,output,clipped=activation(cfg)
    rx.rom.copy_(torch.tensor(output,device=device,dtype=torch.float))
    return rx

@torch.no_grad()
def saturation(rx,ds,cfg):
    """Counts over data bit-lanes (coordinates repeated in higher QAM)."""
    data,target,_=ds
    codes,output,clipped=activation(cfg)
    code=torch.tensor(codes,device='cuda')
    clamp=torch.tensor(clipped,device='cuda')
    total=dict(lanes=0,address_clipped=0,activation_clipped=0,activation_at_endpoint=0,
               delta_zero=0,delta_abs_sum=0,eq_add_clipped=0,baseline_int8_clipped=0,
               plane_only_signed6_endpoint=0,both_on_signed6_endpoint=0)
    a,b=rx.affine()
    for start in range(0,len(data),EVAL_BATCH):
        x=data[start:start+EVAL_BATCH]
        eq,dot,cell,w,pair=x.unbind(1)
        cell=cell.long();pair=pair.long()
        y=torch.floor((a[cell]*dot+64*b[cell])/4096)
        idx=y.clamp(-512,511).long()+512
        delta=rx.rom[idx]
        eq_pre=eq+delta
        corrected=eq_pre.clamp(-32768,32767)
        raw=rx.raw[pair,corrected.long()+32768]
        pre=torch.floor((raw.double()*w+2048)/4096)
        int8=pre.clamp(-128,127)
        classical=int8.clamp(-32,31)
        soft=rx(x,True,torch.tensor(True,device='cuda'))
        endpoint=(code[idx]==cfg['low'])|(code[idx]==cfg['high']) if cfg['kind']!='legacy' else delta.abs()==2458
        total['lanes']+=eq.numel()
        for k,v in [('address_clipped',(y<-512)|(y>511)),('activation_clipped',clamp[idx]),
                    ('activation_at_endpoint',endpoint),('delta_zero',delta==0),
                    ('eq_add_clipped',(eq_pre<-32768)|(eq_pre>32767)),
                    ('baseline_int8_clipped',(pre<-128)|(pre>127)),
                    ('plane_only_signed6_endpoint',(classical==-32)|(classical==31)),
                    ('both_on_signed6_endpoint',(soft==-32)|(soft==31))]:
            total[k]+=int(v.sum())
        total['delta_abs_sum']+=int(delta.abs().sum())
    return total

def controls(rx,decoder,train,val,cfg,out,tag):
    result={}
    for split,ds in [('train',train),('validation',val)]:
        result[split]=dict(score=score_fast(rx,decoder,ds),saturation=saturation(rx,ds,cfg))
        print('control',tag,split,summary(result[split]['score']),result[split]['saturation'],flush=True)
    dump(out/f'{tag}.json',result)
    return result

def score_plane(rx,decoder,ds):
    return score_fast(rx,decoder,ds,modes=PLANE_MODES)

def calibrate(net,model,decoder,train,mod,out):
    trp=probe(train,SEED+mod)
    results=[]
    for cfg in CONFIGS[1:]:
        rx=model_rx(net,model,cfg)
        scores=summary(score_plane(rx,decoder,trp))
        results.append(dict(config=cfg,probe=scores))
        print('calibration_probe',mod,cfg['name'],scores,flush=True)
    # Select a family member with training only: full train comparison for
    # the best two probe configurations; never consult validation here.
    chosen=[CONFIGS[0]]
    for family in ('hardclip','qtanh'):
        group=[r for r in results if r['config']['kind']==family]
        candidates=sorted(group,key=lambda r:(rank(r['probe']),r['config']['name']))[:2]
        for r in candidates:
            rx=model_rx(net,model,r['config'])
            s=score_plane(rx,decoder,train)
            r['full_train']=summary(s)
            print('calibration_full',mod,r['config']['name'],r['full_train'],flush=True)
        selected=min(candidates,key=lambda r:(rank(r['full_train']),r['config']['name']))
        chosen.append(selected['config'])
    dump(out/'calibration.json',dict(trials=results,selected=chosen,split='train'))
    return chosen

def write_variant(out,cfg,rx,model,header,trunk,aux,meta,mod,base):
    out.mkdir()
    program=rx.export(aux,meta['multihead']['affine_base'][mod])
    assert program==model, 'only plane affine parameters may change'
    plane=out/'joint_plane.kbd'
    write_kbd(plane,header,trunk,aux)
    # Keep legacy sidecar layout but explicitly name activation and artifact.
    save_plane_metadata(plane,base/'joint_plane.kbd',meta,SEED+mod)
    md=read(plane.with_suffix('.json'))
    codes,output,_=activation(cfg)
    fmt='plane_activation_s16.hex'
    (out/fmt).write_text(''.join(f'{int(v)&65535:04x}\n' for v in output))
    md['finaliser']=dict(md['finaliser'],activation=cfg,rom=fmt,output='signed16 Q2.13',
                        requires_matching_activation_bitstream=cfg['kind']!='legacy')
    dump(plane.with_suffix('.json'),md)
    if cfg['kind']!='legacy':
        (out/'plane_activation_s8.hex').write_text(''.join(f'{int(v)&255:02x}\n' for v in codes))
    dump(out/f'mod{mod}.json',program)
    # Verify numerical ABI including any compatible ROM-init build.
    _,t2,a2=read_kbd(plane)
    reloaded=model_rx(Network(t2,a2),program,cfg)
    assert torch.equal(rx.affine(),reloaded.affine())
    assert torch.equal(rx.tables(),reloaded.tables())
    restored=np.array([int(s,16) for s in (out/fmt).read_text().splitlines()],dtype=np.uint16).view(np.int16)
    np.testing.assert_array_equal(restored,output)
    return reloaded

def run(args):
    torch.manual_seed(SEED+args.mod)
    mod=args.mod
    out=args.out/f'mod{mod}'
    out.mkdir(parents=True,exist_ok=False)
    rows=ledger(args.campaign)
    plane=args.initial/'joint_plane.kbd'
    _,trunk,aux=read_kbd(plane)
    net=Network(trunk,aux)
    meta=read(plane.with_suffix('.json'))
    hdr2,trunk2,aux2=read_kbd(args.tuned/'joint_plane.kbd')
    assert trunk==trunk2
    meta2=read(args.tuned/'joint_plane.json')
    tuned=Network(trunk2,aux2)
    oldmodel=read(args.initial/f'mod{mod}.json')
    tunedmodel=read(args.tuned/f'mod{mod}.json')
    train=load(args.campaign,rows,plane,meta['v3'],mod,'train',args.workers)
    val=load(args.campaign,rows,plane,meta['v3'],mod,'val',args.workers)
    dump(out/'inputs.json',dict(seed=SEED+mod,train=train[2],validation=val[2],
         prior_test_already_observed=True,test_opened=False,
         source={str(p):digest(p) for root in (args.initial,args.tuned) for p in root.glob('*') if p.is_file()}))
    decoder=FPGADecoder(6,20).cuda()
    selected_configs=calibrate(tuned,tunedmodel,decoder,train,mod,out)
    control_results={}
    for label,n,model in [('incumbent',net,oldmodel),('tuned',tuned,tunedmodel)]:
        for cfg in selected_configs:
            tag=f'{label}_{cfg["name"]}'
            control_results[tag]=controls(model_rx(n,model,cfg),decoder,train,val,cfg,out,tag)
    trp=probe(train,SEED+mod)
    vap=probe(val,SEED+mod+100)
    final=[]
    for cfg in selected_configs:
        rx=model_rx(tuned,tunedmodel,cfg)
        rx.w.requires_grad_(False);rx.b.requires_grad_(False)
        opt=torch.optim.Adam([rx.ab],lr=.05)
        gen=torch.Generator(device='cuda').manual_seed(SEED+mod)
        candidates=[]
        tag=cfg['name']
        for step in range(max(STEPS)+1):
            if step in STEPS:
                probes={}
                for split,ds in [('train',trp),('validation',vap)]:
                    r=score_plane(rx,decoder,ds)
                    probes[split]=summary(r)
                    entries=[]
                    for m,(p,n) in enumerate(PLANE_MODES):
                        for v in r:
                            entries.append(dict(mod=mod,activation=tag,step=step,split=split,plane=int(p),neural=int(n),
                                capture=v['capture'],link=v['link'],receiver=v['receiver'],blocks=v['blocks'],errors=v['errors'][m],
                                loss_sum=v['loss_sum'][m],objective_temperature=4.))
                    append_csv(out/'curves.csv',entries)
                candidates.append((rank(probes['validation']),step,copy.deepcopy(rx.state_dict())))
                print('refit_probe',mod,tag,step,probes,flush=True)
            if step==max(STEPS):break
            ids=torch.randint(len(train[0]),(64,),device='cuda',generator=gen)
            x,y=train[0][ids],train[1][ids]
            mask=torch.randperm(len(x),device='cuda',generator=gen)[:,None]%2==0
            loss=smooth_block_loss(decoder(rx(x,True,mask),ste=True)[0],y.float())
            opt.zero_grad();loss.backward()
            torch.nn.utils.clip_grad_norm_([rx.ab],2.,error_if_nonfinite=True)
            opt.step()
        fixed=control_results[f'tuned_{tag}']['validation']['score']
        fixed_sum=summary(fixed)
        finalists=[(rank(fixed_sum),0,candidates[0][2],fixed_sum)]
        ranked=sorted([c for c in candidates if c[1]>0],key=lambda x:(x[0],x[1]))[:2]
        if ranked[0][1]!=max(STEPS) and ranked[-1][1]!=max(STEPS):
            ranked.append(candidates[-1])
        for _,step,state in ranked:
            rx.load_state_dict(state)
            result=score_fast(rx,decoder,val)
            s=summary(result)
            dump(out/f'{tag}_step{step}_val.json',result)
            finalists.append((rank(s),step,state,s))
            print('refit_full',mod,tag,step,s,flush=True)
        _,step,state,s=min(finalists,key=lambda r:(r[0],r[1]))
        rx.load_state_dict(state)
        results=controls(rx,decoder,train,val,cfg,out,f'refit_{tag}')
        variant=out/f'variant_{tag}'
        exported=write_variant(variant,cfg,rx,tunedmodel,hdr2,trunk2,aux2.copy(),meta2,mod,args.tuned)
        with torch.no_grad():
            for p,n in MODES:
                neural=torch.tensor(n,device='cuda')
                assert torch.equal(rx(vap[0],p,neural),exported(vap[0],p,neural))
        dump(variant/'variant.json',dict(config=cfg,mod=mod,selected_step=step,
            experimental=True,test_opened=False,exact_forward_parity=True,
            hardware_requirements='original ROM only' if cfg['kind']=='legacy' else
            'new build: parameterized hardclip/quantized tanh RTL or matching s16 replacement ROM; not loadable in existing KBD',
            validation=s,finalists=[dict(step=f[1],summary=f[3]) for f in finalists]))
        files=sorted(variant.iterdir())
        (variant/'SHA256SUMS').write_text(''.join(f'{digest(p)}  {p.name}\n' for p in files))
        final.append(dict(config=cfg,step=step,validation=s,
            train=summary(results['train']['score']),sat_train=results['train']['saturation'],
            sat_validation=results['validation']['saturation'],variant=variant.name))
        print('selected',mod,tag,step,s,flush=True)
    dump(out/'summary.json',dict(mod=mod,configs=selected_configs,refits=final,test_opened=False))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('campaign',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--mod',type=int,choices=range(3),required=True)
    p.add_argument('--initial',type=Path,default=PLUTO/'nn/models/bidirectional_waterfall')
    p.add_argument('--tuned',type=Path,required=True)
    p.add_argument('--workers',type=int,default=6)
    run(p.parse_args())
