"""Generate a few golden *training* capture frames for exact RTL replay."""
import sys
from pathlib import Path
import argparse, json, hashlib, struct
import numpy as np
import h5py
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--experiment', type=Path, required=True,
                    help='Frozen richer-input training experiment with its original replay dependencies')
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--models', type=Path, default=Path(__file__).resolve().parents[2] / 'nn/models/compact_history')
args = parser.parse_args()
E = args.experiment.resolve()
sys.path.insert(0,str(E))
from rich_bnn import D,ledger,HASH,feature_frame,rotv,iv,smooth_int,calc
from chan_eq_golden import sincos
from verify_rich import ref
O=args.output.resolve();O.mkdir(parents=True,exist_ok=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def put(path,values,width):
    mask=(1<<width)-1
    path.write_text(''.join(f'{int(x)&mask:0{(width+3)//4}x}\n' for x in values))
def pack(values,widths):
    v=0
    for item,width in zip(values,widths):v=(v<<width)|(int(item)&((1<<width)-1))
    return v
for mod in range(3):
    row=next(x for x in ledger(D) if x['mod']==mod and x['split']=='train')
    name=row['id'];f=D/'frames_fpga'/(name+'.h5');c=D/'blocks_fpga'/(name+'.npz')
    for path in (f,c,D/'raw'/(name+'.h5')):assert sha(path)==HASH[str(path.relative_to(D))]
    with h5py.File(f) as h,np.load(c) as z:
        key=sorted(h['frames'],key=int)[0];g=h['frames'][key]['symbols']
        tab,hest,drift,age,sym=(g[k][:].astype(np.int64) for k in ('table','h_est','drift','age','sym'))
        sigma=int(z['sigma2']);ws=int(z['nominal_wscale'])
        lanes=2*(mod+1);xp=feature_frame(g,sigma,ws,mod)
        program=json.loads((E/f'mod{mod}_history_compact.json').read_text())
        out=ref(xp.transpose(0,2,1).reshape(-1,17),program).reshape(-1,lanes)
        # Exact history golden, with original raw H interpolation parity.
        d=np.zeros((208,2),np.int64);valid=np.zeros(208,np.int64)
        rows=[];controls=[];sm_all=[];feat_all=[]
        for i,l in enumerate(sym):
            cls=np.arange(208)%4;refresh=cls==l%4
            previous=drift[i-1] if i else 0
            if i>=4:
                old=tab[i-1,refresh];new=tab[i,refresh]
                d[refresh]=(rotv(old,4*previous)-new+1)>>1;valid[refresh]=1
            # Initial age truncation matches the sync-TS baseline.
            rotated=rotv(d,drift[i]*age[i,cls]);rotated[age[i,cls]==0]=d[age[i,cls]==0]
            base=hest[i,::3]
            assert np.array_equal(iv(base),hest[i])
            adj=(base+rotated).clip(-131072,131071)
            sm=smooth_int(adj,'shift')
            nb=(np.concatenate([rotated[:1],rotated[:-1]])+np.concatenate([rotated[1:],rotated[-1:]]))>>1
            sp=adj-sm
            mag=(sm*sm).sum(-1)
            _,e=np.frexp(mag.astype(np.float64));shift=np.maximum(e-9,0)
            rho=np.stack([((rotated*sm).sum(-1)>>shift).clip(-1024,1023),((rotated[:,1]*sm[:,0]-rotated[:,0]*sm[:,1])>>shift).clip(-1024,1023)],-1)
            features=np.c_[rotated,nb,sp,np.zeros_like(rho),(l-cls)%4,valid]
            # Raw table writes together with previous old value and eligible pilot flag.
            for m in range(208):
                old=tab[i-1,m] if i else tab[i,m]
                rows.append(pack([*tab[i,m],*old,int(refresh[m] and i>0)],[18]*4+[1]))
                sm_all.append(pack(sm[m],[18,18]))
                feat_all.append(pack(features[m],[19]*6+[11,11,2,1]))
            r=[sincos(int(drift[i]*a)) for a in age[i]]
            ageword=sum(int(a)<<(2*j) for j,a in enumerate(age[i]))
            cosword=sum((int(x[0])&65535)<<(16*j) for j,x in enumerate(r))
            sinword=sum((int(x[1])&65535)<<(16*j) for j,x in enumerate(r))
            controls.append(pack([l,previous,ageword,cosword,sinword],[4,16,8,64,64]))
        pref=O/f'mod{mod}'
        put(pref.with_suffix('.history_in.hex'),rows,73)
        put(pref.with_suffix('.history_ctrl.hex'),controls,156)
        put(pref.with_suffix('.history_smooth.hex'),sm_all,36)
        put(pref.with_suffix('.history_feat.hex'),feat_all,139)
        # Rich engine raw feature vectors per complex tone + output LLRs.
        # Store signed full-width features without target labels.
        np.savez_compressed(pref.with_suffix('.npz'),raw_fft=g['y'][:],raw_table=tab,drift=drift,ages=age,
            original_eq=g['eq'][:],original_w=g['w'][:],pilot=g['pilot'][:],symbol=sym,
            features=xp.astype(np.int32),llr=out.astype(np.int8),sigma2=sigma,w_scale=ws)
        fft=g['y'][:].astype(np.int64)
        put(pref.with_suffix('.fft.hex'), (pack(v,[16,16]) for v in fft.reshape(-1,2)),32)
        put(pref.with_suffix('.eq.hex'), (pack(v,[16,16,16]) for v in zip(xp[:,0,0],xp[:,0,1],xp[:,2,0])),48)
        put(pref.with_suffix('.params.hex'), [sigma,ws,int(drift[0]) & 65535],32)
        put(pref.with_suffix('.llr.hex'), (sum((int(v)&63)<<(6*j) for j,v in enumerate(row)) for row in out),36)
        put(pref.with_suffix('.program.hex'), (v for v, in struct.iter_unpack('<I',(args.models/f'mod{mod}.rbd').read_bytes())),32)
        put(pref.with_suffix('.driftdw.hex'), (pack(v,[16,17]) for v in zip(xp[:,11,0],xp[:,16,0])),33)
        x=xp[:,:,:2].transpose(0,2,1).reshape(-1,17).astype(np.int64)
        q=((x[:,0]+64)>>7).clip(-128,127);o=((x[:,1]+64)>>7).clip(-128,127)
        same=((q>=0)==(o>=0)).astype(int)
        names=['eq','other','weight','pair','axis','delta_re','delta_im','neighbor_delta_re',
               'neighbor_delta_im','age','valid','drift','spatial_re','spatial_im','rho_re','rho_im','left_weight_delta']
        vals=dict(zip(names,x.T))
        vals.update(abs_axis=abs(q),abs_companion=abs(o),same_sign=same,rho_phase=x[:,15]*((2*same-1)*(1-2*x[:,4])))
        context=np.column_stack([vals[f['name']]>=t for f in program['context_features'] for t in f['thresholds']])
        packed=(context.astype(np.int64)*(1<<np.arange(context.shape[1],dtype=np.int64))).sum(1).reshape(-1,2)
        put(pref.with_suffix('.ctx.hex'), (pack(v,[51,51]) for v in packed),102)
        (O/f'mod{mod}.json').write_text(json.dumps(dict(capture=name,frame=key,split='train',tones=len(out),rows=len(rows),model_sha=sha(E/f'mod{mod}_history_compact.json'),input_sha=sha(f),source='rich_bnn.feature_frame + verify_rich.ref'),indent=2)+'\n')
        print(mod,name,len(out),len(rows),flush=True)
