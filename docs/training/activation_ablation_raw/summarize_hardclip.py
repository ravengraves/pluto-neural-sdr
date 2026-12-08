"""Summarize recorded train/validation ablations; build experimental combined image."""
import csv
import hashlib
import json
from collections import defaultdict
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'host'),str(ROOT/'nn')]
from kbd_image import read_kbd,write_kbd
from neural_llr import compile_program,pack_rows
import numpy as np

def read(p):
    return json.loads(p.read_text())

def write(p,obj):
    p.write_text(json.dumps(obj,indent=2)+'\n')

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def rank(result):
    v=result['validation']['errors']
    return v[-1],sum(v[:-1]),result['step']

def aggregate(paths,out):
    result=defaultdict(lambda:[0,0,0.])
    for branch,path in paths:
        for r in csv.DictReader(path.open()):
            key=(branch,int(r['mod']),r['activation'],r['trial'],int(r['seed']),int(r['step']),
                 r['split'],int(r['plane']),int(r['neural']))
            v=result[key];v[0]+=int(r['blocks']);v[1]+=int(r['errors']);v[2]+=float(r['loss_sum'])
    fields=['branch','mod','activation','trial','seed','step','split','plane','neural','blocks','errors','loss_sum','mean_loss','bler']
    with out.open('w',newline='') as f:
        w=csv.writer(f);w.writerow(fields)
        for key,(n,e,l) in sorted(result.items()):
            assert n==1536, (key,n)
            w.writerow([*key,n,e,l,l/n,e/n])

def main():
    base=ROOT/'docs/training/three_radio_tuning_raw/frozen'
    controls=HERE/'activation_controls'
    branches={'affine':HERE/'optimizer_affine','joint':HERE/'optimizer_joint'}
    metadata=read(base/'joint_plane.json')
    header,trunk,aux=read_kbd(base/'joint_plane.kbd')
    summary=[]
    dest=HERE/'experimental_hardclip_candidate'
    dest.mkdir(exist_ok=True)
    pathpairs=[]
    for mod in range(3):
        moddir=f'mod{mod}'
        control=controls/moddir
        ablation=read(control/'summary.json')
        aff=read(branches['affine']/moddir/'summary.json')
        contenders=[('affine',aff)]
        if mod<2:
            contenders.append(('joint',read(branches['joint']/moddir/'summary.json')))
        branch,best=min(contenders,key=lambda z:rank(z[1]['winner']))
        for c,_ in contenders:
            pathpairs.append((c,branches[c]/moddir/'curves.csv'))
        # Seed 1 validation selects; independent repeat is reported only,
        # not used to cherry-pick a preferred seed or replace candidate.
        winner=best['winner'];repeat=best['repeat']
        ref=read(control/'tuned_legacy16.json')
        incumbent=read(control/'incumbent_legacy16.json')
        simple=next(x for x in ablation['refits'] if x['config']['kind']=='hardclip')
        fixed=next(x for x in aff['results'] if x['schedule']['name']=='fixed005_b64_T4')
        variant=branches[branch]/moddir/'variant'
        cfg=best['config']
        cfg_card=read(variant/'variant.json')
        assert cfg_card['config']==cfg and cfg_card['exact_forward_parity']
        for l in (variant/'SHA256SUMS').read_text().splitlines():
            h,n=l.split();assert digest(variant/n)==h
        assert cfg['kind']=='hardclip' and cfg['out_shift']==4
        assert cfg['low']==-128 and cfg['high']==127
        _,rows,a=read_kbd(variant/'joint_plane.kbd')
        assert rows==trunk
        start=metadata['multihead']['affine_base'][mod]
        for addr in range(start,start+256):aux[addr]=a[addr]
        program=read(variant/f'mod{mod}.json')
        previous=read(base/f'mod{mod}.json')
        lut=compile_program(program)
        oldlut=compile_program(previous)
        packed=pack_rows(program).reshape(4,256)
        unpack=np.stack([((packed>>(6*i))&63).astype(np.int8) for i in range(mod+1)])
        unpack=np.where(unpack>=32,unpack-64,unpack)
        np.testing.assert_array_equal(unpack,lut)
        (dest/f'mod{mod}.json').write_bytes((variant/f'mod{mod}.json').read_bytes())
        # A source candidate's hardclip code is validated at all addresses by
        # the Verilator test; the full signed16 output is included for audit.
        for width in (8,16):
            (dest/f'plane_mod{mod}_s{width}.hex').write_bytes((variant/f'plane_activation_s{width}.hex').read_bytes())
        arch=dict(threshold_changes=int(np.count_nonzero(np.array(program['layers'][0]['thresholds'])!=np.array(previous['layers'][0]['thresholds']))),
            head_weight_changes=int(np.count_nonzero(np.array(program['layers'][1]['weights'])!=np.array(previous['layers'][1]['weights']))),
            head_bias_changes=int(np.count_nonzero(np.array(program['layers'][1]['bias'])!=np.array(previous['layers'][1]['bias']))),
            changed_lut_addresses=int(np.count_nonzero(lut!=oldlut)),lut_addresses=int(lut.size),packed_roundtrip=True)
        x=np.arange(256,dtype=np.uint8).view(np.int8).clip(-32,31)
        arch['exact_identity']=bool(np.all(lut==x))
        summary.append(dict(mod=mod,config=cfg,selected_branch=branch,schedule=winner['schedule'],
            seed=winner['seed'],repeat_seed=repeat['seed'],selected_step=winner['step'],repeat_step=repeat['step'],
            train=winner['train'],validation=winner['validation'],repeat_train=repeat['train'],repeat_validation=repeat['validation'],
            sat_train=winner['sat_train'],sat_validation=winner['sat_validation'],
            prior_incumbent_validation_errors=np.sum([r['errors'] for r in incumbent['validation']['score']],axis=0).tolist(),
            frozen_tanh_validation_errors=np.sum([r['errors'] for r in ref['validation']['score']],axis=0).tolist(),
            simple_fixed64= simple,
            fixed128= fixed,
            affine_only_best=aff['winner'],
            joint_best=next((r['winner'] for c,r in contenders if c=='joint'),None),
            learned_parameters=arch,
            probe_seed=20261209+mod,validation_probe_seed=20261209+mod+100,
            test_opened=False))
    write(HERE/'hardclip_summary.json',dict(modes=['off','llr','plane','both'],
          note='Exploratory train/validation only. No fresh test; prior frozen model unchanged.',
          mods=summary))
    aggregate(pathpairs,HERE/'hardclip_curves.csv')
    plane=dest/'joint_plane.kbd'
    write_kbd(plane,header,trunk,aux)
    metadata['image']=plane.name
    metadata['image_sha1']=hashlib.sha1(plane.read_bytes()).hexdigest()
    metadata['source_sha256']=digest(base/'joint_plane.kbd')
    metadata['finaliser']=dict(metadata['finaliser'],rom=None,activation='signed8 hard clipping',
         input_shift_by_mod=[x['config']['input_shift'] for x in summary],output_shift=4,
         clamp_code=[-128,127],requires_matching_activation_bitstream=True)
    write(dest/'joint_plane.json',metadata)
    write(dest/'EXPERIMENT.json',dict(test_opened=False,compatible_with_legacy_firmware=False,
        requirements='Apply optional hardclip wrapper patch, build matching RTL and measure before deployment. Existing TANH_FILE bitstream cannot load activation code from KBD.',
        per_mod_input_shift=[x['config']['input_shift'] for x in summary],output_shift=4,
        source_frozen_sha256=digest(base/'joint_plane.kbd'),selection=[dict(mod=x['mod'],branch=x['selected_branch'],schedule=x['schedule'],seed=x['seed'],step=x['selected_step']) for x in summary]))
    # Confirm combined affine slices exactly match each per-mod variant.
    _,r2,a2=read_kbd(plane);assert r2==trunk
    for x in summary:
        m=x['mod'];src=branches[x['selected_branch']]/f'mod{m}/variant'
        _,_,a=read_kbd(src/'joint_plane.kbd')
        start=metadata['multihead']['affine_base'][m]
        assert all(a2[i]==a[i] for i in range(start,start+256))
        assert digest(src/f'mod{m}.json')==digest(dest/f'mod{m}.json')
    (dest/'SHA256SUMS').write_text(''.join(f'{digest(p)}  {p.name}\n' for p in sorted(dest.iterdir()) if p.name!='SHA256SUMS'))
    # Compact all configurations' validation counts for transcribing tables.
    with (HERE/'hardclip_summary.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['mod','family','trial','seed','step','blocks','train_both_errors','val_both_errors','mean_train_T4','mean_val_T4'])
        for x in summary:
            m=x['mod']
            for branch in ('affine','joint'):
                p=branches[branch]/f'mod{m}/summary.json'
                if not p.exists():continue
                d=read(p)
                for r in d['results']+[d['repeat']]:
                    t,v=r['train'],r['validation']
                    w.writerow([m,branch,r['schedule']['name'],r['seed'],r['step'],v['blocks'],t['errors'][-1],
                                v['errors'][-1],t['loss_sum'][-1]/t['blocks'],v['loss_sum'][-1]/v['blocks']])

if __name__=='__main__':
    main()
