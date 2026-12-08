#!/usr/bin/env python3
"""Incrementally extract complete actual-calibration captures into coded blocks.

Only SHA-verified entries appended to capture_manifest.json are processed.
Never applies post-hoc capture noise normalization. Splits are whole runs with
train/validation/test represented uniformly inside each radio session.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
from pathlib import Path
import sys
import time
import zipfile

import h5py
import numpy as np

from bler_runtime import make_features
from demapper import raw_llr
import dec_loss
import physical_tdd_dataset
import real_dec_eval as R


def prepare_one(job):
    root,item,max_frames,*configuration=job
    options=configuration[0] if configuration else {}
    cache_version=6 if options.get('cfo_smoothing',False) else 3
    output=root/'frames_fpga'/(item['id']+'.h5')
    cache=root/'blocks_fpga'/(item['id']+'.npz')
    if cache.exists():
        try:
            with np.load(cache) as previous:
                if int(previous.get('cache_schema_version',0)) >= cache_version and int(previous.get('warmup_frames',0)) == options.get('warmup_frames',0):
                    return item['id']
        except (OSError,ValueError,EOFError,zipfile.BadZipFile):
            pass
    raw=root/'raw'/(item['id']+'.h5')
    assert hashlib.sha256(raw.read_bytes()).hexdigest()==item['sha256'], 'raw SHA mismatch'
    current=False
    if output.exists():
        with h5py.File(output) as previous:
            current=int(previous.attrs.get('extract_schema',0))>=6 and int(previous.attrs.get('warmup_frames',0))==options.get('warmup_frames',0)
    if not current or not Path(str(output)+'.json').exists() or json.loads(Path(str(output)+'.json').read_text())['accepted'] < 8:
        physical_tdd_dataset.extract(raw,output,max_frames,first_symbol=1,nr_only=True,cfo_smoothing=options.get('cfo_smoothing',False),warmup_frames=options.get('warmup_frames',0))
    with h5py.File(output) as h:
        assert not h.attrs.get('noise_calibration'), 'posthoc calibration forbidden'
        mod=int(h.attrs['mod']);eblk=int(h.attrs['eblk']);nb=dec_loss.NBITS[mod]
        assert eblk==20 and int(h.attrs['rx_shift'])==4
        nominal=int(h.attrs['reg_w_scale'])&65535
        sigma=int(h.attrs['reg_sigma2'])
        feature=make_features(h.attrs['feature_noise'],h.attrs['feature_signal'],sigma,nominal,mod)
        seed=int(h.attrs['seed']);payload=R.payload_for(seed)
        raws,powers,info,frame_ids,frame_mse=[],[],[],[],[]
        for key in sorted(h['frames'],key=int):
            fr=h['frames'][key];g=fr['symbols']
            assert np.array_equal(g['sym'][:],np.arange(1,14))
            known_mask=g['pilot'][:]==0
            mask=g['pilot'][:]!=1
            eq=g['eq'][:];channel=g['h_est'][:].astype(np.int64)
            h2=(channel[...,0]**2+channel[...,1]**2)>>18
            expected_w=np.minimum(65535,(h2*nominal)>>8)
            assert np.array_equal(g['w'][:],expected_w), 'weight mismatch against captured calibration'
            frame_mse.append(float(np.mean(np.sum((eq[known_mask].astype(float)-g['x'][:][known_mask])**2,axis=-1))/8192**2))
            raw_llrs=raw_llr(mod,eq)[mask].reshape(-1)
            bit_power=np.broadcast_to(h2[...,None],(*h2.shape,nb))[mask].reshape(-1)
            target_bits=dec_loss.tx_bits(mod,g['x'][:]/8192.)[...,:nb//2].transpose(0,1,3,2)[known_mask].reshape(-1)
            blocks=len(raw_llrs)//(64*eblk)
            start=int(fr.attrs['start_seg'])
            for block in range(blocks):
                position=start+R.SEG*block
                segment=bytes(payload[(position+i)%len(payload)] for i in range(R.SEG))
                truth=R.segment_bits(segment)
                coded=R.nr_ldpc.encode(truth,2,64)[:64*eblk]
                labelled=target_bits[block*64*eblk:(block+1)*64*eblk]
                assert len(labelled)>0 and np.array_equal(coded[:len(labelled)],labelled), 'coded block alignment mismatch'
                info.append(truth)
            raws.append(raw_llrs[:blocks*64*eblk].reshape(blocks,64*eblk))
            powers.append(bit_power[:blocks*64*eblk].reshape(blocks,64*eblk))
            frame_ids.extend([int(key)]*blocks)
        temporary=cache.with_name(cache.stem+'.partial.npz')
        np.savez_compressed(temporary,cache_schema_version=cache_version,cfo_smoothing=int(options.get('cfo_smoothing',False)),warmup_frames=options.get('warmup_frames',0),raw=np.concatenate(raws).astype(np.int32),power=np.concatenate(powers).astype(np.int32),
                            target=np.asarray(info,np.uint8),feature=feature,nominal_wscale=nominal,sigma2=sigma,
                            frame=np.asarray(frame_ids,np.int32),frame_mse=np.asarray(frame_mse),mod=mod,eblk=eblk,seed=seed,session=item['session'],split=item['split'],
                            **({'correction':item['correction']} if 'correction' in item else {}))
        temporary.replace(cache)
    return item['id']


def prepare_checked(job):
    try:
        result=prepare_one(job)
        rejected=job[0]/'quality_rejections'/(job[1]['id']+'.json')
        rejected.unlink(missing_ok=True)
        return result
    except ValueError as error:
        if 'insufficient independently labelled frames' not in str(error) and 'capture failed continuity checks' not in str(error):
            raise
        root,item=job[:2]
        (root/'blocks_fpga'/(item['id']+'.npz')).unlink(missing_ok=True)
        path=root/'quality_rejections'/(item['id']+'.json')
        path.parent.mkdir(exist_ok=True)
        path.write_text(json.dumps(dict(id=item['id'],reason=str(error)),indent=2)+'\n')
        return 'UNLABELLED '+item['id']


def verify_plan(plan):
    seeds=set();ids=set();bins={}
    for item in plan:
        assert item['id'] not in ids;ids.add(item['id'])
        for seed in [item['seed'],item['seed']+1]:
            assert seed not in seeds,'payload seed crosses runs';seeds.add(seed)
        key=(item['session'],item['mod'],item['tx_gain'],item.get('correction', 'off'))
        bins.setdefault(key,[]).append(item['split'])
    assert all(sorted(splits)==['test','train','val'] for splits in bins.values()),'splits not uniform within session/mod/power'


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data',type=Path,required=True)
    p.add_argument('--workers',type=int,default=6)
    p.add_argument('--max-frames',type=int,default=48)
    p.add_argument('--rebuild-cache',action='store_true',help='recheck cache schema and extraction settings for every manifest entry')
    p.add_argument('--allow-unlabelled',action='store_true',help='retain failed-label captures with explicit quality reports; never invent targets')
    p.add_argument('--watch',action='store_true')
    p.add_argument('--cfo-smoothing',action='store_true')
    p.add_argument('--warmup-frames',type=int,default=0)
    a=p.parse_args()
    if a.rebuild_cache and a.watch:p.error('--rebuild-cache cannot be combined with --watch')
    for name in ['frames_fpga','blocks_fpga']:(a.data/name).mkdir(parents=True,exist_ok=True)
    plan=json.loads((a.data/'capture_plan.json').read_text());verify_plan(plan)
    while True:
        try:
            manifest=json.loads((a.data/'capture_manifest.json').read_text()) if (a.data/'capture_manifest.json').exists() else []
        except json.JSONDecodeError:
            time.sleep(1)
            continue
        pending=[item for item in manifest if a.rebuild_cache or (not (a.data/'blocks_fpga'/(item['id']+'.npz')).exists() and not (a.allow_unlabelled and (a.data/'quality_rejections'/(item['id']+'.json')).exists()))]
        with ProcessPoolExecutor(a.workers) as pool:
            for capture in pool.map(prepare_checked if a.allow_unlabelled else prepare_one,[(a.data,item,a.max_frames,dict(cfo_smoothing=a.cfo_smoothing,warmup_frames=a.warmup_frames)) for item in pending]):
                print('prepared',capture,flush=True)
        complete=sum((a.data/'blocks_fpga'/(item['id']+'.npz')).exists() or (a.allow_unlabelled and (a.data/'quality_rejections'/(item['id']+'.json')).exists()) for item in plan)
        if not a.watch or complete==len(plan):
            print(f'complete {complete}/{len(plan)}',flush=True);break
        time.sleep(10)
