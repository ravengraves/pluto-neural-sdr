"""Generate boundary and seeded random RBD1 vectors from unpacked trained weights."""
import argparse
import json
import random
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FIELDS = ['eq_re','eq_im','weight','delta_re','delta_im','neighbor_delta_re','neighbor_delta_im',
          'age','valid','drift','spatial_re','spatial_im','rho_re','rho_im','left_weight_delta']
LIMITS = [(-32768,32767)]*2 + [(0,65535)] + [(-131072,131072)]*4 + [(0,3),(0,1),(-32768,32767)] + [(-262143,262143)]*2 + [(-1024,1023)]*2 + [(-65535,65535)]


def infer(p, inputs):
    vals = dict(zip(FIELDS,inputs))
    iq = [max(-128,min(127,(x+64)//128)) for x in inputs[:2]]
    same = (iq[0] >= 0) == (iq[1] >= 0)
    b = sum(vals['weight']>=z for z in p['weight_thresholds'])
    lanes = 0
    for axis, q in enumerate(iq):
        vals.update(abs_axis=abs(q),abs_companion=abs(iq[1-axis]),axis=axis,same_sign=same,
                    rho_phase=vals['rho_im']*(1 if same else -1)*(1-2*axis))
        x = [1 if vals[group['name']]>=cut else -1 for group in p['context_features'] for cut in group['thresholds']]
        hidden = [1 if abs(q)>=cut else -1 for cut in p['axis_thresholds']]
        hidden += [1 if sum(a*w for a,w in zip(x,weights))>=cut else -1
                   for weights,cut in zip(p['binary_weights'],p['dot_thresholds'])]
        for pair in range(p['active_pairs']):
            h = p['head']
            raw = h['bias_s32'][pair][b]+sum(a*w for a,w in zip(hidden,h['weights_s8'][pair][b]))
            llr = (raw+(1<<(h['shift']-1)))>>h['shift']
            if pair==0:
                llr *= (q>0)-(q<0)
            lanes |= (max(-32,min(31,llr)) & 63) << (6*(pair*2+axis))
    return lanes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    rng=random.Random(20261210)
    models=ROOT/'nn/models/compact_history'
    for m in range(3):
        p=json.loads((models/f'mod{m}_history_compact.json').read_bytes())
        with (args.out/f'input{m}.txt').open('w') as f:
            for i in range(572):
                x=[rng.choice((lo,hi,-1,0,1)) if lo<0 else rng.choice((lo,hi)) for lo,hi in LIMITS]
                if i%3:
                    x=[rng.randint(max(lo,-1000),min(hi,1000)) for lo,hi in LIMITS]
                    x[:2]=[rng.randint(-20000,20000) for _ in range(2)]
                    x[2]=rng.randrange(20)
                if i%13==0:
                    x[i%2]=rng.choice((-65,-64,-63,0,63,64,65,-32768,32767))
                mask=rng.randrange(2)
                f.write(' '.join(map(str,[*x,mask]))+f' {infer(p,x):09x}\n')
        words=list(struct.iter_unpack('<I',(models/f'mod{m}.rbd').read_bytes()))
        (args.out/f'program{m}.hex').write_text(''.join(f'{w:08x}\n' for w, in words))


if __name__=='__main__':
    main()
