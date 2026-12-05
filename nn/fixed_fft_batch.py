"""Vectorized integer FFT matching fft_golden.fft_mem_fixed exactly."""
from functools import lru_cache
import numpy as np
from fft_golden import tw, bitrev


@lru_cache(None)
def indices(n):
    stages=[]
    for s in range(n.bit_length()-1):
        span=n>>(s+1);i=np.arange(n);i=i[(i&span)==0]
        t=(i&(span-1))<<s
        stages.append((i,i+span,t,np.asarray(tw(n),np.int64)[t]))
    return stages, np.array([bitrev(i,n.bit_length()-1) for i in range(n)])


def fft_natural(adc, shifts=(1,1,1,1,0,0,0,0,0,0), width=18, in_shift=2):
    v=np.asarray(adc,dtype=np.int64).copy();n=v.shape[-2]
    if len(shifts)!=n.bit_length()-1:raise ValueError('wrong shift schedule')
    low,high=-(1<<(width-1)),(1<<(width-1))-1
    v=np.clip(v<<in_shift,low,high)
    stages,reverse=indices(n)
    for shift,(i,k,t,w) in zip(shifts,stages):
        a=v[...,i,:].copy();b=v[...,k,:].copy();d=a-b
        v[...,i,:]=np.clip((a+b+(1<<(shift-1) if shift else 0))>>shift,low,high)
        product=np.stack((d[...,0]*w[:,0]-d[...,1]*w[:,1],d[...,0]*w[:,1]+d[...,1]*w[:,0]),axis=-1)
        q=(product+(1<<(14+shift)))>>(15+shift)
        q[...,t==0,:]=(d[...,t==0,:]+(1<<(shift-1) if shift else 0))>>shift
        v[...,k,:]=np.clip(q,low,high)
    return v[...,reverse,:]
