"""Batched, differentiable, bit-exact forward model of the shipped LDPC decoder.

BG2/Z64, signed6 channel, signed8 posterior, cap31 normalized-minsum,
layered updates, read-time syndrome stop and fixed-point stop. The optional STE
changes gradients only; every forward integer is the same as hardware. Decode
actual codewords rather than coset-folded signs: asymmetric saturation matters.
"""
from pathlib import Path
import sys

import numpy as np
import torch
from torch import nn
import torch.nn.functional as F

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'sim/golden'))
from ldpc_dec_golden import edges_by_layer


def floor_ste(value, ste):
    rounded = torch.floor(value)
    return value + (rounded-value).detach() if ste else rounded


def clip_ste(value, low, high, ste):
    clipped = torch.clamp(value, low, high)
    return value + (clipped-value).detach() if ste else clipped


class FPGADecoder(nn.Module):
    def __init__(self, iterations=6, e_blocks=20):
        super().__init__()
        if not 1 <= iterations <= 31 or not 1 <= e_blocks <= 50:
            raise ValueError('invalid decoder iteration/rate matching setting')
        self.iterations = iterations
        self.e_blocks = e_blocks
        self.n_layers = min(42, max(4, e_blocks-8))
        self.layers = edges_by_layer()[:self.n_layers]
        for layer_index, layer in enumerate(self.layers):
            indices = np.stack([j*64+(np.arange(64)+shift)%64 for j,shift in layer]).reshape(-1)
            self.register_buffer(f'index_{layer_index}', torch.as_tensor(indices,dtype=torch.long))

    def forward(self, llr, ste=False):
        """llr[B,64*e_blocks] -> (posterior[B,640], iterations, syndrome, fixed).

        Posterior signs are the actual output bits. Input clipping, all check
        messages, and posterior saturation have exact hardware forward values.
        """
        if llr.ndim != 2 or llr.shape[1] != self.e_blocks*64:
            raise ValueError('expected complete rate-matched LDPC blocks')
        llr = clip_ste(floor_ste(llr+.5,ste),-32,31,ste)
        batch = llr.shape[0]
        q = F.pad(llr,(128,3328-128-llr.shape[1]))
        messages = [llr.new_zeros((batch,len(layer),64)) for layer in self.layers]
        active = torch.ones(batch,dtype=torch.bool,device=llr.device)
        count = torch.zeros(batch,dtype=torch.int64,device=llr.device)
        converged = torch.zeros_like(active)
        fixed = torch.zeros_like(active)
        for iteration in range(self.iterations):
            all_sat = torch.ones_like(active)
            changed = torch.zeros_like(active)
            for li,layer in enumerate(self.layers):
                index = getattr(self,f'index_{li}')
                qs = q[:,index].reshape(batch,len(layer),64)
                old = messages[li]
                t = qs-old
                all_sat = all_sat & ~((qs.detach()<0).sum(dim=1)%2).bool().any(dim=-1)
                signs = t.detach()<0
                magnitude = clip_ste(torch.abs(t),0,31,ste)
                magnitude = floor_ste((magnitude+floor_ste(magnitude/2,ste))/2,ste)
                first,index_min = magnitude.min(dim=1)
                edge = torch.arange(len(layer),device=llr.device).view(1,-1,1)
                is_first = edge==index_min[:,None,:]
                second = torch.where(is_first,torch.full_like(magnitude,float('inf')),magnitude).amin(dim=1)
                mins = torch.where(is_first,second[:,None,:],first[:,None,:])
                neg = ((signs.sum(dim=1)%2)[:,None,:] != signs)
                update = torch.where(neg,-mins,mins)
                changed = changed | (update.detach()!=old.detach()).flatten(1).any(dim=1)
                messages[li] = torch.where(active[:,None,None],update,old)
                new_q = clip_ste(t+update,-128,127,ste)
                new_q = torch.where(active[:,None,None],new_q,qs)
                q = q.scatter(1,index[None,:].expand(batch,-1),new_q.flatten(1))
            count = torch.where(active,torch.full_like(count,iteration+1),count)
            converged = converged | (active & all_sat)
            fixed = fixed | (active & ~changed)
            active = active & ~all_sat & changed
            if not bool(active.any()):
                break
        return q[:,:640],count,converged,fixed


def smooth_block_loss(posterior, target, temperature=4.):
    """Decoder-aware upper-bound-style smooth block error surrogate.

    log(1+sum_bits exp(-correct_sign*posterior/T)) emphasizes the weakest
    decoded information bits in each block. This is not literal discrete BLER;
    validation and evaluation always count exact decoded errors separately.
    """
    margin = posterior*(1-2*target)
    return F.softplus(torch.logsumexp(-margin/temperature,dim=-1)).mean()


def crc_accept(bits, energy=None):
    """FPGA deframer CRC8/07 + nonzero-payload/channel checks, vectorized."""
    bits = np.asarray(bits,dtype=np.uint8)
    data = np.packbits(bits,axis=-1)
    crc = np.zeros(len(data),dtype=np.uint8)
    for byte in data[:,:79].T:
        crc ^= byte
        for _ in range(8):
            crc = ((crc.astype(np.uint16)<<1)^np.where(crc&128,7,0)).astype(np.uint8)
    accept = (crc==data[:,79]) & data[:,:79].any(axis=1)
    if energy is not None:
        accept &= np.asarray(energy,dtype=bool)
    return accept
