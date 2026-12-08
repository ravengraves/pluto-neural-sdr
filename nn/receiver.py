"""Fit exportable correction-plane and soft-demapper heads through the six-iteration LDPC."""

import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys

import h5py
import numpy as np
import torch
from torch import nn

from dec_features import v3_features
from fpga_decoder import FPGADecoder, smooth_block_loss
from neural_llr import compile_program, hidden
from demapper import raw_llr

PLUTO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PLUTO / 'host'), str(PLUTO / 'sim/golden')]
from bnn_dec_golden import CELL_THR, Network
from kbd_image import read_kbd, write_kbd

MODES = [(False, False), (False, True), (True, False), (True, True)]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def matrix(network, start, width, count):
    words = [network.rowbits(start + i, width).to_bytes(32, 'little') for i in range(count)]
    bits = np.unpackbits(
        np.frombuffer(b''.join(words), np.uint8).reshape(count, 32), axis=1, bitorder='little'
    )[:, :width]
    return (2 * bits.astype(np.float32) - 1).T.copy()


def frame_inputs(group, network, matrices, config, mod):
    eq, weight, pilot, table, drift, sig, noise, age, sym = [
        group[key][:]
        for key in ('eq', 'w', 'pilot', 'table', 'drift', 'sig_acc', 'noise_acc', 'age', 'sym')
    ]
    features = np.array(
        [
            v3_features(
                config,
                table[i],
                weight[i],
                int(drift[i]),
                int(l),
                g,
                mod,
                noise_acc=noise[i],
                sig_acc=sig[i],
                ages=age[i],
            )
            for i, l in enumerate(sym)
            for g in range(8)
        ]
    )
    bits = (features[:, :, None] >= network.th).reshape(len(features), -1)
    for mat, threshold in zip(matrices[:2], (network.t1, network.t2)):
        bits = (2 * bits.astype(np.float32) - 1) @ mat >= threshold
    dots = ((2 * bits.astype(np.float32) - 1) @ matrices[2]).astype(np.int16)
    if not np.array_equal(dots[0], network.run(features[0].tolist(), mod)):
        raise ValueError('binary trunk disagrees with integer golden')
    q = np.searchsorted(CELL_THR, eq, side='right')
    out = 2 * (8 * q[..., 0] + q[..., 1])
    idx = out[..., None] + np.arange(2)
    group_idx = np.arange(len(sym) * 8).reshape(-1, 8).repeat(78, axis=1)
    dot = dots[group_idx[..., None], idx]
    mask = pilot != 1
    lanes = 2 * (mod + 1)
    axis = np.arange(lanes) % 2
    vals = [
        eq[mask][:, axis],
        dot[mask][:, axis],
        idx[mask][:, axis],
        np.broadcast_to(weight[mask, None], (mask.sum(), lanes)),
        np.broadcast_to(np.arange(lanes) // 2, (mask.sum(), lanes)),
    ]
    size = int(mask.sum()) * lanes // 1280 * 1280
    return np.stack([v.reshape(-1)[:size].reshape(-1, 1280) for v in vals], axis=1).astype(np.int32)


def dataset(root, records, proofs, mod, split, network, config):
    data, targets, runs = [], [], []
    matrices = [
        matrix(network, 64, 252, 256),
        matrix(network, 320, 256, 256),
        matrix(network, 576 + 128 * mod, 256, 128),
    ]
    for r in records:
        if (r['mod'], r['split']) != (mod, split):
            continue
        name = r['id']
        cache = root / 'blocks_fpga' / (name + '.npz')
        frames = root / 'frames_fpga' / (name + '.h5')
        if (
            digest(cache) != proofs[name]['cache_sha256']
            or digest(root / 'raw' / (name + '.h5')) != r['sha256']
        ):
            raise ValueError('capture integrity ' + name)
        with h5py.File(frames) as h, np.load(cache) as z:
            if int(h.attrs['seed']) != r['seed'] or int(z['seed']) != r['seed']:
                raise ValueError('capture seed ' + name)
            frame_ids = z['frame']
            target = z['target']
            raw = z['raw']
            power = z['power']
            keys = sorted(h['frames'], key=int)
            # Each run contributes evenly spaced entire frames to the optimizer.
            if split == 'train':
                keys = [keys[i] for i in np.linspace(0, len(keys) - 1, min(12, len(keys)), dtype=int)]
            start = len(targets)
            for key in keys:
                g = h['frames'][key]['symbols']
                hit = frame_ids == int(key)
                arr = frame_inputs(g, network, matrices, config, mod)
                gold = raw_llr(mod, g['eq'][:])[g['pilot'][:] != 1].reshape(-1)[: hit.sum() * 1280]
                if not np.array_equal(gold, raw[hit].ravel()) or not np.array_equal(
                    arr[:, 3],
                    ((power[hit].astype('int64') * int(z['nominal_wscale'])) >> 8).clip(0, 65535),
                ):
                    raise ValueError('frame or bit alignment ' + name)
                data.append(arr)
                targets.append(target[hit])
            runs.append((name, sum(len(t) for t in targets[start:])))
    return (
        torch.as_tensor(np.concatenate(data), device='cuda'),
        torch.as_tensor(np.concatenate(targets), device='cuda'),
        runs,
    )


def quant(v):
    return v + (v.round() - v).detach()


def lookup(table, index, *prefix, radius=1):
    """Exact integer forward with a local finite-difference gradient for the address."""
    n = table.shape[-1]
    i = index.long().clamp(0, n - 1)
    out = table[(*prefix, i)]
    if not torch.is_grad_enabled():
        return out
    slope = (
        table[(*prefix, (i + radius).clamp(max=n - 1))] - table[(*prefix, (i - radius).clamp(min=0))]
    ) / (2 * radius)
    return out + (index - index.detach()) * slope.detach()


class Receiver(nn.Module):
    def __init__(self, net, model):
        super().__init__()
        self.mod = model['mod']
        self.model = copy.deepcopy(model)
        head = model['layers'][-1]
        self.shift = head['shift']
        self.ab = nn.Parameter(torch.zeros(2, 128))
        self.register_buffer(
            'base', torch.tensor([net.A[self.mod], net.B[self.mod]], dtype=torch.float)
        )
        self.register_buffer('units', torch.tensor([[32.0], [32.0]]))
        self.w = nn.Parameter(torch.tensor(head['weights'], dtype=torch.float))
        self.b = nn.Parameter(torch.tensor(head['bias'], dtype=torch.float))
        self.register_buffer('rom', torch.tensor(net.rom_for(self.mod), dtype=torch.float))
        axis = np.arange(-32768, 32768)
        eq = np.stack([axis, axis], axis=-1)[None]
        self.register_buffer(
            'raw', torch.tensor(raw_llr(self.mod, eq)[0, :, ::2].T.copy(), dtype=torch.float)
        )
        x = np.arange(-128, 128)
        self.register_buffer('sign', torch.tensor(np.sign(x), dtype=torch.float))
        self.register_buffer(
            'features', torch.tensor(hidden(abs(x), model['layers'][0]), dtype=torch.float)
        )

    def affine(self):
        return quant((self.base + self.ab * self.units).clamp(-32768, 32767))

    def tables(self):
        h = self.features @ quant(self.w.clamp(-128, 127)).transpose(-1, -2)
        v = (h + quant(self.b)[:, None, :]) / (2**self.shift)
        rounded = v + (torch.floor(v + 0.5) - v).detach()
        return (rounded.clamp(0, 32) * self.sign[:, None]).clamp(-32, 31).transpose(-1, -2)

    def forward(self, data, plane, neural):
        eq, dot, cell, weight, pair = data.unbind(1)
        a, b = self.affine()
        v = (a[cell.long()] * dot + 64 * b[cell.long()]) / 4096
        addr = (v + (v.floor() - v).detach()).clamp(-512, 511) + 512
        corrected = (eq + lookup(self.rom, addr) * plane).clamp(-32768, 32767)
        raw = lookup(self.raw, corrected + 32768, pair.long(), radius=16)
        # Double precision preserves the RTL integer product even for saturated weights.
        v = (raw.double() * weight + 2048) / 4096
        x = (v + (v.floor() - v).detach()).clamp(-128, 127).float()
        bins = (weight >= 16).long() + (weight >= 64).long() + (weight >= 256).long()
        soft = self.soft_outputs(x, bins, pair)
        return torch.where(neural, soft, x.clamp(-32, 31))

    def soft_outputs(self, llr, bins, pair):
        return lookup(self.tables(), llr + 128, pair.long(), bins.long(), radius=3)

    def export(self, aux, base):
        a, b = self.affine().detach().int().cpu().numpy()
        for i in range(128):
            aux[base + 2 * i], aux[base + 2 * i + 1] = int(a[i]), int(b[i])
        model = copy.deepcopy(self.model)
        head = model['layers'][-1]
        head['weights'] = self.w.detach().clamp(-128, 127).round().int().cpu().tolist()
        head['bias'] = self.b.detach().round().int().cpu().tolist()
        np.testing.assert_array_equal(
            compile_program(model), self.tables().detach().cpu().numpy()[:, :, np.arange(256) ^ 128]
        )
        return model


@torch.no_grad()
def score(receiver, decoder, ds, modes=MODES):
    data, target, runs = ds
    result = []
    offset = 0
    for name, n in runs:
        errors = []
        for plane, neural in modes:
            bad = 0
            for start in range(offset, offset + n, 128):
                sl = slice(start, min(start + 128, offset + n))
                llr = receiver(data[sl], plane, torch.tensor(neural, device=data.device))
                post = decoder(llr)[0]
                bad += int(((post < 0) != target[sl]).any(1).sum())
            errors.append(bad)
        result.append(dict(capture=name, blocks=n, errors=errors))
        offset += n
    return result


def dump(path, obj):
    path.write_text(json.dumps(obj, indent=2) + '\n')


def save_plane_metadata(candidate, source, metadata, seed):
    # The source metadata includes floating-point folds from the previous fit.
    # Runtime coefficients for these exported heads reside in the image AUX words.
    fields = (
        'format_version',
        'feature_spec_version',
        'hw_version_min',
        'model_kind',
        'mod',
        'layout',
        'feature_spec',
        'v3',
        'multihead',
        'program',
        'finaliser',
    )
    sidecar = {key: metadata[key] for key in fields}
    if 'plane_activation_abi' in metadata:
        sidecar['plane_activation_abi'] = metadata['plane_activation_abi']
    sidecar.update(
        image=candidate.name,
        image_sha1=hashlib.sha1(candidate.read_bytes()).hexdigest(),
        source_image=source.name,
        source_sha256=digest(source),
        training_seed=seed,
    )
    dump(candidate.with_suffix('.json'), sidecar)


