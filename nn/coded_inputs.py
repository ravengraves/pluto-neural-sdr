"""Train compact BNN soft demappers from split, labeled FPGA capture caches."""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from neural_llr import FORMAT, binary_layer, compile_program, hidden

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ldpc_tables'))
import nr_ldpc


def inputs(cache, mod):
    weight = ((cache['power'].astype(np.int64) * int(cache['nominal_wscale'])) >> 8).clip(0, 65535)
    llr = ((cache['raw'] * weight + 2048) >> 12).clip(-128, 127).astype(np.int16)
    bins = np.searchsorted([16, 64, 256], weight, side='right')
    frame = cache['frame']
    _, start, counts = np.unique(frame, return_index=True, return_counts=True)
    if not np.all(np.diff(frame) >= 0):
        raise ValueError('cache frame order')
    phase = (np.arange(len(frame)) - np.repeat(start, counts)) * llr.shape[1]
    pair = ((phase[:, None] + np.arange(llr.shape[1])) // 2) % (mod + 1)
    return llr, bins, pair


def generator():
    # Encode a basis once, then batch-encode arbitrary 640-bit payloads.
    eye = np.eye(640, dtype=np.uint8)
    gen = np.stack([nr_ldpc.encode(x, 2, 64)[:1280] for x in eye]).astype(np.uint8)
    packed = np.packbits(gen, axis=1)
    byte_bits = np.unpackbits(np.arange(256, dtype=np.uint8)[:, None], axis=1)
    return np.stack(
        [
            np.bitwise_xor.reduce(np.where(byte_bits[:, :, None], g, 0), axis=1)
            for g in packed.reshape(80, 8, 160)
        ]
    )


def captures(root, split):
    rows = json.loads((root / 'capture_manifest.json').read_text())
    if len(set(r['seed'] for r in rows)) != len(rows):
        raise ValueError('reused payload seed')
    for session, mod, gain in {(r['session'], r['mod'], r['tx_gain']) for r in rows}:
        if {
            r['split'] for r in rows if (r['session'], r['mod'], r['tx_gain']) == (session, mod, gain)
        } != {'train', 'val', 'test'}:
            raise ValueError('incomplete physical split')
    for row in rows:
        if row['split'] == split:
            raw = root / 'raw' / (row['id'] + '.h5')
            if hashlib.sha256(raw.read_bytes()).hexdigest() != row['sha256']:
                raise ValueError('raw SHA mismatch ' + row['id'])
            cache = root / 'blocks_fpga' / (row['id'] + '.npz')
            if not cache.exists() and (root / 'quality_rejections' / (row['id'] + '.json')).exists():
                continue
            with np.load(cache) as z:
                if (str(z['split']), int(z['seed']), int(z['mod']), int(z['eblk'])) != (
                    split,
                    row['seed'],
                    row['mod'],
                    20,
                ):
                    raise ValueError('cache metadata mismatch')
                yield row, z


