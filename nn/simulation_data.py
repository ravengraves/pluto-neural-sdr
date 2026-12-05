"""Load and verify complete labelled simulated codewords."""

from pathlib import Path

import h5py
import numpy as np
import torch

from receiver import digest
from coded_inputs import generator, inputs
from real_dec_eval import hard_bits

MODES = [(False, True), (True, True)]


def sim_examples(root, plan, mod, trajectories, rng, gen, physical_seeds):
    groups = {}
    holdout = {r['trajectory'] for r in plan if r['split'] != 'train'}
    for row in plan:
        if row['mod'] == mod and row['split'] == 'train':
            if row['trajectory'] in holdout or row['seed'] in physical_seeds:
                raise ValueError('trajectory or payload overlaps another data partition')
            groups.setdefault(row['trajectory'], []).append(row)
    chosen = rng.choice(sorted(groups), size=trajectories, replace=False)
    arrays, labels, sources = [], [], []
    for trajectory in chosen:
        choices = groups[trajectory]
        row = choices[rng.integers(len(choices))]
        cache = root / 'blocks_fpga' / (row['id'] + '.npz')
        frames = root / 'frames_fpga' / (row['id'] + '.h5')
        with np.load(cache) as z, h5py.File(frames) as h:
            if (str(z['split']), int(z['mod']), int(z['eblk']), int(z['seed'])) != (
                'train',
                mod,
                20,
                row['seed'],
            ):
                raise ValueError(f'cache metadata mismatch for {row["id"]}')
            target = z['target']
            x, bins, pair = inputs(z, mod)
            if target.shape != (len(x), 640) or x.shape[1] != 1280:
                raise ValueError('expected complete coded blocks')
            # Compare the cached information bits against independently stored transmitted symbols,
            # including the 64-QAM block boundaries that fall inside a symbol.
            for frame in np.unique(z['frame']):
                mask = z['frame'] == frame
                g = h[f'frames/{frame}/symbols']
                tx = hard_bits(mod, g['x'][:][g['pilot'][:] != 1])[0]
                coded = np.unpackbits(
                    np.bitwise_xor.reduce(
                        gen[np.arange(80), np.packbits(target[mask], axis=1)], axis=1
                    ),
                    axis=1,
                )
                np.testing.assert_array_equal(coded.ravel(), tx[: coded.size])
            arrays.append(np.stack([x, bins, pair], axis=1).astype(np.int16))
            labels.append(target)
            sources.append(
                dict(
                    id=row['id'],
                    trajectory=Path(trajectory).name,
                    seed=row['seed'],
                    blocks=len(target),
                    sha256=digest(cache),
                    frame_sha256=digest(frames),
                )
            )
    return (
        torch.tensor(np.concatenate(arrays), device='cuda'),
        torch.tensor(np.concatenate(labels), device='cuda'),
        sources,
    )


