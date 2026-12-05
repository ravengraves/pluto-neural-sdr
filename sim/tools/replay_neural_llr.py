"""Check all table entries and selected held-out captured tones in Verilator."""

import argparse
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

PLUTO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PLUTO / 'nn'))
from neural_llr import compile_program, pack_rows
from coded_inputs import captures, inputs


def packed(lanes, width):
    unsigned = lanes.astype(np.int64) & ((1 << width) - 1)
    return np.sum(unsigned << (np.arange(6) * width), axis=1)


def vectors(file, x, bins, mod, tables, enabled, tagged):
    expected = x.clip(-32, 31) if not (enabled and tagged) else np.zeros_like(x)
    if enabled and tagged:
        for lane in range(2 * (mod + 1)):
            expected[:, lane] = tables[lane // 2, bins, x[:, lane] & 255]
    actual_mod = mod if tagged else (mod + 1) % 3
    for b, src, dst in zip(bins, packed(x, 8), packed(expected, 6)):
        file.write(f'{int(enabled)} {actual_mod} {b} {src:x} {dst:x}\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--captures', type=Path, help='optional prepared physical campaign')
    ap.add_argument('work', type=Path)
    ap.add_argument('--models', type=Path, default=PLUTO / 'nn/models/bidirectional_waterfall')
    args = ap.parse_args()
    work = args.work.resolve()
    work.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            'verilator',
            '--binary',
            '--timing',
            '-Wno-fatal',
            '--top-module',
            'tb_neural_llr',
            str(PLUTO / 'rtl/mod/kbnn_neural_llr.v'),
            str(PLUTO / 'sim/tb/tb_neural_llr.v'),
        ],
        cwd=work,
        check=True,
    )
    rng = np.random.default_rng(93)
    for mod in range(3):
        model = json.loads((args.models / f'mod{mod}.json').read_text())
        table = compile_program(model)
        np.savetxt(work / 'image.hex', pack_rows(model), fmt='%05x')
        with (work / 'tones.txt').open('w') as f:
            sweep = np.column_stack([np.tile(rng.permutation(256) - 128, 4) for _ in range(6)])
            bins = np.repeat(np.arange(4), 256)
            for enabled, tag in [(False, True), (True, False), (True, True)]:
                vectors(f, sweep, bins, mod, table, enabled, tag)
            lanes = 2 * (mod + 1)
            for row, z in (captures(args.captures, 'test') if args.captures else ()):
                if row['mod'] != mod:
                    continue
                x, bins, pair = inputs(z, mod)
                for frame in np.unique(z['frame'])[::8]:
                    mask = z['frame'] == frame
                    size = int(mask.sum()) * x.shape[1] // lanes * lanes
                    xx = x[mask].ravel()[:size].reshape(-1, lanes)[::9]
                    ww = bins[mask].ravel()[:size].reshape(-1, lanes)[::9]
                    assert np.all(ww == ww[:, :1])
                    vectors(f, np.pad(xx, ((0, 0), (0, 6 - lanes))), ww[:, 0], mod, table, True, True)
        subprocess.run([str(work / 'obj_dir/Vtb_neural_llr'), f'+MOD={mod}'], cwd=work, check=True)


if __name__ == '__main__':
    main()
