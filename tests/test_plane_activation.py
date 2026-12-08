"""Exhaustive integer activation ABI test (no GPU or instrument required)."""
from pathlib import Path
import sys

import numpy as np
import pytest

pytest.importorskip('torch')
pytest.importorskip('h5py')
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'nn'))
from activation_ablation import CONFIGS, activation

@pytest.mark.parametrize('cfg', CONFIGS, ids=[c['name'] for c in CONFIGS])
def test_exact_activation_shape_and_bounds(cfg):
    codes, output, clipped = activation(cfg)
    assert len(codes) == len(output) == len(clipped) == 1024
    assert output[512] == 0
    assert np.all(np.diff(output) >= 0)
    if cfg['kind'] == 'legacy':
        expected = np.array([
            int(x,16) for x in (ROOT/'rtl/xnor/kbnn_tanh_q64.hex').read_text().splitlines()
        ],dtype=np.uint16).view(np.int16)
        np.testing.assert_array_equal(output,expected)
    else:
        assert codes.min()>=-128 and codes.max()<=127
        np.testing.assert_array_equal(output,codes.astype(np.int64)<<cfg['out_shift'])
    if cfg['kind']=='hardclip':
        raw = np.arange(-512,512,dtype=np.int64)<<cfg['input_shift']
        expected = np.clip(raw,cfg['low'],cfg['high'])
        np.testing.assert_array_equal(codes,expected)
        np.testing.assert_array_equal(clipped,(raw<cfg['low'])|(raw>cfg['high']))
