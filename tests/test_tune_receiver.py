"""Numerical parity of the learned binary soft-demapper cutpoints."""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

pytest.importorskip("torch")
pytest.importorskip("h5py")
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "nn"))
from tune_waterfall_receiver import TunableReceiver
from receiver import Network, Receiver, read_kbd
from neural_llr import compile_program


@pytest.mark.parametrize("mod", [0, 1, 2])
def test_tunable_binary_tables_export_exactly(mod):
    files = ROOT / "nn/models/bidirectional_waterfall"
    _, trunk, aux = read_kbd(files / "joint_plane.kbd")
    model = json.loads((files / f"mod{mod}.json").read_text())
    meta = json.loads((files / "joint_plane.json").read_text())
    net = Network(trunk, aux)
    rx = TunableReceiver(net, model, True)
    reference = Receiver(net, model)
    torch.testing.assert_close(rx.tables(), reference.tables(), rtol=0, atol=0)

    # Exercise a nontrivial threshold update, head quantization and affine
    # quantization, including strict cutpoint order after projection.
    with torch.no_grad():
        rx.cutpoints[-1] -= 2.3
        rx.cutpoints[0] -= 1.3
        rx.w[..., 0] += 0.9
        rx.b += 1.7
        rx.ab += 0.18
    rx.project()
    out = rx.export(aux, meta["multihead"]["affine_base"][mod])
    thresholds = np.array(out["layers"][0]["thresholds"])
    assert np.all(np.diff(thresholds) > 0)
    assert thresholds[0] >= 0 and thresholds[-1] <= 128
    assert out["layers"][0]["thresholds"] != model["layers"][0]["thresholds"]
    rebuilt = Receiver(Network(trunk, aux), out)
    torch.testing.assert_close(rx.affine(), rebuilt.affine(), rtol=0, atol=0)
    torch.testing.assert_close(rx.tables(), rebuilt.tables(), rtol=0, atol=0)
    np.testing.assert_array_equal(
        compile_program(out),
        rx.tables().detach().numpy()[:, :, np.arange(256) ^ 128],
    )
