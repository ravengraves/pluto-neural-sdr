"""Compile the per-bit BNN program over the demapper's entire input domain.

Input is a signed byte and a two-bit reliability bin. A binary threshold
layer operates on thermometer-encoded magnitude. The signed int8 output
head is shared across I/Q and conditioned on reliability and bit position.
The sign is restored after inference, enforcing Gray-axis symmetry.
"""

import numpy as np

FORMAT = 'pluto-neural-llr-v1'
LEVELS = np.array([1, 2, 3, 4, 5, 6, 8, 10, 12, 16, 20, 24, 32, 40, 48, 64, 80, 96, 112, 127])
# All-positive binary weights on the magnitude thermometer give the
# bipolar dot 2*popcount - n. Each neuron learns a step's output coefficient.
DOT_THRESHOLDS = 2 * np.arange(1, len(LEVELS) + 1) - len(LEVELS)


def integers(values, low, high, name):
    values = np.asarray(values)
    if (
        values.dtype.kind not in 'iu'
        or values.size == 0
        or np.any(values < low)
        or np.any(values > high)
    ):
        raise ValueError(f'invalid integer range for {name}')
    return values.astype(np.int64)


def binary_dense(bits, layer):
    """Bipolar XNOR dot products, with one signed threshold per output."""
    thresholds = integers(layer['dot_thresholds'], -32768, 32767, 'thresholds')
    if thresholds.ndim != 1:
        raise ValueError('expected one threshold per neuron')
    weights = layer['bipolar_weights']
    if isinstance(weights, str) and weights == 'all_positive':
        dots = np.broadcast_to(bits.sum(-1, keepdims=True), (*bits.shape[:-1], len(thresholds)))
    else:
        matrix = integers(weights, -1, 1, 'binary weights')
        if matrix.shape != (len(thresholds), bits.shape[-1]) or np.any(matrix == 0):
            raise ValueError('binary weight shape or polarity')
        dots = bits @ matrix.T
    return 2 * (dots >= thresholds).astype(np.int64) - 1


def hidden(magnitude, layer=None):
    layer = binary_layer() if layer is None else layer
    thresholds = integers(layer['thresholds'], 0, 128, 'thermometer thresholds')
    if thresholds.ndim != 1 or np.any(np.diff(thresholds) <= 0):
        raise ValueError('expected increasing magnitude thresholds')
    bits = 2 * (np.asarray(magnitude)[..., None] >= thresholds).astype(np.int64) - 1
    return binary_dense(bits, layer)


def compile_program(program):
    if (
        program.get('format') != FORMAT
        or type(program.get('mod')) is not int
        or program['mod'] not in range(3)
    ):
        raise ValueError('unsupported neural demapper program')
    layers = program['layers']
    if len(layers) < 2 or layers[0]['op'] != 'thermometer_bnn':
        raise ValueError('expected a thermometer BNN input')
    x = np.arange(256, dtype=np.uint8).view(np.int8).astype(int)
    activation = hidden(np.abs(x), layers[0])
    for layer in layers[1:-1]:
        if layer['op'] != 'binary_dense':
            raise ValueError('unsupported hidden layer operation')
        activation = binary_dense(activation, layer)
    head = layers[-1]
    bounds = {'int8_dense': (-128, 127), 'int16_dense': (-32768, 32767)}
    if head['op'] not in bounds or type(head['shift']) is not int or not 0 <= head['shift'] <= 31:
        raise ValueError('invalid signed output operation or shift')
    shape = (program['mod'] + 1, 4)
    weights = integers(head['weights'], *bounds[head['op']], 'head weights')
    bias = integers(head['bias'], -(1 << 31), (1 << 31) - 1, 'head bias')
    if weights.shape != (*shape, activation.shape[1]) or bias.shape != shape:
        raise ValueError('invalid output dimensions')
    dots = activation @ weights.transpose(0, 2, 1)
    shift = head['shift']
    rounding = 1 << (shift - 1) if shift else 0
    mag = ((dots + bias[:, None, :] + rounding) >> shift).clip(0, 32)
    return (mag * np.sign(x)[None, :, None]).clip(-32, 31).transpose(0, 2, 1).astype(np.int8)


def binary_layer():
    return dict(
        op='thermometer_bnn',
        thresholds=LEVELS.tolist(),
        bipolar_weights='all_positive',
        dot_thresholds=DOT_THRESHOLDS.tolist(),
    )


def pack_rows(program):
    tables = compile_program(program)
    rows = np.zeros((4, 256), dtype=np.uint32)
    for pair, table in enumerate(tables):
        rows |= (table.astype(np.uint32) & 63) << (6 * pair)
    return rows.ravel()


if __name__ == '__main__':
    import argparse
    import json
    from pathlib import Path

    parser = argparse.ArgumentParser(description='Compile a decoder program to one hex word per row')
    parser.add_argument('model', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    np.savetxt(args.output, pack_rows(json.loads(args.model.read_text())), fmt='%05x')
