"""Compile and verify a soft-demapper program on an idle Pluto."""

import argparse
import json
from pathlib import Path
import sys

from pluto_ctl import CtlClient

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'nn'))
from neural_llr import pack_rows


def load(client, program):
    rows = pack_rows(program).tolist()
    ident, version, mode, ctrl = client.reg_get_many([0, 1, 2, 40])
    if ident != 0x4B424E4E or version >> 16 != 7 or not version & 0x10 or mode:
        raise ValueError('load requires an idle modem with the neural demapper feature')
    # The existing daemon permits bus readback only while the plane is idle.
    client.reg_set(40, ctrl & ~5)
    try:
        client.batch([client.op_write(41, 0x6000)] + [client.op_write(42, row) for row in rows])
        for idx, (actual, expected) in enumerate(
            zip(client.bus_read(0x6000, len(rows)), rows, strict=True)
        ):
            if actual != expected:
                raise ValueError(f'decoder RAM row {idx}: read {actual:#07x}, expected {expected:#07x}')
        client.batch([client.op_write(41, 0x6400), client.op_write(42, program['mod'])])
        if ((client.reg_get(44) >> 12) & 7) != (1 | program['mod'] << 1):
            raise ValueError('decoder program commit failed')
    finally:
        client.reg_set(40, ctrl & ~4)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('--ip', required=True)
    args = parser.parse_args()
    model = json.loads(args.model.read_text())
    load(CtlClient(args.ip), model)
    print(f"Verified 1024 decoder rows, modulation {model['mod']}")
