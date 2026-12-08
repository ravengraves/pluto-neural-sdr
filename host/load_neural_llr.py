"""Compile and verify a soft-demapper program or a directory of three programs on an idle Pluto."""

import argparse
import json
from pathlib import Path
import sys

from pluto_ctl import CtlClient
from kbd_image import HARDCLIP_MAJOR, HARDCLIP_ABI, DEFAULT_MODELS

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'nn'))
from neural_llr import pack_rows


def check_program_activation(program, version, capability):
    """Do not mix a paired legacy soft head with a hardclip receiver bundle."""
    major = version >> 16
    expected = HARDCLIP_ABI if major == HARDCLIP_MAJOR else 0
    code = program.get('plane_activation_abi', 0)
    if major not in (7, 8) or code != expected or (major == HARDCLIP_MAJOR and capability != HARDCLIP_ABI):
        raise ValueError('decoder program plane activation ABI does not match the board')


def load_many(client, programs):
    """Validate every program before touching the board; leave the decoder disabled after upload."""
    images = [(p['mod'], pack_rows(p).tolist()) for p in programs]
    mods = [m for m, _ in images]
    if not mods or len(set(mods)) != len(mods):
        raise ValueError('expected one image per requested modulation')
    ident, version, mode, ctrl = client.reg_get_many([0, 1, 2, 40])
    if ident != 0x4B424E4E or version >> 16 not in (7, 8) or not version & 0x10 or mode:
        raise ValueError('load requires an idle modem with the neural demapper feature')
    capability = client.reg_get(61) if version >> 16 == HARDCLIP_MAJOR else None
    for p in programs:
        check_program_activation(p, version, capability)
    resident = bool(version & 0x20)
    if len(images) > 1 and not resident:
        raise ValueError('this firmware holds a single decoder program')
    # The existing daemon permits bus readback only while the plane is idle.
    client.reg_set(40, ctrl & ~5)
    try:
        for mod, rows in images:
            base = 0x7000 + 1024 * mod if resident else 0x6000
            client.batch([client.op_write(41, base)] + [client.op_write(42, row) for row in rows])
            for idx, (actual, expected) in enumerate(zip(client.bus_read(base, len(rows)), rows, strict=True)):
                if actual != expected:
                    raise ValueError(f'decoder {mod} row {idx}: read {actual:#07x}, expected {expected:#07x}')
            client.batch([client.op_write(41, 0x6400), client.op_write(42, mod)])
            status = (client.reg_get(44) >> 12) & 15
            if resident:
                expected = 8 | (1 << mod)
                if status & expected != expected:
                    raise ValueError(f'decoder {mod} program commit failed')
            elif status != 1 | mod << 1:
                raise ValueError('decoder program commit failed')
        if resident and any(not status & (1 << mod) for mod in mods):
            raise ValueError(f'incomplete resident set after upload: {status:#x}')
    finally:
        client.reg_set(40, ctrl & ~4)


def load(client, program):
    load_many(client, [program])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', nargs='?', type=Path, default=DEFAULT_MODELS, help='model JSON or directory containing mod0.json, mod1.json, mod2.json')
    parser.add_argument('--ip', required=True)
    args = parser.parse_args()
    paths = [args.model / f'mod{m}.json' for m in range(3)] if args.model.is_dir() else [args.model]
    models = [json.loads(path.read_text()) for path in paths]
    if args.model.is_dir() and [p['mod'] for p in models] != [0, 1, 2]:
        parser.error('expected mod0, mod1, mod2 in the corresponding model files')
    client = CtlClient(args.ip)
    try:
        version=client.reg_get(1)
        if version >> 16 == HARDCLIP_MAJOR:
            from provision_neural import checked_bundle
            checked_bundle(args.model if args.model.is_dir() else args.model.parent, version, client.reg_get(61))
        load_many(client, models)
    finally:
        client.close()
    print('Verified 1024 decoder rows per modulation:', ', '.join(str(p['mod']) for p in models))
