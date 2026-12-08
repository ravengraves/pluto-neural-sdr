#!/usr/bin/env python3
"""Record seeded, labelled radio captures across receiver modes for joint training."""
import csv
import hashlib
import json
import math
from pathlib import Path
import time

from pluto_ctl import CtlClient

ROOT = Path(__file__).resolve().parents[1]
MODS = ('QPSK', '16-QAM', '64-QAM')
MODES = {'off': 0, 'plane': 1, 'decoder': 4, 'full': 5}


def add_options(parser):
    parser.add_argument('--corrections', nargs='+', choices=MODES, default=list(MODES))
    parser.add_argument('--gains-csv', type=Path, default=ROOT / 'docs/results.csv',
                        help='use the both_off TX gains per modulation unless --powers is set')
    parser.add_argument('--models', type=Path, default=ROOT / 'nn/models/bidirectional_waterfall')
    parser.add_argument('--plan-only', action='store_true')
    parser.add_argument('--max-captures', type=int, help='stop after this many new manifest entries')


def conditions(args):
    if len(set(args.corrections)) != len(args.corrections):
        raise ValueError('duplicate receiver mode')
    if args.max_captures is not None and args.max_captures < 1:
        raise ValueError('--max-captures must be positive')
    if args.bnn or args.bnn_zero or args.bnn_keep or args.tx_gain_dev:
        raise ValueError('use --models, --corrections and --powers for a training database')
    if args.powers:
        gains = [list(map(float, args.powers.split(','))) for _ in MODS]
    else:
        with args.gains_csv.open() as f:
            rows = list(csv.DictReader(f))
        # Keep the established three-power capture plan when reading a mixed
        # release ledger. A standalone dense sweep can still supply its own grid.
        fixed_rows = [r for r in rows if r.get('campaign') in ('gain_selection', 'fixed_gain')]
        rows = fixed_rows or rows
        gains = [list(dict.fromkeys(float(r['tx_gain_db']) for r in rows
                                    if r['modulation'] == mod and r['receiver_mode'] == 'both_off'))
                 for mod in MODS]
    for levels in gains:
        if (not levels or len(set(levels)) != len(levels)
                or any(not math.isfinite(g) or not -89.75 <= g <= 0 or g*4 != round(g*4) for g in levels)):
            raise ValueError('each modulation requires distinct TX gains on the 0.25 dB hardware grid')
    hashes = {name: hashlib.sha256((args.models / name).read_bytes()).hexdigest()
              for name in ['joint_plane.kbd', *(f'mod{i}.json' for i in range(3))]}
    return [[(split, g, dict(correction=mode, model_sha256=hashes)) for g in levels
             for split in ('train', 'val', 'test') for mode in args.corrections] for levels in gains]


def provision(board, args):
    from load_neural_llr import load_many
    board.p.set('MODE', 0)
    client = CtlClient(board.ip)
    try:
        slot = client.ensure_image(str(args.models / 'joint_plane.kbd'))
        if slot != 3 or client.swap(slot, verify=True, rows=0)['mismatches']:
            raise RuntimeError('failed to provision the multi-modulation correction plane')
        programs = [json.loads((args.models / f'mod{i}.json').read_text()) for i in range(3)]
        if [p['mod'] for p in programs] != [0, 1, 2]:
            raise ValueError('unexpected decoder program modulation')
        load_many(client, programs)
        client.reg_set('BNN_CTRL', 0xf00)
    finally:
        client.close()


def measure_mode(board, item):
    """Record a live decoded interval before selecting raw ADC samples for DMA."""
    radio = board.p
    bits = MODES[item['correction']]
    radio.set('MODE', 0)
    radio.set('BNN_CTRL', 0xf00 | bits)
    radio.set('MODE', 1)
    time.sleep(.5)
    def check():
        ctrl = radio.get('BNN_CTRL')
        status = radio.get('LINK_CTRL_STATUS')
        applied = ((status >> 8) & 1) | (((status >> 9) & 1) << 2)
        if ctrl != (0xf00 | bits) or applied != bits or status & (1 << 10):
            raise RuntimeError(f'correction readback failed: ctrl={ctrl:#x}, status={status:#x}')
        return status
    check()
    counters = ('RX_OK', 'RX_IDLE', 'RX_BAD')
    before = [radio.get(k) for k in counters]
    start = time.monotonic()
    time.sleep(item['seconds'])
    delta = {k: (radio.get(k) - v) & 0xffffffff for k, v in zip(counters, before)}
    elapsed = time.monotonic() - start
    status = check()
    radio.set('MODE', 2)
    return dict(correction=item['correction'], applied_ctrl=0xf00 | bits,
                link_ctrl_status=status, counter_window_s=elapsed, **delta)


if __name__ == '__main__':
    import sys
    from record_bler_campaign import main
    main(database=sys.modules[__name__])
