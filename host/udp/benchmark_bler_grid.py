"""Repeat the three-modulation hardware BLER power sweep and summarize all four receivers."""
import argparse
from contextlib import ExitStack
import csv
import hashlib
from itertools import combinations
import json
from pathlib import Path
from statistics import mean, stdev
import subprocess
import sys

HERE = Path(__file__).resolve().parent
MODS = ('QPSK', '16-QAM', '64-QAM')
FOLDERS = ('qpsk', 'qam16', 'qam64')
GAINS = ((-33, -32, -31, -30, -29), (-28, -27, -26, -25, -24),
         (-23.5, -22.5, -21.5, -20.5, -19.5))
MOD_ORDER = ((0, 1, 2), (1, 2, 0), (2, 0, 1), (0, 2, 1), (1, 2, 0))
GAIN_ORDER = ((0, 1, 2, 3, 4), (4, 3, 2, 1, 0), (1, 3, 0, 4, 2),
              (2, 4, 1, 0, 3), (3, 0, 4, 2, 1))
MODES = {0: 'both_off', 4: 'decoder_only', 1: 'plane_only', 5: 'both_on'}


def measure(args):
    sys.path.insert(0, str(HERE.parent))
    from pluto_ctl import CtlClient

    with ExitStack() as stack:
        for ip in (args.sender, args.receiver):
            client = CtlClient(ip)
            stack.callback(client.close)
            if client.reg_get('MODE'):
                raise RuntimeError(f'{ip} is already active')
            stack.callback(client.reg_set, 'BNN_CTRL', client.reg_get('BNN_CTRL'))
        for run, (mods, order) in enumerate(zip(MOD_ORDER, GAIN_ORDER), 1):
            for mod in mods:
                dest = args.out / f'run{run}_{FOLDERS[mod]}'
                cmd = [sys.executable, str(HERE / 'benchmark_neural_llr.py'),
                       '--sender', args.sender, '--receiver', args.receiver,
                       '--model', str(args.models / f'mod{mod}.json'),
                       '--plane', str(args.models / 'joint_plane.kbd'), '--mix-enables',
                       '--gains', *(str(GAINS[mod][i]) for i in order),
                       '--cycles', '1', '--seconds', '2', '--schedule-offset', str(run),
                       '--seed', str(args.seed + 10000 * run + 1000 * mod), '--out', str(dest)]
                with dest.with_suffix('.log').open('x') as log:
                    subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, check=True)
                print(f'Completed {dest.name}', flush=True)


def summarize_phases(phases, mod, gain, mode, level):
    pct = [100 * p['crc_bler'] for p in phases]
    bad = sum(p['delta']['RX_BAD'] for p in phases)
    blocks = sum(p['blocks'] for p in phases)
    delivered = sum(p['packets_received'] for p in phases)
    sent = sum(p['packets_sent'] for p in phases)
    return dict(modulation=MODS[mod], relative_tx_power=level, tx_gain_db=gain,
                receiver_mode=MODES[mode], runs=len(phases), mean_bler_pct=f'{mean(pct):.6f}',
                sd_bler_pct_points=f'{stdev(pct):.6f}', total_bad_blocks=bad,
                total_observed_blocks=blocks, pooled_bler_pct=f'{100 * bad / blocks:.6f}',
                total_udp_sent=sent, total_verified_udp_received=delivered,
                udp_delivery_pct=f'{100 * delivered / sent:.2f}',
                mean_verified_goodput_kbps=f"{mean(p['goodput_kbps'] for p in phases):.3f}",
                total_rx_overruns=sum(p['delta']['RX_OVERRUNS'] for p in phases),
                **{f'run{i}_bler_pct': f'{x:.6f}' for i, x in enumerate(pct, 1)})


def summarize(args):
    rows, selected = [], []
    plane_hash = hashlib.sha256((args.models / 'joint_plane.kbd').read_bytes()).hexdigest()
    for mod, gains in enumerate(GAINS):
        model_hash = hashlib.sha256((args.models / f'mod{mod}.json').read_bytes()).hexdigest()
        phases = {(gain, mode): [] for gain in gains for mode in MODES}
        for run in range(1, 6):
            path = args.out / f'run{run}_{FOLDERS[mod]}' / 'trial.json'
            trial = json.loads(path.read_text())
            if (trial['model_sha256'] != model_hash or trial['plane_sha256'] != plane_hash
                    or trial['sender'] != args.sender or trial['receiver'] != args.receiver
                    or trial['frequency_hz'] != 906000000 or trial['reference_gain_db'] != -12):
                raise ValueError(f'Unexpected model or radio configuration in {path}')
            seen = set()
            for p in trial['phases']:
                mode = int(p['plane']) + 4 * int(p['decoder'])
                key = (p['gain'], mode)
                n = sum(p['delta'][k] for k in ('RX_OK', 'RX_IDLE', 'RX_BAD'))
                if (key not in phases or key in seen or p['mod'] != mod or n != p['blocks']
                        or not n or p['crc_bler'] != p['delta']['RX_BAD'] / n
                        or p['packets_sent'] != 200 or p['payload_bytes'] != 256):
                    raise ValueError(f'Invalid phase in {path}')
                for regs in (p['before'], p['after']):
                    if (regs['VERSION'] != 0x7ffff or regs['MCS'] != 0x61400 + mod
                            or regs['BAND_CFG'] & 255 != 255 or regs['BNN_CTRL'] != 0xf00 + mode
                            or regs['TDD_STAT'] >> 31 != 1 or regs['BNN_STATUS'] >> 12 & 15 != 15):
                        raise ValueError(f'Unexpected modem register readback in {path}')
                phases[key].append(p)
                seen.add(key)
            if seen != phases.keys():
                raise ValueError(f'Incomplete gain sweep in {path}')
            for gain in gains:
                if len({phases[gain, mode][-1]['seed'] for mode in MODES}) != 1:
                    raise ValueError(f'Unmatched payload seeds in {path}')
        groups = [[summarize_phases(phases[gain, mode], mod, gain, mode, f'grid{i}')
                   for mode in MODES] for i, gain in enumerate(gains, 1)]
        rows.extend(row for group in groups for row in group)
        def target_error(groups_at_power):
            return sum((float(group[0]['mean_bler_pct']) - target) ** 2
                       for group, target in zip(groups_at_power, (50, 30, 10)))
        for label, group in zip(('low', 'medium', 'high'),
                                min(combinations(groups, 3), key=target_error)):
            selected.extend(dict(row, relative_tx_power=label) for row in group)
    for name, records in [('all_gains.csv', rows), ('results.csv', selected)]:
        dest = args.out / name
        temp = dest.with_suffix('.csv.tmp')
        with temp.open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=records[0], lineterminator='\n')
            writer.writeheader()
            writer.writerows(records)
        temp.replace(dest)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sender', required=True)
    p.add_argument('--receiver', required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--models', type=Path, default=HERE.parents[1] / 'nn/models/bidirectional_waterfall')
    p.add_argument('--seed', type=int, default=8500000)
    p.add_argument('--summarize-only', action='store_true', help='read existing trial JSON without radio access')
    args = p.parse_args()
    if args.sender == args.receiver:
        p.error('distinct sender and receiver required')
    if not args.summarize_only:
        args.out.mkdir(parents=True, exist_ok=False)
        measure(args)
    summarize(args)


if __name__ == '__main__':
    main()
