"""Refit the deployed Pluto plane and soft head using bidirectional, labelled captures."""
import argparse
import copy
import json
from pathlib import Path

import numpy as np
import torch

from prepare_bler_data import verify_plan
from receiver import (
    PLUTO, MODES, Network, Receiver, FPGADecoder, dataset, digest, dump, read_kbd,
    save_plane_metadata, score, smooth_block_loss, write_kbd,
)
from simulation_data import sim_examples, generator
from kbd_image import DEFAULT_MODELS


def read(path):
    return json.loads(path.read_text())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('campaign', 'out'):
        p.add_argument(arg, type=Path)
    p.add_argument('--historical', type=Path, help='optional second prepared physical campaign')
    p.add_argument('--simulation', type=Path, help='optional labelled simulation campaign')
    p.add_argument('--initial', type=Path, default=DEFAULT_MODELS)
    p.add_argument('--steps', type=int, default=64)
    p.add_argument('--seed', type=int, default=781225)
    args = p.parse_args()
    torch.manual_seed(args.seed)
    plan = read(args.campaign / 'capture_plan.json')
    verify_plan(plan)
    rows = read(args.campaign / 'capture_manifest.json')
    by_id = {r['id']: r for r in rows}
    if len(rows) != len(plan) or any(any(by_id.get(r['id'], {}).get(k) != v for k, v in r.items()) for r in plan):
        raise ValueError('recordings differ from plan')
    history = []
    old_hashes = {}
    if args.historical:
        history = read(args.historical / 'capture_manifest.json')
        verify_plan(read(args.historical / 'capture_plan.json'))
        for r in history:
            path = args.historical / 'blocks_fpga' / (r['id'] + '.npz')
            if path.exists():
                old_hashes[r['id']] = {'cache_sha256': digest(path)}
    seeds = {r['seed'] for r in rows}
    if seeds.intersection(r['seed'] for r in history):
        raise ValueError('payload seed reused across campaigns')
    labelled = []
    proofs = {}
    for row in rows:
        cache = args.campaign / 'blocks_fpga' / (row['id'] + '.npz')
        if cache.exists():
            labelled.append(row)
            proofs[row['id']] = {'cache_sha256': digest(cache)}
    available = {(r['nr'], r['mod'], r['split']) for r in labelled}
    expected = {(r['nr'], mod, split) for r in plan for mod in range(3) for split in ('train','val','test')}
    if available != expected:
        raise ValueError(f'no labelled codewords in transmitter/modulation/split {sorted(expected - available)}; check quality_rejections and record more runs at usable gains')
    ref = args.initial
    plane = ref / 'joint_plane.kbd'
    hdr, trunk, aux = read_kbd(plane)
    incumbent = Network.from_header(hdr, trunk, aux.copy())
    meta = read(plane.with_suffix('.json'))
    decoder = FPGADecoder(6, 20).cuda()
    sim_plan = read(args.simulation / 'capture_plan.json') if args.simulation else []
    gen = generator() if args.simulation else None
    args.out.mkdir(parents=True, exist_ok=False)
    report = dict(seed=args.seed, steps=args.steps, capture_manifest_sha256=digest(args.campaign / 'capture_manifest.json'),
                  labelled=len(labelled), captures=len(rows), modes=MODES, mods={})
    for mod in range(3):
        base = read(ref / f'mod{mod}.json')
        rx = Receiver(incumbent, base).cuda()
        new = dataset(args.campaign, labelled, proofs, mod, 'train', incumbent, meta['v3'])
        old = dataset(args.historical, [r for r in history if r['id'] in old_hashes], old_hashes, mod, 'train', incumbent, meta['v3']) if args.historical else new
        val = dataset(args.campaign, labelled, proofs, mod, 'val', incumbent, meta['v3'])
        sim = sim_examples(args.simulation, sim_plan, mod, 64, np.random.default_rng(args.seed + mod),
                           gen, seeds.union(r['seed'] for r in history)) if args.simulation else None
        opt = torch.optim.Adam(rx.parameters(), lr=.20)
        initial = rx.tables().detach()
        identity = torch.arange(-128, 128, device='cuda').clamp(-32, 31)
        fixed = (initial == identity).all(dim=-1).all(dim=0)
        best = None
        checkpoints = []
        for step in range(args.steps + 1):
            if step in (0, 4, args.steps // 4, args.steps // 2, args.steps):
                results = score(rx, decoder, val, modes=MODES[1:])
                errors = np.sum([r['errors'] for r in results], axis=0).tolist()
                rank = (errors[2], errors[0] + errors[1], step)
                checkpoints.append(dict(step=step, errors=errors))
                if best is None or rank < best:
                    best = rank
                    state = copy.deepcopy(rx.state_dict())
                print('validation', mod, step, errors, flush=True)
            if step == args.steps:
                break
            def batch(ds, n):
                ids = torch.randint(len(ds[0]), (n,), device='cuda')
                return ds[0][ids], ds[1][ids]
            nx, ny = batch(new, 32)
            ox, oy = batch(old, 16)
            modes = torch.randperm(48, device='cuda')[:, None] % 4
            pred = rx(torch.cat((nx, ox)), modes != 0, modes != 1)
            physical = smooth_block_loss(decoder(pred, ste=True)[0], torch.cat((ny, oy)).float())
            loss = physical
            if sim is not None:
                sx, sy = batch(sim, 8)
                x, bins, pairs = sx.unbind(1)
                simulated = smooth_block_loss(decoder(rx.soft_outputs(x.float(), bins, pairs), ste=True)[0], sy.float())
                loss = .875 * physical + .125 * simulated
            opt.zero_grad()
            loss.backward()
            rx.w.grad[:, fixed] = 0
            rx.b.grad[:, fixed] = 0
            torch.nn.utils.clip_grad_norm_(rx.parameters(), 2., error_if_nonfinite=True)
            opt.step()
        rx.load_state_dict(state)
        program = rx.export(aux, meta['multihead']['affine_base'][mod])
        dump(args.out / f'mod{mod}.json', program)
        report['mods'][mod] = dict(selected_step=best[-1], checkpoints=checkpoints,
            new_train_blocks=len(new[0]), historical_train_blocks=len(old[0]) if args.historical else 0, simulation=sim[2] if sim is not None else [],
            validation=score(rx, decoder, val), frozen_program_sha256=digest(args.out / f'mod{mod}.json'))
        del new, old, val, sim, rx
    candidate = args.out / 'joint_plane.kbd'
    write_kbd(candidate, hdr, trunk, aux)
    save_plane_metadata(candidate, plane, meta, args.seed)
    report['plane_sha256'] = digest(candidate)
    dump(args.out / 'selection.json', report)
    files = sorted(args.out.iterdir())
    (args.out/'SHA256SUMS').write_text(''.join(f'{digest(p)}  {p.name}\n' for p in files))
    candidate_hdr, rows_out, aux_out = read_kbd(candidate)
    selected = Network.from_header(candidate_hdr, rows_out, aux_out)
    for mod in range(3):
        test = dataset(args.campaign, labelled, proofs, mod, 'test', incumbent, meta['v3'])
        result = {}
        for label, network, folder in [('previous', incumbent, ref), ('selected', selected, args.out)]:
            result[label] = score(Receiver(network, read(folder / f'mod{mod}.json')).cuda(), decoder, test)
        dump(args.out / f'test{mod}.json', result)
        print('test', mod, {k: np.sum([r['errors'] for r in v], axis=0).tolist() for k,v in result.items()}, flush=True)
        del test


if __name__ == '__main__':
    main()
