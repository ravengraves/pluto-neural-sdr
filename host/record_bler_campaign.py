#!/usr/bin/env python3
"""Capture repeated live runs, stratified by session/QAM/power, using actual RX settings."""
import argparse
import hashlib
import json
import re
from contextlib import contextmanager, ExitStack
from pathlib import Path
import time

import h5py
import numpy as np

import pluto_link_test as link
import pluto_modem_test as modem
from pluto_regs import Pluto
from pluto_capture_tdd import board_capture, locate_frames, check_slot_grid


@contextmanager
def session_radios(args, devices, ips):
    with ExitStack() as stack:
        for name, *_ in devices:
            ctl = Pluto(ips[name])
            if ctl.get("MODE"):
                raise RuntimeError(f"{name} is running; stop its bridge before capturing")
            for reg in ("BNN_CTRL", "MCS", "RX_MCS"):
                stack.callback(ctl.set, reg, ctl.get(reg))
            ctl.set("BNN_CTRL", 0)
        boards = []
        for index, (name, role, tx, rx) in enumerate(devices):
            board = link.Board(name, ips[name], role, tx, rx, args, args.payload_seed + index)
            stack.callback(board.shutdown)
            boards.append(board)
            board.program(args, 1)
        for board in reversed(boards):
            board.p.set("MODE", 1)
        time.sleep(.5)
        for board in boards:
            if not board.rxmask:
                continue
            if args.fixed_rx_gain is None:
                board.calibrate(args)
            else:
                board.sdr.gain_control_mode_chan0 = "manual"
                board.sdr.rx_hardwaregain_chan0 = args.fixed_rx_gain
                board.p.set("MODE", 0)
                board.modem_regs(args, 4, 12)
                board.p.set("MODE", 1)
        yield boards, boards[0]


def main(database=None):
    ap = argparse.ArgumentParser(description=__doc__)
    link.add_link_args(ap)
    ap.add_argument('--data', type=Path, required=True)
    ap.add_argument('--seed', type=int, default=120104729, help='campaign random seed')
    ap.add_argument('--pair', default='A,B', help='two logical radio names from --devices, alternated between sessions')
    ap.add_argument('--fixed-rx-gain', type=float, help='fixed manual analog RX gain in dB; default uses fabric AGC')
    ap.add_argument('--powers', default='', help='override TX attenuations, comma separated')
    ap.add_argument('--prefix', default='capture')
    ap.add_argument('--sessions', type=int, default=2)
    ap.add_argument('--seconds', type=float, default=.4)
    if database:
        database.add_options(ap)
    args, _, ips = link.parse_link_args(ap)
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.prefix):
        ap.error('prefix must be a plain file name')
    if args.band != 255 or args.rs != 0 or args.seconds <= 0 or args.sessions < 1:
        ap.error('labelled capture requires full band, comb4, positive duration and sessions')
    args.rx_shift = '4'
    args.data.mkdir(parents=True, exist_ok=True)
    if database:
        import fcntl
        with (args.data / '.capture.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            record(args, ips, ap, database)
    else:
        record(args, ips, ap, None)


def record(args, ips, ap, database):
    (args.data/'raw').mkdir(exist_ok=True)
    rng = np.random.default_rng(args.seed)
    conditions = database.conditions(args) if database else None
    plan = []
    for session in range(args.sessions):
        for mod in range(3):
            pair = args.pair.upper().split(',')
            if len(pair) != 2 or len(set(pair)) != 2:
                raise ValueError('--pair requires two distinct boards')
            nr, ue = pair if session % 2 == 0 else pair[::-1]
            if database:
                items = conditions[mod].copy()
            else:
                powers = [float(x) for x in args.powers.split(',')] if args.powers else {0: [-18, -35], 1: [-12, -26], 2: [-8, -20]}[mod]
                items = [(split, gain, {}) for gain in powers for split in ('train','val','test')]
            rng.shuffle(items)
            for split, gain, metadata in items:
                plan.append(dict(id=f'{args.prefix}_{len(plan):03d}',session=session,split=split,mod=mod,eblk=20,nr=nr,ue=ue,
                    tx_gain=gain,f=args.f,fixed_rx_gain=args.fixed_rx_gain,seed=int(rng.integers(10000000,1000000000)//4*4),seconds=args.seconds,**metadata))
    if len({p['seed'] for p in plan}) != len(plan):
        raise ValueError('payload seed collision; select a new campaign seed')
    plan_path=args.data/'capture_plan.json'
    if plan_path.exists() and json.loads(plan_path.read_text())!=plan:
        raise ValueError('capture plan differs from existing campaign; choose a new data directory')
    if not plan_path.exists():
        tmp = plan_path.with_suffix('.tmp')
        tmp.write_text(json.dumps(plan, indent=2)+'\n')
        tmp.replace(plan_path)
    if database and args.plan_only:
        print(f'Planned {len(plan)} captures in {plan_path}')
        return
    manifest_path = args.data/'capture_manifest.json'
    manifest = json.loads(manifest_path.read_text()) if manifest_path.exists() else []
    done = {x['id'] for x in manifest}
    if database:
        if len(done) != len(manifest):
            raise ValueError('duplicate capture IDs in manifest')
        planned = {item['id']: item for item in plan}
        for entry in manifest:
            item = planned.get(entry['id'])
            if not item or any(entry.get(k) != v for k, v in item.items()):
                raise ValueError('existing manifest differs from plan')
            raw = args.data / 'raw' / (entry['id'] + '.h5')
            if hashlib.sha256(raw.read_bytes()).hexdigest() != entry['sha256']:
                raise ValueError(f'raw capture checksum mismatch: {raw}')
    new_captures = 0
    for session in range(args.sessions):
        for mod in range(3):
            pending = [p for p in plan if p['session']==session and p['mod']==mod and p['id'] not in done]
            if not pending:
                continue
            item = pending[0]
            args.mod = args.ul_mod = mod
            args.eblk = args.ul_eblk = 20
            args.rep = args.ul_rep = 1
            args.f = item['f']
            args.tx_gain = max(p['tx_gain'] for p in pending)
            args.payload_seed = item['seed']
            recorder = item['ue']
            devices = [(item['nr'], 'nr', 1, 0), (recorder, 'ue', 0, 1)]
            if any(not ips.get(name) for name, *_ in devices) or ips[item['nr']] == ips[recorder]:
                ap.error('supply a distinct IP address for each participant')
            with session_radios(args, devices, ips) as (boards, nr):
                rec = boards[1]
                if database:
                    database.provision(rec, args)
                rec.sdr.rx_destroy_buffer()
                rec.p.set('MODE',2)
                for item in pending:
                    for b in boards:
                        if b.txmask:
                            b.seed = item['seed']+(0 if b.nr else 1)
                            b.payload = link.payload_for(b.seed)
                            b.p.set('MODE', 0)
                            b.sdr.tx_destroy_buffer()
                            b.sdr.tx(link.bytes_to_iq(b.payload)*1.)
                            b.p.set('MODE', 1)
                            sysd,_ = modem.phy_paths(b.p)
                            b.p.sh(f"echo {item['tx_gain']} > {sysd}/out_voltage0_hardwaregain")
                    time.sleep(2)
                    modem.calibrate_sigma2(rec.p, reads=24, npil=52)
                    live = database.measure_mode(rec, item) if database else {}
                    pairs = modem.read_noise(rec.p, 64)
                    noise, signal = np.median(pairs,axis=0).astype(int).tolist()
                    regs = {k:rec.p.get(k) for k in ('VERSION','SIGMA2','W_SCALE','AGC_STAT','RX_LEVEL','RX_CFO','RX_CPE','TDD_STAT','RX_OK','RX_BAD','RX_FRAMES','MCS','RX_MCS','BAND_CFG','TDD_CFG','TDD_TXMASK','TDD_RXMASK','TDD_TIME','BNN_CTRL')}
                    for attempt in range(3):
                        raw = board_capture(rec.p,int(round(args.fs*args.seconds)))
                        peaks = locate_frames(raw,255,thr=.45)
                        anchors,gaps,before = check_slot_grid(peaks,args.slots,args.guard,1,tol=2,ue_tol=64)
                        contiguous = len(raw)==int(round(args.fs*args.seconds)) and not gaps and anchors>0
                        if contiguous:
                            break
                        print(f"RETRY {item['id']} attempt{attempt+1} anchors{anchors} gaps{gaps[:5]}",flush=True)

                    path = args.data/'raw'/(item['id']+'.h5')
                    with h5py.File(path,'w') as h:
                        h.create_dataset('iq',data=raw)
                        h.attrs.update(fs=args.fs,lo=args.f,recorder=recorder,rec_ip=rec.ip,role='ue_receive_only',rec_mode=2,
                            plan=','.join(f'{n}={r}:0x{t:x}:0x{x:x}' for n,r,t,x in devices),p_slots=args.slots,guard=args.guard,
                            band=255,rs=0,ts=1,mod=mod,eblk=20,seeds=f"{nr.name}={item['seed']},{item['ue']}={item['seed']+1}",
                            tx_gain=item['tx_gain'],rx_gain=float(rec.sdr.rx_hardwaregain_chan0),rx_shift=(regs['W_SCALE']>>16)&7,
                            session=session,split=item['split'],run_id=item['id'],contiguous=int(contiguous),gaps=len(gaps),
                            frames_located=len(peaks),slot0_anchors=anchors,raw_rms=float(np.sqrt(np.mean(np.abs(raw)**2))),
                            feature_noise=noise,feature_signal=signal,calibration_pairs_json=json.dumps(pairs),
                            **{'reg_'+k.lower():v for k,v in regs.items()})
                        if database:
                            h.attrs['correction'] = item['correction']
                            h.attrs['live_decode_json'] = json.dumps(live)
                        h.attrs['receiver_post_json'] = json.dumps({k:rec.p.get(k) for k in regs})
                    digest=hashlib.sha256(path.read_bytes()).hexdigest()
                    manifest.append(dict(item,**({'live_decode': live} if database else {}),sha256=digest,contiguous=bool(contiguous),frames=len(peaks),anchors=anchors,feature_noise=noise,feature_signal=signal,registers=regs))
                    tmp = manifest_path.with_suffix('.tmp')
                    tmp.write_text(json.dumps(manifest,indent=2)+'\n')
                    tmp.replace(manifest_path)
                    print(f"CAPTURE {item['id']} session{session} {item['split']} mod{mod} gain{item['tx_gain']} frames{len(peaks)} noise{noise} signal{signal}",flush=True)
                    new_captures += 1
                    if database and new_captures == args.max_captures:
                        return


if __name__=='__main__':
    main()
