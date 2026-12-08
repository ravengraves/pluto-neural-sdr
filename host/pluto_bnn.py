#!/usr/bin/env python3
"""Load, verify and control the BNN symbol-correction image on the Pluto (docs/BNN_DEC_INTERFACE.md section 5).

    python host/pluto_bnn.py load  nn/models/dec_1_thermo4_v1.kbd [--ip ADDRESS] [--verify N]
    python host/pluto_bnn.py verify nn/models/dec_1_thermo4_v1.kbd          # full read-back comparison
    python host/pluto_bnn.py enable [--mod 1] [--zero]  |  disable  |  status

The image is written through BNN_ADDR / BNN_DATA / BNN_OP (registers 41..43) by a shell script of `devmem` lines that
runs on the Pluto in one ssh call (one paramiko exec per word would take minutes). BNN_CTRL.enable must be 0 while
loading; `load` clears it, loads, verifies a sample and leaves the path disabled (use `enable`, or the --bnn option of
pluto_modem_test.py / pluto_link_test.py, which call load_image()/set_bnn()).
"""
from __future__ import annotations

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pluto_regs import Pluto, BASE, REGS  # noqa: E402
from kbd_image import read_kbd, hw_compat, HARDCLIP_MAJOR, DEFAULT_MODELS  # noqa: E402

R_CTRL, R_ADDR, R_DATA, R_OP, R_STATUS = (BASE + 4 * REGS[k] for k in ("BNN_CTRL", "BNN_ADDR", "BNN_DATA", "BNN_OP", "BNN_STATUS"))
STAGE, COMMIT, AUX = 0x4000, 0x4800, 0x1000
BNN_VERSION = 0x00050000      # feature spec v3 / multi-head wrapper (section 8); v1 images need VERSION major 4, v4 images major 7 (section 9)


def check_version(p: Pluto, hdr: dict | None = None) -> int:
    """refuse an image the bitstream cannot run (kbd_image.hw_compat: same major, feature spec of the major, e.g. v4 on major 7)"""
    v = p.get("VERSION")
    cap = p.get("PLANE_ACTIVATION") if v >> 16 == HARDCLIP_MAJOR else None
    err = hw_compat(v, hdr, BNN_VERSION, cap)
    if err:
        raise SystemExit(err)
    return v


def devmem_script(rows: dict[int, int], aux: dict[int, int], vw: int) -> str:
    lines = [f"devmem 0x{R_CTRL:08x} 32 0x0", f"devmem 0x{R_ADDR:08x} 32 0x{STAGE:x}"]
    for row in sorted(rows):
        bits = rows[row]
        for k in range(vw // 32):
            lines.append(f"devmem 0x{R_DATA:08x} 32 0x{(bits >> (32 * k)) & 0xFFFFFFFF:08x}")
        lines.append(f"devmem 0x{R_OP:08x} 32 0x{0x80000000 | row:08x}")
    prev = None
    for a in sorted(aux):
        if prev is None or a != prev + 1:
            lines.append(f"devmem 0x{R_ADDR:08x} 32 0x{AUX + a:x}")
        lines.append(f"devmem 0x{R_DATA:08x} 32 0x{aux[a] & 0xFFFF:04x}")
        prev = a
    return "\n".join(lines) + "\n"


def load_image(p: Pluto, path: str, verify: int = 16, quiet: bool = False) -> dict:
    hdr, rows, aux = read_kbd(path)
    check_version(p, hdr)
    if hdr["vw"] != 256 or hdr["wdepth"] != 1024 or hdr["xdepth"] != 2048:
        raise SystemExit(f"image geometry {hdr} does not match the engine (VW 256, WDEPTH 1024, XDEPTH 2048)")
    script = devmem_script(rows, aux, hdr["vw"])
    t0 = time.time()
    upload(p, "/tmp/kbnn_bnn_load.sh", script)
    out = p.sh("sh /tmp/kbnn_bnn_load.sh 2>&1 | tail -3")
    dt = time.time() - t0
    if out.strip():
        raise SystemExit(f"loader script output (expected none): {out}")
    nw = script.count("\n")
    if not quiet:
        print(f"loaded {path}: {len(rows)} rows, {len(aux)} AUX words, mod {hdr['mod']} ({nw} register writes in {dt:.1f} s)")
    bad = verify_image(p, rows, aux, hdr["vw"], sample=verify, quiet=quiet)
    if bad:
        raise SystemExit(f"image verification failed: {bad} mismatches")
    return hdr


def upload(p: Pluto, path: str, text: str) -> None:
    """Write a file on the Pluto through stdin (dropbear has no sftp; long command lines reset the connection)."""
    stdin, out, _ = p.c.exec_command(f"cat > {path}")
    stdin.write(text); stdin.channel.shutdown_write(); out.read()


def read_words(p: Pluto, addrs: list[int]) -> list[int]:
    """Engine bus reads through BNN_ADDR / BNN_OP / BNN_DATA, batched in one shell script run on the Pluto."""
    lines = [f"devmem 0x{R_ADDR:08x} 32 0x{a:x}; devmem 0x{R_OP:08x} 32 0x0; devmem 0x{R_DATA:08x}" for a in addrs]
    upload(p, "/tmp/kbnn_bnn_read.sh", "\n".join(lines) + "\n")
    out = p.sh("sh /tmp/kbnn_bnn_read.sh")
    return [int(x, 16) for x in out.split()]


def verify_image(p: Pluto, rows: dict[int, int], aux: dict[int, int], vw: int, sample: int = 16, quiet: bool = False) -> int:
    """Read back `sample` WRAM rows (evenly spread, 0 = all) and all AUX words; returns the number of mismatches."""
    srows = sorted(rows)
    if sample and sample < len(srows):
        srows = srows[:: max(1, len(srows) // sample)][:sample]
    nw = vw // 32
    addrs = [0x8000 + (r << 3) + k for r in srows for k in range(nw)]
    aaddrs = sorted(aux)
    got = read_words(p, addrs + [AUX + a for a in aaddrs])
    bad = 0
    for i, r in enumerate(srows):
        v = 0
        for k in range(nw):
            v |= got[i * nw + k] << (32 * k)
        if v != rows[r]:
            bad += 1
            if bad <= 5:
                print(f"  row {r}: read {v:064x} != image {rows[r]:064x}")
    base = len(addrs)
    for i, a in enumerate(aaddrs):
        if a == 0x004:
            continue                                  # entry-0 A_BASE: rewritten per group by the wrapper while it runs
        if (got[base + i] & 0xFFFF) != (aux[a] & 0xFFFF):
            bad += 1
            if bad <= 5:
                print(f"  AUX[0x{a:03x}]: read 0x{got[base + i] & 0xFFFF:04x} != image 0x{aux[a] & 0xFFFF:04x}")
    if not quiet:
        print(f"verify: {len(srows)} rows + {len(aaddrs)} AUX words read back, {bad} mismatches")
    return bad


def set_bnn(p: Pluto, enable: bool, mod: int = 1, zero: bool = False, fmode: int = 0) -> None:
    """mod 0..2 = single-modulation image, 255 (header) = multi-head image -> code 0xF in BNN_CTRL[11:8]."""
    code = 0xF if mod == 255 else (mod & 0xF)
    p.write(R_CTRL, (p.read(R_CTRL) & 4) | (1 if enable else 0) | (2 if zero else 0) | (code << 8) | ((fmode & 1) << 16))


def status(p: Pluto) -> str:
    s = p.read(R_STATUS)
    c = p.read(R_CTRL)
    return (f"BNN_CTRL 0x{c:08x} (enable {c & 1}, zero {(c >> 1) & 1}, mod {(c >> 8) & 15:x}, fmode {(c >> 16) & 1}) | status 0x{s:08x}: overruns {s >> 24}, "
            f"symbols {(s >> 16) & 255}, group {(s >> 8) & 7}, state {(s >> 4) & 15}, active {(s >> 1) & 1}, engine busy {s & 1}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["load", "verify", "enable", "disable", "status"])
    ap.add_argument("image", nargs="?")
    ap.add_argument("--ip", default=os.environ.get("PLUTO_IP"))
    ap.add_argument("--verify", type=int, default=16, help="rows to read back after loading (0 = all)")
    ap.add_argument("--mod", type=int, default=None, help="model modulation for enable (default: from the image header)")
    ap.add_argument("--zero", action="store_true", help="enable with zero deltas (timing test)")
    args = ap.parse_args()
    p = Pluto(args.ip)
    if args.cmd in ("load", "verify") and not args.image:
        args.image = str(DEFAULT_MODELS / "joint_plane.kbd")
    if args.cmd == "load":
        hdr = load_image(p, args.image, args.verify)
        print(status(p))
    elif args.cmd == "verify":
        hdr, rows, aux = read_kbd(args.image)
        check_version(p, hdr)
        p.write(R_CTRL, p.read(R_CTRL) & ~1)
        bad = verify_image(p, rows, aux, hdr["vw"], sample=0)
        sys.exit(1 if bad else 0)
    elif args.cmd == "enable":
        check_version(p, read_kbd(args.image)[0] if args.image else None)
        mod = args.mod
        if mod is None and args.image:
            mod = read_kbd(args.image)[0]["mod"]
        set_bnn(p, True, 1 if mod is None else mod, args.zero)
        print(status(p))
    elif args.cmd == "disable":
        set_bnn(p, False)
        print(status(p))
    else:
        print(f"VERSION 0x{p.get('VERSION'):08x}")
        print(status(p))


if __name__ == "__main__":
    main()
