#!/usr/bin/env python3
"""Flash a repacked pluto.frm over ssh (no host USB permissions needed, no mass-storage eject).

    python host/pluto_flash.py fw/build/pluto_kbnn_full_v1.frm [--no-reboot]

Streams the image into the Pluto's RAM (/tmp, dropbear has no sftp so it goes through `cat >`), checks the
md5, runs the Pluto's own `update_frm.sh` (verifies the trailing md5, dd to /dev/mtdblock3, fw_setenv
fit_size), reboots, waits for the board to come back and prints the kbnn ID/VERSION registers.
u-boot and the mass-storage/DFU recovery path live in boot.frm, which is never touched.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pluto_regs import Pluto  # noqa: E402


def ping(ip: str) -> bool:
    return subprocess.run(["ping", "-c1", "-W1", ip], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("frm")
    ap.add_argument("--ip", default=os.environ.get("PLUTO_IP"))
    ap.add_argument("--stage-only", action="store_true", help="verify upload in RAM and exit before writing flash")
    ap.add_argument("--no-reboot", action="store_true")
    args = ap.parse_args()
    data = open(args.frm, "rb").read()
    if data[-33:-1].decode(errors="replace") != hashlib.md5(data[:-33]).hexdigest():
        raise SystemExit("not a valid .frm (trailing md5 mismatch)")
    p = Pluto(args.ip)
    print("board:", p.sh("iio_attr -C fw_version 2>/dev/null | tail -1").strip() or p.sh("cat /etc/os-release | head -1").strip())
    t = time.time()
    ch = p.c.get_transport().open_session()
    remote = "/tmp/kbnn-stage-" + hashlib.sha256(data).hexdigest()[:16] + ".frm" if args.stage_only else "/tmp/pluto.frm"
    ch.exec_command(f"cat > {remote}")
    ch.sendall(data); ch.shutdown_write(); ch.recv_exit_status(); ch.close()
    remote_md5 = p.sh(f"md5sum {remote}").split()[0]
    print(f"copied {len(data)} bytes in {time.time() - t:.1f} s, md5 {remote_md5}")
    if remote_md5 != hashlib.md5(data).hexdigest():
        raise SystemExit("copy corrupted, aborting")
    if args.stage_only:
        p.sh(f"rm -f {remote}")
        print("RAM upload verified")
        return
    t = time.time()
    _, out, _ = p.c.exec_command("update_frm.sh /tmp/pluto.frm 2>&1; echo rc=$?", timeout=600)
    res = out.read().decode()
    print(f"update_frm.sh ({time.time() - t:.0f} s): {res.strip()}")
    if "Done" not in res or "rc=0" not in res:
        raise SystemExit("flash FAILED; board not rebooted (still running the old image)")
    print(p.sh("fw_printenv fit_size").strip(), f"(expected {len(data) - 33:X})")
    if args.no_reboot:
        return
    p.sh("(sleep 1; reboot) >/dev/null 2>&1 &")
    print("rebooting ...")
    time.sleep(15)
    t = time.time()
    while ping(args.ip):                 # wait for the board to go down (bounded: a fast reboot may already be over)
        time.sleep(2)
        if time.time() - t > 90:
            print("board still answers pings after 90 s; assuming it already rebooted")
            break
    t = time.time()
    while not ping(args.ip):
        time.sleep(2)
        if time.time() - t > 300:
            raise SystemExit("board did not come back within 300 s")
    time.sleep(12)
    q = Pluto(args.ip)
    print("fw:", q.sh("iio_attr -C fw_version 2>/dev/null | tail -1").strip())
    try:
        print(f"ID 0x{q.get('ID'):08x} VERSION 0x{q.get('VERSION'):08x}")
    except ValueError:
        print("kbnn registers not readable at 0x43C00000 (stock bitstream?)")


if __name__ == "__main__":
    main()
