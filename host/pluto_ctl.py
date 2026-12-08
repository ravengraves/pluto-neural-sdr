#!/usr/bin/env python3
"""Fast register access / BNN image swapping through the on-board `kbnn_ctl` daemon (fw/ctl/kbnn_ctl.c, UDP 7777).

    python host/pluto_ctl.py bootstrap [--ip ADDRESS]       # copy binary + images to /tmp, start the daemon, fill slots
    python host/pluto_ctl.py ping | dump | get MODE | set SCRATCH 0x1234
    python host/pluto_ctl.py swap nn/models/dec_0_thermo4_v1.kbd [--verify] [--mode-cycle] [--zero]
    python host/pluto_ctl.py load nn/models/dec_1_thermo4_v2.kbd [--verify]      # write, leave disabled
    python host/pluto_ctl.py verify <image.kbd | slot> [--rows 0]
    python host/pluto_ctl.py info | upload SLOT IMAGE | bench [--n 200] [--ssh] | stop

An image argument is uploaded into the slot given by its header's modulation (0 QPSK, 1 16-QAM, 2 64-QAM; 3 = other)
unless the daemon already holds it (same CRC-32), then swapped on the board (~ms). Protocol: see fw/ctl/kbnn_ctl.c.
`Pluto(ip, ctl="udp")` (or PLUTO_CTL=udp) in pluto_regs.py routes get/set through this client when the daemon answers.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import random
import socket
import struct
import sys
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from kbd_image import read_kbd, hw_compat, HARDCLIP_MAJOR, DEFAULT_MODELS  # noqa: E402

BASE = 0x43C00000
PAGE = 4096
DEFAULT_PORT = 7777
REQ_MAGIC, REP_MAGIC = 0x3143424B, 0x3152424B
OP_PING, OP_REG_WRITE, OP_REG_READ, OP_IMG_UPLOAD, OP_IMG_SWAP, OP_IMG_INFO, OP_BUS_READ, OP_IMG_VERIFY, OP_SLEEP, OP_EXIT = range(1, 11)
OP_NEURAL_ENABLES = 11
OP_UE_BAND = 12
SW_VERIFY, SW_MODECYCLE, SW_ZERO, SW_LOADONLY = 1, 2, 4, 8
STATUS = {0: "ok", 1: "bad op/length", 2: "bad argument", 3: "image error", 4: "hardware/timeout", 5: "reply too large", 0xFE: "skipped"}
REMOTE_BIN, REMOTE_PID, REMOTE_LOG = "/tmp/kbnn_ctl", "/tmp/kbnn_ctl.pid", "/tmp/kbnn_ctl.log"
LOCAL_BIN = os.path.join(HERE, "..", "fw", "build", "kbnn_ctl")
DEFAULT_IMAGES = []
MAX_REQ = 8192            # request bytes per datagram (batches are split; keeps IP fragments few over USB RNDIS)


def _regs():
    from pluto_regs import REGS  # lazy: pluto_regs imports paramiko
    return REGS


def reg_offset(reg) -> int:
    """name ('MODE'), word index (int < 1024) or absolute address -> byte offset in the register page"""
    if isinstance(reg, str):
        if reg.upper() in _regs():
            return 4 * _regs()[reg.upper()]
        reg = int(reg, 0)
    if BASE <= reg < BASE + PAGE:
        return reg - BASE
    if 0 <= reg < PAGE // 4:
        return 4 * reg
    raise ValueError(f"bad register {reg!r}")


class CtlError(RuntimeError):
    pass


class CtlClient:
    def __init__(self, ip: str | None = None, port: int = DEFAULT_PORT, timeout: float = 0.5, retries: int = 4):
        self.ip = ip or os.environ.get("PLUTO_IP")
        if not self.ip:
            raise ValueError("supply --ip or set PLUTO_IP")
        self.addr = (self.ip, port)
        self.timeout, self.retries = timeout, retries
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.seq = random.getrandbits(32)
        self.last_elapsed_us = 0

    def close(self) -> None:
        self.sock.close()

    # ---------------------------------------------------------------- transport
    def _xfer(self, ops: list[tuple[int, int, bytes]], timeout: float | None = None) -> list[tuple[int, int, bytes]]:
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        body = b"".join(struct.pack("<BBH", c, a, len(p)) + p for c, a, p in ops)
        req = struct.pack("<IIHH", REQ_MAGIC, self.seq, len(ops), 0) + body
        if len(req) > 65507:
            raise CtlError("request too large")
        to = timeout or self.timeout
        for _ in range(self.retries + 1):
            self.sock.sendto(req, self.addr)    # same seq on retry: the daemon resends its cached reply
            deadline = time.monotonic() + to
            while True:
                left = deadline - time.monotonic()
                if left <= 0:
                    break
                self.sock.settimeout(left)
                try:
                    rep, _ = self.sock.recvfrom(65535)
                except socket.timeout:
                    break
                if len(rep) < 16:
                    continue
                magic, seq, n, st, el = struct.unpack_from("<IIHHI", rep)
                if magic != REP_MAGIC or seq != self.seq:
                    continue                    # stale reply of an earlier retry
                self.last_elapsed_us = el
                res, p = [], 16
                for _ in range(n):
                    c, s, ln = struct.unpack_from("<BBH", rep, p)
                    res.append((c, s, rep[p + 4:p + 4 + ln]))
                    p += 4 + ln
                if st:
                    raise CtlError(f"daemon could not parse the request (status {st})")
                return res
        raise CtlError(f"no reply from kbnn_ctl at {self.addr[0]}:{self.addr[1]}")

    def batch(self, ops: list[tuple[int, int, bytes]], check: bool = True, timeout: float | None = None):
        """Execute ops [(code, arg, payload)] in order (split into datagrams of <= MAX_REQ bytes); returns
        [(code, status, payload)]. With check, raises CtlError on the first failing op."""
        out, cur, size = [], [], 12
        chunks = []
        for op in ops:
            ln = 4 + len(op[2])
            if cur and size + ln > MAX_REQ:
                chunks.append(cur); cur, size = [], 12
            cur.append(op); size += ln
        if cur:
            chunks.append(cur)
        for ch in chunks:
            res = self._xfer(ch, timeout)
            out += res
            bad = [r for r in res if r[1] != 0]
            if bad:
                if check:
                    c, s, _ = bad[0]
                    raise CtlError(f"op {c} failed: {STATUS.get(s, s)}")
                break
        return out

    # ---------------------------------------------------------------- operations
    def ping(self, timeout: float | None = None) -> dict | None:
        try:
            (_, st, p), = self._xfer([(OP_PING, 0, b"")], timeout)
        except (CtlError, OSError):
            return None
        proto, ident, ver, nslots = struct.unpack("<4I", p)
        return dict(proto=proto, id=ident, version=ver, nslots=nslots, elapsed_us=self.last_elapsed_us)

    @staticmethod
    def op_write(reg, value: int):
        return (OP_REG_WRITE, 0, struct.pack("<II", reg_offset(reg), value & 0xFFFFFFFF))

    @staticmethod
    def op_read(reg):
        return (OP_REG_READ, 0, struct.pack("<I", reg_offset(reg)))

    def reg_get(self, reg) -> int:
        return struct.unpack("<I", self.batch([self.op_read(reg)])[0][2])[0]

    def reg_set(self, reg, value: int) -> None:
        self.batch([self.op_write(reg, value)])

    def set_ue_band(self, band: int) -> None:
        self.batch([(OP_UE_BAND, 0, struct.pack("<I", band))])

    def update_neural_enables(self, mask: int, value: int) -> int:
        """Update selected BNN_CTRL enable bits in one serialized radio-side operation."""
        data = struct.pack("<II", mask, value)
        return struct.unpack("<I", self.batch([(OP_NEURAL_ENABLES, 0, data)])[0][2])[0]

    def reg_get_many(self, regs) -> list[int]:
        return [struct.unpack("<I", r[2])[0] for r in self.batch([self.op_read(r) for r in regs])]

    def info(self, slot: int) -> dict:
        p = self.batch([(OP_IMG_INFO, slot, b"")])[0][2]
        v = struct.unpack("<6I", p)
        return dict(valid=v[0], crc=v[1], size=v[2], mod=v[3], rows=v[4], aux=v[5])

    def upload_image(self, slot: int, image, chunk: int = 4096, force: bool = False) -> bool:
        """Push a .kbd (path or bytes) into a daemon slot; skipped when the slot already holds it (CRC-32). Returns
        True when uploaded."""
        data = open(image, "rb").read() if isinstance(image, (str, os.PathLike)) else bytes(image)
        crc = zlib.crc32(data) & 0xFFFFFFFF
        if not force:
            i = self.info(slot)
            if i["valid"] and i["crc"] == crc and i["size"] == len(data):
                return False
        for off in range(0, len(data), chunk):
            self.batch([(OP_IMG_UPLOAD, slot, struct.pack("<II", len(data), off) + data[off:off + chunk])])
        i = self.info(slot)
        if not i["valid"] or i["crc"] != crc:
            raise CtlError(f"slot {slot}: upload not accepted ({i})")
        return True

    def swap(self, slot: int, verify: bool = False, mode_cycle: bool = False, zero: bool = False, load_only: bool = False,
             rows: int = 16) -> dict:
        """On the board: BNN_CTRL.enable 0 (soft reset of the wrapper, build 35+) -> wait engine idle -> write the slot's
        image -> (verify) -> enable with the image's mod; MODE untouched unless mode_cycle (fallback: MODE 0 around the
        load, restored afterwards). Returns the daemon's timing."""
        flags = (SW_VERIFY if verify else 0) | (SW_MODECYCLE if mode_cycle else 0) | (SW_ZERO if zero else 0) | (SW_LOADONLY if load_only else 0)
        t0 = time.perf_counter()
        (_, st, p), = self.batch([(OP_IMG_SWAP, slot, struct.pack("<II", flags, rows))], check=False, timeout=max(self.timeout, 3.0))
        rtt = time.perf_counter() - t0
        el, nw, bad, ctrl = struct.unpack("<4I", p) if len(p) == 16 else (0, 0, 0, 0)
        r = dict(ok=st == 0, status=STATUS.get(st, st), elapsed_us=el, writes=nw, mismatches=bad, ctrl=ctrl, rtt_ms=1e3 * rtt)
        if st:
            raise CtlError(f"swap failed: {r}")
        return r

    def verify(self, slot: int, rows: int = 0) -> dict:
        p = self.batch([(OP_IMG_VERIFY, slot, struct.pack("<I", rows))], timeout=max(self.timeout, 3.0))[0][2]
        bad, nr, el = struct.unpack("<3I", p)
        return dict(mismatches=bad, words=nr, elapsed_us=el)

    def bus_read(self, addr: int, count: int) -> list[int]:
        """Engine-bus words addr..addr+count-1 via read requests (BNN_CTRL.enable must be 0)."""
        out = []
        while count > 0:
            n = min(count, 1024)
            p = self.batch([(OP_BUS_READ, 0, struct.pack("<II", addr, n))])[0][2]
            out += list(struct.unpack(f"<{n}I", p))
            addr += n; count -= n
        return out

    def stop(self) -> None:
        self.batch([(OP_EXIT, 0, b"")])

    def slot_for(self, path: str) -> int:
        return min(read_kbd(path)[0]["mod"], 3)

    def ensure_image(self, path: str) -> int:
        """Upload the image to its modulation slot if needed; returns the slot. Refuses an image the bitstream cannot run
        (kbd_image.hw_compat: VERSION major / feature spec, e.g. only feature spec v4 on VERSION major 7)."""
        version = self.reg_get("VERSION")
        cap = self.reg_get("PLANE_ACTIVATION") if version >> 16 == HARDCLIP_MAJOR else None
        err = hw_compat(version, read_kbd(path)[0], plane_activation=cap)
        if err:
            raise SystemExit(f"{self.ip}: {path}: {err}")
        s = self.slot_for(path)
        self.upload_image(s, path)
        return s


# -------------------------------------------------------------------- bootstrap (ssh)
def _md5(path: str) -> str:
    return hashlib.md5(open(path, "rb").read()).hexdigest()


def bootstrap(ip: str, port: int = DEFAULT_PORT, images: list[str] | None = None, binary: str = LOCAL_BIN,
              fill_slots: bool = True, quiet: bool = False) -> CtlClient:
    """Idempotent: copies the binary and images to /tmp on the Pluto when their md5 differs, (re)starts the daemon if
    the binary changed or it does not answer, uploads the images into their modulation slots."""
    from pluto_regs import Pluto
    images = DEFAULT_IMAGES if images is None else images
    log = (lambda *a: None) if quiet else print
    if not os.path.exists(binary):
        raise SystemExit(f"{binary} missing: run fw/ctl/build.sh")
    p = Pluto(ip)

    def push(local: str, remote: str) -> bool:
        have = p.sh(f"md5sum {remote} 2>/dev/null").split()
        if have and have[0] == _md5(local):
            return False
        stdin, out, _ = p.c.exec_command(f"cat > {remote}.part && mv {remote}.part {remote}")
        stdin.write(open(local, "rb").read()); stdin.channel.shutdown_write(); out.read()
        return True

    # stop a running daemon first if the binary changes (the pidfile names it; never pkill by pattern)
    stop_old = f"if [ -f {REMOTE_PID} ]; then kill $(cat {REMOTE_PID}) 2>/dev/null; rm -f {REMOTE_PID}; sleep 1; fi"
    have = p.sh(f"md5sum {REMOTE_BIN} 2>/dev/null").split()
    changed = not have or have[0] != _md5(binary)
    if changed:
        p.sh(stop_old)
        push(binary, REMOTE_BIN)
        p.sh(f"chmod 755 {REMOTE_BIN}")
        log(f"{ip}: copied {binary} -> {REMOTE_BIN}")
    for img in images:
        if push(img, f"/tmp/{os.path.basename(img)}"):
            log(f"{ip}: copied {os.path.basename(img)} -> /tmp")
    c = CtlClient(ip, port)
    info = None if changed else c.ping(timeout=0.3)
    if info is None:
        p.sh(stop_old)
        out = p.sh(f"{REMOTE_BIN} serve --port {port} --daemon --pidfile {REMOTE_PID} --log {REMOTE_LOG}")
        log(f"{ip}: {out.strip()}")
        for _ in range(20):
            info = c.ping(timeout=0.2)
            if info:
                break
        if info is None:
            raise SystemExit(f"daemon did not answer; log:\n{p.sh(f'tail -20 {REMOTE_LOG}')}")
    log(f"{ip}: kbnn_ctl daemon up (proto {info['proto']}, ID 0x{info['id']:08x}, VERSION 0x{info['version']:08x})")
    if fill_slots:
        for img in images:
            s = c.slot_for(img)
            version = c.reg_get("VERSION")
            cap = c.reg_get("PLANE_ACTIVATION") if version >> 16 == HARDCLIP_MAJOR else None
            err = hw_compat(version, read_kbd(img)[0], plane_activation=cap)
            if err:
                c.close()
                p.c.close()
                raise ValueError(err)
            up = c.upload_image(s, img)
            log(f"  slot {s}: {os.path.basename(img)} {'uploaded' if up else 'already loaded'}")
    p.c.close()
    return c


# -------------------------------------------------------------------- CLI
def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["bootstrap", "ping", "get", "set", "dump", "info", "upload", "load", "swap", "verify", "bench", "stop"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--ip", default=os.environ.get("PLUTO_IP"))
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--verify", action="store_true", help="load/swap: read back all AUX words + --rows rows before enabling")
    ap.add_argument("--rows", type=int, default=16, help="rows to read back (0 = all)")
    ap.add_argument("--mode-cycle", action="store_true", help="swap with MODE -> 0 around the load (fallback for bitstreams before build 35)")
    ap.add_argument("--zero", action="store_true", help="enable with zero deltas")
    ap.add_argument("--images", nargs="*", default=None, help="bootstrap: images to copy / slot (default: no images)")
    ap.add_argument("--n", type=int, default=200, help="bench: iterations")
    ap.add_argument("--ssh", action="store_true", help="bench: also time the ssh+devmem path")
    a = ap.parse_args()
    if a.cmd == "bootstrap":
        bootstrap(a.ip, a.port, a.images)
        return
    c = CtlClient(a.ip, a.port)
    if a.cmd == "ping":
        t0 = time.perf_counter()
        r = c.ping()
        if r is None:
            raise SystemExit(f"no kbnn_ctl daemon at {a.ip}:{a.port} (run: pluto_ctl.py bootstrap --ip {a.ip})")
        print(f"{r} rtt {1e3 * (time.perf_counter() - t0):.2f} ms")
    elif a.cmd == "get":
        print(f"0x{c.reg_get(a.args[0]):08x}")
    elif a.cmd == "set":
        c.reg_set(a.args[0], int(a.args[1], 0))
        print(f"{a.args[0]} = 0x{c.reg_get(a.args[0]):08x}")
    elif a.cmd == "dump":
        names = list(_regs())
        for n, v in zip(names, c.reg_get_many(names)):
            print(f"  {n:14s} 0x{v:08x}")
    elif a.cmd == "info":
        for s in range(4):
            print(f"slot {s}: {c.info(s)}")
    elif a.cmd == "upload":
        print("uploaded" if c.upload_image(int(a.args[0]), a.args[1], force=True) else "unchanged")
    elif a.cmd in ("swap", "load"):
        if not a.args: a.args = [str(DEFAULT_MODELS / "joint_plane.kbd")]
        t0 = time.perf_counter()
        slot = int(a.args[0]) if a.args[0].isdigit() else c.ensure_image(a.args[0])
        t1 = time.perf_counter()
        r = c.swap(slot, verify=a.verify, mode_cycle=a.mode_cycle, zero=a.zero, load_only=a.cmd == "load", rows=a.rows)
        print(f"{a.cmd} slot {slot}: {r['writes']} writes, on-board {r['elapsed_us']} us ({r['mismatches']} mismatches), "
              f"BNN_CTRL 0x{r['ctrl']:08x}; host rtt {r['rtt_ms']:.2f} ms (+ {1e3 * (t1 - t0):.1f} ms slot check/upload)")
    elif a.cmd == "verify":
        if not a.args: a.args = [str(DEFAULT_MODELS / "joint_plane.kbd")]
        slot = int(a.args[0]) if a.args[0].isdigit() else c.ensure_image(a.args[0])
        print(c.verify(slot, a.rows))
    elif a.cmd == "bench":
        n = a.n
        t0 = time.perf_counter()
        for i in range(n):
            c.reg_set("SCRATCH", i)
        dw = (time.perf_counter() - t0) / n
        t0 = time.perf_counter()
        for _ in range(n):
            c.reg_get("SCRATCH")
        dr = (time.perf_counter() - t0) / n
        t0 = time.perf_counter()
        c.batch([CtlClient.op_write("SCRATCH", i) for i in range(1000)])
        db = time.perf_counter() - t0
        print(f"udp: write {1e3 * dw:.3f} ms, read {1e3 * dr:.3f} ms per call; batch of 1000 writes {1e3 * db:.2f} ms")
        if a.ssh:
            from pluto_regs import Pluto, BASE as B, REGS
            p = Pluto(a.ip)
            m = min(n, 20)
            t0 = time.perf_counter()
            for i in range(m):
                p.write(B + 4 * REGS["SCRATCH"], i)
            print(f"ssh+devmem: write {1e3 * (time.perf_counter() - t0) / m:.1f} ms per call ({m} calls)")
    elif a.cmd == "stop":
        c.stop()
        print("daemon stopped")


if __name__ == "__main__":
    main()
