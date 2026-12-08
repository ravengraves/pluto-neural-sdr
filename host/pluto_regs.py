#!/usr/bin/env python3
"""Read/write the kbnn modem registers on the Pluto (AXI-Lite at 0x43C00000) over ssh + devmem.

    python host/pluto_regs.py id                 # print ID/version and all registers
    python host/pluto_regs.py get MODE
    python host/pluto_regs.py set MODE 3
    python host/pluto_regs.py raw 0x43c00008 [value]
Uses paramiko with the default root/analog login; set PLUTO_IP to override ADDRESS. PLUTO_CTL=udp routes register
access through the kbnn_ctl daemon (host/pluto_ctl.py bootstrap) when it answers, else ssh + devmem as before.
"""
from __future__ import annotations

import os
import sys

import paramiko

BASE = 0x43C00000
REGS = {"ID": 0, "VERSION": 1, "MODE": 2, "TONE_INC": 3, "TONE_AMP": 4, "ADC_VALID_CNT": 5, "DAC_VALID_CNT": 6,
        "SCRATCH": 7, "STATUS": 8, "RX_SAMPLES": 9, "TX_SAMPLES": 10, "MCS": 11, "SIGMA2": 12, "W_SCALE": 13,
        "TX_BLOCKS_SENT": 14, "TX_IDLE": 15, "RX_OK": 16, "RX_BAD": 17, "RX_IDLE": 18, "RX_FRAMES": 19,
        "RX_CFO": 20, "RX_CPE": 21, "TX_SYMBOLS": 22, "RX_OVERRUNS": 23, "TX_UNDERRUNS": 24,
        "DBG_TX": 25, "DBG_RX": 26, "DBG_FFT": 27, "DBG_BYTES": 28, "RX_LEVEL": 29, "DBG_RXWORD": 30, "DBG_MISC": 31,
        # v0x0007_0800 feature: per-slot RX scaling table, write-only {[20:16] slot, [10:8] digital shift, [5:0] squelch exponent}
        # (the per-RE resource masks of FDD builds, registers 32..39, are gone)
        "SLOT_RX": 32,
        # v0x0007_4000 feature: AGC through the AD9363 CTRL_IN pins (docs/TDD.md section 3.6): 33 AGC_CFG (wo) {[0] enable, [7:1] seed index,
        # [14:8] index maximum, [20:15] target L}, 34 AGC_STAT (ro) {[31:20] pulses, last update [19:13] index [12:8] entry [7] fast, [6:0] index}
        "AGC_CFG": 33, "AGC_STAT": 34,
        # v0x0004_0000+: BNN symbol correction (docs/BNN_DEC_INTERFACE.md section 5; host/pluto_bnn.py)
        "BNN_CTRL": 40, "BNN_ADDR": 41, "BNN_DATA": 42, "BNN_OP": 43, "BNN_STATUS": 44,
        # v0x0007_0000+ TDD (docs/TDD.md section 5, kbnn_modem_top register map): own transmit / receive slot masks (bit s = slot s;
        # RX 0 = every slot not in TDD_TXMASK)
        "TDD_TXMASK": 45, "TDD_RXMASK": 46,
        # equaliser pilot noise estimate (read-only; 0 on bitstreams without it): sigma2 = RX_NOISE * 1024 / 104 (Q4.26)
        "RX_NOISE": 47, "RX_SIG": 48,
        # sync options (0 = the sync behaviour of builds <= 39) and the read-only sync diagnostics, kbnn_modem_top register map
        "SYNC_CTL": 49, "SYNC_STAT": 50,
        # 51 TDD_CFG {[1:0] role 0 continuous / 1 nr / 2 ue, [6:2] P-1, [9:7] GS, [18] per-slot RX scaling (SLOT_RX), [31:20] TA s12; builds
        # before 0x0007_2000 also read [14:13] ENSM pin mode, [15] RX off during own TX, [16] ul_multi, [17] burst tracking}; 52 TDD_STAT (ro);
        # 53 RX_MCS ([31] enable); 54 BAND_CFG {[7:0] band, [8] rs comb2 ([11:10] ts before 0x0007_2000), [31:16] TX gain Q4.12};
        # 55 TDD_TIME {[7:0] LEAD, [15:8] TAIL, [31:24] RXTAIL / 4 ([23:16] D_ALERT before 0x0007_2000)}; 56 TDD_ULOFF (ro, nr)
        "TDD_CFG": 51, "TDD_STAT": 52, "RX_MCS": 53, "BAND_CFG": 54, "TDD_TIME": 55, "TDD_ULOFF": 56, "BOOT_PROFILE": 35, "BOOT_STATUS": 36, "NR_PROFILE_REQUEST": 37, "ACTIVE_PROFILE": 38, "LINK_CTRL_STATUS": 39, "SLOT_CONTROL": 57, "ACTIVE_TX_MASK": 58, "ACTIVE_RX_MASK": 59, "NODE_ADDRESS": 60, "PLANE_ACTIVATION": 61}
FEAT_TRK, FEAT_REP, FEAT_SLOT_RX, FEAT_IDLE_OFF = 0x200, 0x400, 0x800, 0x1000   # VERSION minor feature bits (TDD builds): burst tracking, repetition,
                                                        # per-slot RX scaling, TX chain off when idle
FEAT_FIXED, FEAT_AGC = 0x2000, 0x4000                   # fixed paths (sync TS, comb4 / comb2, tracking, ENSM mode 1), AGC (CTRL_IN)
FEAT_AGC_SQUELCH = 0x8000  # full-width gain-dependent squelch; base is referenced to AGC seed gain
FEAT_REP_SCRAMBLE = 0x0001  # per-repetition whitening, requires matching peers
FEAT_CFO_MEDIAN = 0x0002  # median prefilter; RX_CFO reads the applied NCO increment instead of raw detector estimates
FEAT_CFO_SLEW = 0x0004  # bounded tracked updates; acquisition can load a new frequency directly
BNN_VERSION = 0x00040000       # first VERSION with the BNN symbol-correction path
TDD_VERSION = 0x00070000       # TDD register set (45/46, 51..56; full builds read 0x00070100); asymmetric FDD (v0x0006) is gone


def is_tdd(version: int) -> bool:
    """Major 7 legacy tanh and major 8 hardclip use the same TDD register map."""
    return (version >> 16) & 0xFF in (7, 8)


def decode_tdd_stat(v: int, role: int) -> dict:
    """TDD_STAT (52): ue: referenced, superframes since the last good reference, ignored slot-0 candidates (saturating), references;
    nr: running, skipped own slots (frame not ready at the slot start), superframes (16-bit counter)"""
    d = {"run": v >> 31, "since_ref": (v >> 28) & 7, "count": v & 0xFFFF}
    d["skipped" if role == 1 else "ignored"] = (v >> 16) & 0xFFF
    return d


def decode_uloff(v: int) -> dict | None:
    """TDD_ULOFF (56, nr): start of the last received frame against its slot start, None while invalid. offset > 0 = late."""
    if not v >> 31:
        return None
    off = v & 0xFFFF
    return {"slot": (v >> 16) & 31, "offset": off - 0x10000 if off & 0x8000 else off}


def tdd_stat_str(v: int, role: int) -> str:
    d = decode_tdd_stat(v, role)
    if role == 1:
        return f"{'running' if d['run'] else 'NOT running'}, superframes {d['count']}, skipped own slots {d['skipped']}"
    return (f"{'referenced' if d['run'] else 'NOT referenced'} ({d['since_ref']} superframes since the last good reference), "
            f"references {d['count']}, ignored candidates {d['ignored']}")


def bits(v: int, hi: int, lo: int) -> int:
    return (v >> lo) & ((1 << (hi - lo + 1)) - 1)


def decode_debug(r: dict[str, int]) -> list[str]:
    """Human-readable view of the debug registers (see the register map in rtl/modem/kbnn_modem_top.v)."""
    t, x, f, b, m = r["DBG_TX"], r["DBG_RX"], r["DBG_FFT"], r["DBG_BYTES"], r["DBG_MISC"]
    out = [f"tx: sym {bits(t,31,24)} inflight {bits(t,21,20)} cp_free {bits(t,19,18)} ready_p {bits(t,17,16):02b} pending_c {bits(t,15,14):02b} "
           f"gtog {bits(t,13,12):02b} ctog {bits(t,11,10):02b} filled {bits(t,9,8)} g_busy {bits(t,7,7)} grid_done {bits(t,6,6)} init_busy {bits(t,5,5)} "
           f"started {bits(t,4,4)} wsel {bits(t,3,3)} rsel {bits(t,2,2)} fft_req {bits(t,1,1)} tx_valid {bits(t,0,0)}",
           f"rx: cur_sym {bits(x,31,24)} inflight {bits(x,23,22)} sr_filled {bits(x,21,20):02b} ready_p {bits(x,19,18):02b} waiting_c {bits(x,17,16):02b} "
           f"rwb {bits(x,15,15)} rrb {bits(x,14,14)} pending {bits(x,13,13)} ce_busy {bits(x,12,12)} locked {bits(x,11,11)} start_pending {bits(x,10,10)} "
           f"cp_active {bits(x,9,9)} fft_req {bits(x,8,8)} cp_sof_cnt {bits(x,7,0)}",
           f"fft: tx_acks {bits(f,31,20)} rx_acks {bits(f,19,8)} side {bits(f,7,7)} last {bits(f,6,6)} copying {bits(f,5,5)} hold {bits(f,4,4)} "
           f"ld_ready {bits(f,3,3)} busy {bits(f,2,2)} tx_req {bits(f,1,1)} rx_req {bits(f,0,0)}",
           f"bytes accepted {bits(b,31,16)} words pulled {bits(b,15,0)}",
           f"rx level {r['RX_LEVEL'] / 14248:.1f} (mean |I|+|Q|), last rx word 0x{r['DBG_RXWORD']:08x}; adc valid pattern {bits(m,31,16):016b} "
           f"byte_ready {bits(m,15,15)} byte_valid {bits(m,14,14)} tx_word_v {bits(m,13,13)} upack_rd_en {bits(m,12,12)}"]
    return out


class Pluto:
    """ssh + devmem register access (default). With ctl="udp" (or PLUTO_CTL=udp) get/set/read/write go through the
    kbnn_ctl daemon (host/pluto_ctl.py, ~1 ms instead of ~0.1 s) when it answers a PING at construction time; ssh is then
    connected only when needed (sh(), `c`). Without an answering daemon the ssh path is used as before."""

    def __init__(self, ip: str | None = None, ctl: str | None = None):
        self.ip = ip or os.environ.get("PLUTO_IP")
        if not self.ip:
            raise ValueError("supply --ip or set PLUTO_IP")
        self.ctl = None
        self._c = None
        if (ctl if ctl is not None else os.environ.get("PLUTO_CTL", "")).lower() == "udp":
            try:
                from pluto_ctl import CtlClient
            except ImportError:
                from .pluto_ctl import CtlClient  # type: ignore
            cl = CtlClient(self.ip, port=int(os.environ.get("PLUTO_CTL_PORT", "7777")), timeout=0.5)
            if cl.ping(timeout=0.3):
                self.ctl = cl
            else:
                cl.close()
        if self.ctl is None:
            self._connect()

    def _connect(self) -> None:
        self._c = paramiko.SSHClient()
        self._c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        self._c.connect(self.ip, username="root", password=os.environ.get("PLUTO_PASSWORD", "analog"),
                        timeout=8, look_for_keys=False, allow_agent=False)

    @property
    def c(self) -> paramiko.SSHClient:
        if self._c is None:
            self._connect()
        return self._c

    @c.setter
    def c(self, client: paramiko.SSHClient) -> None:
        self._c = client

    def sh(self, cmd: str) -> str:
        _, out, err = self.c.exec_command(cmd)
        return out.read().decode() + err.read().decode()

    def read(self, addr: int) -> int:
        if self.ctl is not None and BASE <= addr < BASE + 4096:
            return self.ctl.reg_get(addr)
        return int(self.sh(f"devmem 0x{addr:08x}").strip(), 16)

    def write(self, addr: int, value: int) -> None:
        if self.ctl is not None and BASE <= addr < BASE + 4096:
            self.ctl.reg_set(addr, value)
            return
        self.sh(f"devmem 0x{addr:08x} 32 0x{value & 0xFFFFFFFF:08x}")

    def get(self, name: str) -> int:
        return self.read(BASE + 4 * REGS[name])

    def set(self, name: str, value: int) -> None:
        self.write(BASE + 4 * REGS[name], value)


def main() -> None:
    p = Pluto()
    args = sys.argv[1:]
    if not args or args[0] == "id":
        ident = p.get("ID")
        print(f"ID 0x{ident:08x} ({'KBNN' if ident == 0x4B424E4E else 'NOT the kbnn modem'}) VERSION 0x{p.get('VERSION'):08x}")
        vals = {name: p.get(name) for name in REGS}
        for name, v in vals.items():
            print(f"  {name:14s} 0x{v:08x}")
        if vals["VERSION"] >= 0x00030101:
            for line in decode_debug(vals):
                print("  " + line)
        if is_tdd(vals["VERSION"]):
            role = vals["TDD_CFG"] & 3
            print(f"  tdd: role {('continuous', 'nr', 'ue', '?')[role]}, " + tdd_stat_str(vals["TDD_STAT"], role)
                  + (f", last uplink frame {decode_uloff(vals['TDD_ULOFF'])}" if role == 1 else ""))
    elif args[0] == "get":
        print(f"0x{p.get(args[1]):08x}")
    elif args[0] == "set":
        p.set(args[1], int(args[2], 0))
        print(f"{args[1]} = 0x{p.get(args[1]):08x}")
    elif args[0] == "raw":
        addr = int(args[1], 0)
        if len(args) > 2:
            p.write(addr, int(args[2], 0))
        print(f"0x{p.read(addr):08x}")


if __name__ == "__main__":
    main()
