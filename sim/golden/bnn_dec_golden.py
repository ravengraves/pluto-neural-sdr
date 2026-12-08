#!/usr/bin/env python3
"""Golden model + stimulus generator for kbnn_bnn_dec, feature spec v4 / multi-head images
(docs/BNN_DEC_INTERFACE.md sections 8 and 9: v3 with f53 / f60..f62 = the comb-class ages under the pilot pattern --rs / --ts).

Integer model of the whole path: features (8.2, 62 words per group; feature mode 1 = block-floating table + SNR word +
exponent, provisional) -> thermometer bits -> XNOR trunk -> head of the symbol's modulation -> raw dots -> 2-word affine
+ tanh ROM (8.4) -> cell table -> replay with cell lookup (section 4).
Writes <out>/bnn_dec_prog.hex: one 128-bit word per line = {op[7:0], a[15:0], d[103:0]} for sim/tb/tb_bnn_dec.v:
  00 bus write (a = engine address, d = data32)      10 control (a = cur_mod, d = BNN_CTRL)    13 cur_mod (a)
  20 table entry (a = m, d = 36-bit {re, im})         21 symbol start (a = l, d = {table_filled, drift16, noise32, sig32})
  22 equaliser RE (a = u, d = {h_re18, h_im18, pilot, re16, im16, w16})   23 ce_done   24 frame sync in
  30 expect RE out (a = u, d = {sym8, re16, im16, w16})   31 expect frame sync out   40 wait d clocks   12 wait engine idle
  FF end
--image <file.kbd> uses that image (feature_spec_version 3) instead of a random one; --rom writes rtl/xnor/kbnn_tanh_q64.hex;
--zero makes a random image whose affine constants are 0; --axi / --eng write the image as register / engine-bus writes.
"""
from __future__ import annotations

import argparse
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "host"))
from bnn_golden import xnor_dot  # noqa: E402
from kbd_image import read_kbd, write_kbd, s16, activation_for_header  # noqa: E402
from ofdm_golden import FrameParams  # noqa: E402

VW, L, WDEPTH, XDEPTH = 256, 4, 1024, 2048
USED, GROUPS, NCOMB = 624, 8, 208
GSC, GCOMB = USED // GROUPS, NCOMB // GROUPS          # 78, 26
NFEAT, NIN1, H1, H2, NOUT, NHEAD = 63, 252, 256, 256, 128, 3
# WRAM / AUX map (section 8.3)
TH_ROWS, W1_ROWS, W2_ROWS, HEAD_ROW0, HEAD_STRIDE = 0, 64, 320, 576, 128
BIT_TH, BIT_H1, BIT_H2 = 1000, 1001, 1002
T1_BASE, T2_BASE, FEAT_BASE, OUT_BASE, AFF_BASE, AFF_STRIDE = 0x020, 0x120, 0x220, 0x420, 0x500, 256
PROG = [  # flags, n_in, n_out, w_base, a_base, src, dst (entry 0's a_base and entry 3's w_base are patched by the RTL)
    (1, NFEAT, 0, TH_ROWS, FEAT_BASE, 0, BIT_TH),
    (0, NIN1, H1, W1_ROWS, T1_BASE, BIT_TH, BIT_H1),
    (0, H1, H2, W2_ROWS, T2_BASE, BIT_H1, BIT_H2),
    (2 | 4, H2, NOUT, HEAD_ROW0, 0, BIT_H2, OUT_BASE),
]
CELL_THR = [-8601, -5734, -2867, 0, 2868, 5735, 8602]
ROM_SCALE = 2457.6
AUX_ADDR, STAGE, COMMIT, CTRL = 0x1000, 0x4000, 0x4800, 0x0000
MOD_ALL = 255


def tanh_rom() -> list[int]:
    return [int(math.floor(ROM_SCALE * math.tanh((i - 512) / 64.0) + 0.5)) for i in range(1024)]


HARDCLIP_SHIFTS = (1, 2, 0)


def hardclip_rom(mod: int) -> list[int]:
    """Integer reference for ROM-free signed8 activation, Q2.13 output."""
    s = HARDCLIP_SHIFTS[mod]
    return [min(127, max(-128, y << s)) << 4 for y in range(-512, 512)]


def sat16(v: int) -> int:
    return max(-32768, min(32767, v))


def qcell(v: int) -> int:
    return sum(1 for t in CELL_THR if v >= t)


def kexp(m: int) -> int:
    """section 8.2: 0 if max >= 16384, 15 if max == 0, else 14 - floor(log2 max) (max = |t| of the s16-saturated words, |-32768| = 32768)"""
    if m == 0:
        return 15
    if m >= 16384:
        return 0
    return 14 - (m.bit_length() - 1)


def blk_sh(x: int, k: int) -> int:
    return x << k                                         # no overflow by construction


def ilog2p1(v: int) -> int:
    return (v + 1).bit_length() - 1


def snr_word(sig: int, noise: int) -> int:
    return max(-16, min(31, ilog2p1(sig) - ilog2p1(noise)))


def program_aux() -> dict[int, int]:
    aux = {}
    for e, p in enumerate(PROG):
        for k, v in enumerate(p + (0,)):
            aux[8 * e + k] = v
    return aux


class Network:
    """Integer model of a v3 image: thermometer thresholds, trunk, three heads with 2-word affine."""

    def __init__(self, rows: dict[int, int], aux: dict[int, int], activation: str = 'tanh'):
        # Default retains historical low-level API. Active training/golden
        # entrypoints select the activation from the image's explicit ABI.
        self.rows, self.aux = rows, aux
        if activation not in ('hardclip', 'tanh'):
            raise ValueError(f'unknown plane activation {activation}')
        self.activation = activation
        self.rom = tanh_rom() if activation == 'tanh' else None

        self.th = [[s16(rows.get(TH_ROWS + f, 0) >> (16 * k)) for k in range(L)] for f in range(NFEAT)]
        self.t1 = [s16(aux.get(T1_BASE + n, 0)) for n in range(H1)]
        self.t2 = [s16(aux.get(T2_BASE + n, 0)) for n in range(H2)]
        self.A = [[s16(aux.get(AFF_BASE + AFF_STRIDE * m + 2 * n, 0)) for n in range(NOUT)] for m in range(NHEAD)]
        self.B = [[s16(aux.get(AFF_BASE + AFF_STRIDE * m + 2 * n + 1, 0)) for n in range(NOUT)] for m in range(NHEAD)]

    def rom_for(self, mod: int) -> list[int]:
        return self.rom if self.activation == 'tanh' else hardclip_rom(mod)

    @classmethod
    def from_header(cls, hdr, rows, aux):
        return cls(rows, aux, activation_for_header(hdr))
    def rowbits(self, base: int, nbits: int) -> int:
        v = 0
        for c in range((nbits + VW - 1) // VW):
            v |= self.rows.get(base + c, 0) << (c * VW)
        return v

    def thermo(self, x: list[int]) -> int:
        bits = 0
        for f in range(NFEAT):
            for k in range(L):
                if x[f] >= self.th[f][k]:
                    bits |= 1 << (f * L + k)
        return bits

    def layer(self, a: int, n_in: int, n_out: int, w_base: int, thr: list[int] | None):
        nch = (n_in + VW - 1) // VW
        mask = (1 << n_in) - 1
        dots = [xnor_dot(a, self.rowbits(w_base + n * nch, n_in), mask) for n in range(n_out)]
        if thr is None:
            return dots
        bits = 0
        for n in range(n_out):
            if dots[n] >= thr[n]:
                bits |= 1 << n
        return bits

    def run(self, x: list[int], mod: int) -> list[int]:
        b0 = self.thermo(x)
        b1 = self.layer(b0, NIN1, H1, W1_ROWS, self.t1)
        b2 = self.layer(b1, H1, H2, W2_ROWS, self.t2)
        return self.layer(b2, H2, NOUT, HEAD_ROW0 + HEAD_STRIDE * mod, None)

    def finalise(self, dots: list[int], mod: int) -> list[int]:
        out = []
        rom = self.rom_for(mod)
        for n, dot in enumerate(dots):
            acc = dot * self.A[mod][n] + 64 * self.B[mod][n]
            y = max(-512, min(511, acc >> 12))
            out.append(rom[y + 512])
        return out


def age_words(fp: FrameParams, l: int, g: int) -> list[int]:
    """feature v4: 2 age - 3 of the classes of combs j = 0..3 of group g, c_j = (26 g + j) mod 4"""
    return [2 * fp.class_age((26 * g + j) % 4, l) - 3 for j in range(4)]


def features(table: list[tuple[int, int]], l: int, drift: int, g: int, mod: int, snr: int, fp: FrameParams | None = None) -> list[int]:
    """63 hardware feature words of group g (section 9): block-floating table, k, age(c0), drift, 2g-7, x_snr, one-hot,
    age(c1..c3) (fp: pilot pattern; None = comb4 without TS, where age(c0) is the v3 phase word)"""
    fp = fp or FrameParams(10, 72, USED, [1] * 5 + [0] * 5)
    ent = [(sat16(re), sat16(im)) for re, im in table[GCOMB * g:GCOMB * (g + 1)]]
    k = kexp(max(max(abs(re), abs(im)) for re, im in ent))
    x = []
    for re, im in ent:
        x += [blk_sh(re, k), blk_sh(im, k)]
    ag = age_words(fp, l, g)
    oh = [1 if mod == m else -1 for m in range(3)]
    x += [k, ag[0], drift, 2 * g - 7, snr] + oh + ag[1:]
    assert len(x) == NFEAT
    return x


def rand_image(rnd: random.Random, zero: bool) -> tuple[dict[int, int], dict[int, int]]:
    rows: dict[int, int] = {}
    aux = program_aux()
    for f in range(NFEAT):
        if f < 52:
            th = sorted(rnd.randrange(-32768, 32768) for _ in range(L))
        elif f == 52:
            th = sorted(rnd.choice([0, 1, 2, 3, 5, 7, 9, 12, 15, 16]) for _ in range(L))
        elif f == 53:
            th = sorted(rnd.choice([-4, -3, -2, -1, 0, 1, 2, 3, 4]) for _ in range(L))
        elif f == 54:
            th = sorted(rnd.randrange(-6000, 6001) for _ in range(L))
        elif f == 55:
            th = sorted(rnd.choice([-8, -7, -5, -3, -1, 1, 3, 5, 7, 8]) for _ in range(L))
        elif f == 56:
            th = sorted(rnd.choice([-17, -16, -5, 0, 2, 4, 6, 8, 20, 31, 32]) for _ in range(L))
        else:
            th = sorted(rnd.choice([-2, -1, 0, 1, 2, 15]) for _ in range(L))
        row = 0
        for k in range(L):
            row |= (th[k] & 0xFFFF) << (16 * k)
        rows[TH_ROWS + f] = row
    for n in range(H1):
        rows[W1_ROWS + n] = rnd.getrandbits(VW)
    for n in range(H2):
        rows[W2_ROWS + n] = rnd.getrandbits(VW)
    for m in range(NHEAD):
        for n in range(NOUT):
            rows[HEAD_ROW0 + HEAD_STRIDE * m + n] = rnd.getrandbits(VW)
    for n in range(H1):
        aux[T1_BASE + n] = rnd.randrange(-40, 41)
    for n in range(H2):
        aux[T2_BASE + n] = rnd.randrange(-40, 41)
    for m in range(NHEAD):
        for n in range(NOUT):
            A = 0 if zero else rnd.randrange(-12000, 12001)
            B = 0 if zero else rnd.randrange(-20000, 20001)
            if not zero and rnd.random() < 0.1:
                A = rnd.choice([32767, -32768])
            aux[AFF_BASE + AFF_STRIDE * m + 2 * n] = A & 0xFFFF
            aux[AFF_BASE + AFF_STRIDE * m + 2 * n + 1] = B & 0xFFFF
    return rows, aux


class Script:
    def __init__(self) -> None:
        self.lines: list[str] = []

    def op(self, op: int, a: int = 0, d: int = 0) -> None:
        self.lines.append(f"{op & 0xFF:02x}{a & 0xFFFF:04x}{d & ((1 << 104) - 1):026x}")

    def bus(self, addr: int, data: int) -> None:
        self.op(0x00, addr, data & 0xFFFFFFFF)

    def load_image(self, rows: dict[int, int], aux: dict[int, int]) -> None:
        for row in sorted(rows):
            bits = rows[row]
            for k in range(VW // 32):
                self.bus(STAGE + k, (bits >> (32 * k)) & 0xFFFFFFFF)
            self.bus(COMMIT, row)
        for a in sorted(aux):
            self.bus(AUX_ADDR + a, aux[a] & 0xFFFF)


def axi_script(rows: dict[int, int], aux: dict[int, int]) -> list[tuple[int, int]]:
    """Register writes (byte address offset, data) that load the image through BNN_ADDR/BNN_DATA/BNN_OP (regs 41..43)."""
    R_ADDR, R_DATA, R_OP = 41 * 4, 42 * 4, 43 * 4
    w = [(R_ADDR, STAGE)]
    for row in sorted(rows):
        bits = rows[row]
        for k in range(VW // 32):
            w.append((R_DATA, (bits >> (32 * k)) & 0xFFFFFFFF))
        w.append((R_OP, 0x80000000 | row))
    prev = None
    for a in sorted(aux):
        if prev is None or a != prev + 1:
            w.append((R_ADDR, AUX_ADDR + a))
        w.append((R_DATA, aux[a] & 0xFFFF))
        prev = a
    return w


debug_aux = True


def gen_symbols(sc: Script, net: Network, rnd: random.Random, nsym: int, ctrl_zero: bool, mods: list[int],
                expect: bool = True, owned: bool = False, fp: FrameParams | None = None) -> int:
    """Random table / equaliser stimulus for nsym symbols (modulation drawn from `mods` per symbol) with frame syncs.
    owned: the wrapper already captured a symbol since enable (its frame syncs go through the wrapper, else direct);
    expect=False: stimulus only (symbol abandoned by a soft reset), frame syncs still expected when owned."""
    n_exp = 0
    l = rnd.randrange(1, 14)
    for s in range(nsym):
        if l == 1 or s == 0:
            sc.op(0x24)
            if s != 0 or owned:
                sc.op(0x31)
        if fp and fp.is_full_ts(l):
            l = 2                                     # a full TS carries no data: kbnn_rx_top does not pass it to the wrapper
        mod = rnd.choice(mods)
        sc.op(0x13, mod)
        filled = 0 if (s == 0 and rnd.random() < 0.5) else 1
        drift = rnd.randrange(-32768, 32768) if rnd.random() < 0.5 else rnd.randrange(-3000, 3001)
        noise = rnd.choice([0, rnd.randrange(0, 1 << 10), rnd.randrange(0, 1 << 20), rnd.randrange(0, 1 << 32)])
        sig = rnd.choice([0, rnd.randrange(0, 1 << 12), rnd.randrange(0, 1 << 24), rnd.randrange(0, 1 << 32)])
        scale_t = rnd.choice([300, 3000, 24000, 131071])
        table = []
        for m in range(NCOMB):
            if rnd.random() < 0.1:
                re, im = rnd.randrange(-131072, 131072), rnd.randrange(-131072, 131072)
            else:
                re, im = rnd.randrange(-scale_t, scale_t + 1), rnd.randrange(-scale_t, scale_t + 1)
            table.append((re, im))
            sc.op(0x20, m, ((re & 0x3FFFF) << 18) | (im & 0x3FFFF))
        sc.op(0x21, l, (filled << 80) | ((drift & 0xFFFF) << 64) | ((noise & 0xFFFFFFFF) << 32) | (sig & 0xFFFFFFFF))
        res = []
        hscale = rnd.choice([300, 3000, 24000, 131071])
        for u in range(USED):
            pilot = int(fp.is_pilot(u, l)) if fp else int((u % 12) == 3 * (l % 4))
            scale = rnd.choice([3000, 9000, 14000, 32767])
            re, im = rnd.randrange(-scale, scale + 1), rnd.randrange(-scale, scale + 1)
            w = rnd.choice([rnd.randrange(0, 64), rnd.randrange(0, 4000), rnd.randrange(0, 65536)])
            hre, him = rnd.randrange(-hscale, hscale + 1), rnd.randrange(-hscale, hscale + 1)
            sc.op(0x22, u, ((hre & 0x3FFFF) << 67) | ((him & 0x3FFFF) << 49) | (pilot << 48) | ((re & 0xFFFF) << 32) | ((im & 0xFFFF) << 16) | w)
            res.append((u, pilot, re, im, w))
        sc.op(0x23)
        snr = snr_word(sig, noise)
        tables, feats, dots7 = [], [], None
        for g in range(GROUPS):
            x = features(table, l, drift, g, mod, snr, fp)
            feats.append(x)
            dots = net.run(x, mod)
            if g == GROUPS - 1:
                dots7 = dots
            tables.append(net.finalise(dots, mod))
        for (u, pilot, re, im, w) in res:
            if pilot:
                continue
            cell = 8 * qcell(re) + qcell(im)
            d_i, d_q = tables[u // GSC][2 * cell], tables[u // GSC][2 * cell + 1]
            if ctrl_zero or not filled:
                d_i = d_q = 0
            if expect:
                sc.op(0x30, u, (l << 48) | ((sat16(re + d_i) & 0xFFFF) << 32) | ((sat16(im + d_q) & 0xFFFF) << 16) | w)
                n_exp += 1
        if expect and debug_aux:          # after the replay: AUX feature words of every group and the raw dots of group 7
            for g in range(GROUPS):
                for f in range(NFEAT):
                    sc.op(0x32, FEAT_BASE + NFEAT * g + f, feats[g][f] & 0xFFFF)
            for n in range(NOUT):
                sc.op(0x32, OUT_BASE + n, dots7[n] & 0xFFFF)
            sc.op(0x32, 0x1B, (HEAD_ROW0 + HEAD_STRIDE * mod) & 0xFFFF)
        l = l + 1 if l < 13 else 1
    return n_exp


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "..", "vectors"))
    ap.add_argument("--seed", type=int, default=5)
    ap.add_argument("--symbols", type=int, default=3)
    ap.add_argument("--image", default=None, help=".kbd image (feature spec v3) instead of a random multi-head one")
    ap.add_argument("--activation", choices=("hardclip", "tanh"),
                    help="default hardclip for random images; from KBD header when image supplied")
    ap.add_argument("--modulation", type=int, choices=range(3),help="only generate symbol stimulus for this modulation")
    ap.add_argument("--zero", action="store_true", help="random image with zero affine constants (all deltas 0)")
    ap.add_argument("--ctrl-zero", action="store_true", help="set BNN_CTRL.zero_delta")
    ap.add_argument("--rom", default=None, help="write the tanh ROM hex file here and exit")
    ap.add_argument("--save-image", default=None)
    ap.add_argument("--axi", default=None, help="write the image as AXI register writes (hex: addr16 data32 per line)")
    ap.add_argument("--eng", default=None, help="write the image as raw engine bus writes (hex: addr16 data32 per line)")
    ap.add_argument("--swap", action="store_true", help="after the first symbols: disable mid-network, reload another random image, re-enable")
    ap.add_argument("--rs", type=int, default=0, help="pilot pattern (docs/TDD.md section 2), = the tb's RS / TS parameters")
    ap.add_argument("--ts", type=int, default=1, help="1 = sync TS (the only pattern of the RTL since v0x0007_2000)")
    args = ap.parse_args()
    if args.rom:
        with open(args.rom, "w") as fh:
            fh.write("\n".join(f"{v & 0xFFFF:04x}" for v in tanh_rom()) + "\n")
        print(f"wrote {args.rom}")
        return
    rnd = random.Random(args.seed)
    if args.image:
        hdr, rows, aux = read_kbd(args.image)
        print(f"image {args.image}: {hdr}")
        assert hdr["feature_spec_version"] == 4 and hdr["n_features"] == NFEAT and hdr["n_outputs"] == NOUT, "not a v4 image"
        mod = hdr["mod"]
        activation = activation_for_header(hdr)
        if args.activation and args.activation != activation:
            ap.error(f"image requires {activation}, cannot override its activation ABI")
    else:
        activation = args.activation or 'hardclip'
        rows, aux = rand_image(rnd, args.zero)
        mod = MOD_ALL
        if args.save_image:
            write_kbd(args.save_image, dict(mod=mod, feature_spec_version=4, hw_version_min=0x00080000 if activation=="hardclip" else 0x00070000, n_features=NFEAT), rows, aux)
            print(f"wrote {args.save_image}")
    if args.axi:
        with open(args.axi, "w") as fh:
            for a, d in axi_script(rows, aux):
                fh.write(f"{a:04x} {d:08x}\n")
        print(f"wrote {args.axi}")
    if args.eng:
        sc0 = Script(); sc0.load_image(rows, aux)
        with open(args.eng, "w") as fh:
            for ln in sc0.lines:
                fh.write(f"{ln[2:6]} {ln[-8:]}\n")
        print(f"wrote {args.eng}")
    if args.axi or args.eng:
        return
    net = Network(rows, aux, activation)
    sc = Script()
    sc.load_image(rows, aux)
    code = 0xF if mod == MOD_ALL else mod
    mods = [0, 1, 2] if mod == MOD_ALL else [mod]
    if args.modulation is not None:
        if args.modulation not in mods:ap.error("modulation incompatible with image")
        mods = [args.modulation]
    ctrl = 1 | (2 if args.ctrl_zero else 0) | (code << 8)
    sc.op(0x10, mods[0], ctrl)
    fp = FrameParams(10, 72, USED, [1] * 5 + [0] * 5, rs=args.rs, ts=args.ts)
    n_exp = gen_symbols(sc, net, rnd, args.symbols, args.ctrl_zero, mods, fp=fp)
    if args.swap:
        gen_symbols(sc, net, rnd, 1, args.ctrl_zero, mods, expect=False, owned=True, fp=fp)
        sc.op(0x40, 0, 3000)
        sc.op(0x10, mods[0], ctrl & ~1)
        sc.op(0x12)
        rows2, aux2 = rand_image(random.Random(args.seed + 1000), False)
        sc.load_image(rows2, aux2)
        sc.op(0x10, mods[0], ctrl)
        n_exp += gen_symbols(sc, Network(rows2, aux2, activation), rnd, args.symbols, args.ctrl_zero, mods, fp=fp)
    sc.op(0xFF)
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "bnn_dec_prog.hex")
    with open(path, "w") as fh:
        fh.write("\n".join(sc.lines) + "\n")
    print(f"wrote {len(sc.lines)} ops ({args.symbols} symbols, {n_exp} expected REs, "
          f"{'image ' + args.image if args.image else 'random multi-head image'}) to {path}")


if __name__ == "__main__":
    main()
