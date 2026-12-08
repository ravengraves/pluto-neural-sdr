#!/usr/bin/env python3
"""Layer diagram of the neural soft demapper program (pluto-neural-llr-v1): layers with shapes and parameter sizes on the
left, the compiled lookup table the FPGA holds on the right. Run: python3 draw_soft_demapper.py -> soft_demapper.png"""
from draw_model import box, cx, bottom, top, right, midy, down, fanout, fanin, GAP
from draw_modem import Diagram, BLUE, GREEN, GOLD, PURPLE, GRAY, RED, INK, MUTED, TEAL

XL, WL = 40, 560
XR, WR = 700, 560


def main():
    d = Diagram('Neural soft demapper | program layers and compiled table',
                'signed 8-bit max-log LLR + 2-bit reliability bin + Gray bit pair → signed 6-bit LLR', 690)
    d.text(XL, 100, 'Program as trained  (shape • parameters)', 17, True)
    d.text(XR, 100, 'Compiled table  (bits on the FPGA)', 17, True)

    y = 115
    inp = box(d, XL, y, WL, 'inputs', 'x: s8 LLR  •  bin: 2 b (weight < 16 / 64 / 256 / ≥256)  •  pair: 0..mod', fill=GRAY)
    y = bottom(inp) + GAP
    sgn = box(d, XL, y, WL - 150, '|x|, sign(x)', 'm: 0..128  •  s: ±1', fill=GRAY)
    y = bottom(sgn) + GAP
    thermo = box(d, XL, y, WL - 150, 'thermometer encode', '20 bipolar bits (39 for 64-QAM)  •  u8 levels (fixed)', fill=GOLD)
    y = bottom(thermo) + GAP
    bin_ = box(d, XL, y, WL - 150, 'binary dense, all +1 weights', '20 bits (39 for 64-QAM)  •  s16 thresholds (fixed)', fill=GREEN)
    y = bottom(bin_) + GAP
    head = box(d, XL, y, WL - 150, 'int8 dense head, >> 4', 'per (pair, bin): 20 or 39 × int8 + 1 × int32 bias',
               ['QPSK 80 B,  16-QAM 160 B,  64-QAM 468 B', 'the only learned parameters'], PURPLE)
    y = bottom(head) + GAP
    out = box(d, XL, y, WL - 150, 'clip 0..32, × sign, saturate', 'y: s6 LLR', fill=PURPLE)
    for a, b in ((inp, sgn), (sgn, thermo), (thermo, bin_), (bin_, head), (head, out)):
        d.line((cx(sgn), bottom(a)), (cx(sgn), top(b)))
    xb = XL + WL - 40
    d.line((xb, bottom(inp)), (xb, midy(head)), (right(head), midy(head)))
    d.text(xb + 6, bottom(inp) + 40, 'bin, pair', 11, color=MUTED)
    d.text(xb + 6, bottom(inp) + 54, 'select row', 11, color=MUTED)
    xs = XL + WL - 110
    d.line((right(sgn), midy(sgn)), (xs, midy(sgn)), (xs, midy(out)), (right(out), midy(out)))
    d.text(xs + 6, midy(sgn) + 18, 's', 11, color=MUTED)
    tot = box(d, XL, bottom(out) + 24, WL, 'Learned total per modulation', 'QPSK 80 B  •  16-QAM 160 B  •  64-QAM 468 B  (+ 4–12 int32 bias)', fill='#f8fafc')

    y = 115
    bw = (WR - 2 * GAP) / 3
    tabs = []
    for m, name in enumerate(('QPSK', '16-QAM', '64-QAM')):
        x = XR + m * (bw + GAP)
        w = 6 * (m + 1)
        tabs.append(box(d, x, y, bw, f'{name} table', f'1,024 × {w} b', [f'= {1024 * w:,} b', 'row = bin·256 + u8(x)', f'word = {m + 1} × s6 (pairs)', 'block RAM'], BLUE, 13, 11.5))
    y = bottom(tabs[0]) + 30
    sel = box(d, XR, y, WR - 150, 'lookup', 'address = {modulation, bin, x}  •  1 tone per clock', fill=BLUE)
    mc = box(d, right(sel) + GAP, y, 150 - GAP, 'modulation, bin', '2 b + 2 b', fill=GRAY, tsize=13, ssize=11.5)
    fanin(d, tabs, sel)
    d.line((mc[0], midy(mc)), (right(sel), midy(mc)))
    y = bottom(sel) + GAP
    io = box(d, XR, y, WR, 'output', '6 × s6 LLR per tone = 36 b → LDPC deframer', fill=GRAY)
    d.line((cx(io), bottom(sel)), (cx(io), top(io)))
    rtot = box(d, XR, bottom(io) + 24, WR, 'Total  6,144 + 12,288 + 18,432 = 36,864 b', 'stored as three 6-bit banks, one per bit pair; no arithmetic at run time', fill='#f8fafc')

    d.line((right(tot), midy(tot)), (XR - 50, midy(tot)), (XR - 50, midy(tabs[0])), (tabs[0][0], midy(tabs[0])), dashed=True, color=TEAL)
    d.text(XR - 42, midy(tot) - 8, 'compile all 1,024 inputs', 11, color=TEAL)
    yf = max(bottom(tot), bottom(rtot)) + 36
    d.label(30, yf, 'Gray: inputs, outputs, selection     Gold: thermometer encoding     Green: binary layers     Purple: integer arithmetic     Blue: stored tables     Dashed teal: compile', size=13)
    d.save('soft_demapper')


if __name__ == '__main__':
    main()
