#!/usr/bin/env python3
"""Layer diagram of the pilot-history neural soft demapper (RBD1 compact-history model, nn/models/compact_history):
the model evaluated for each I or Q axis on the left, the runtime engine in the FPGA on the right.
Run: python3 draw_soft_demapper.py -> soft_demapper.png"""
from draw_model import box, cx, bottom, top, right, midy, GAP
from draw_modem import Diagram, BLUE, GREEN, GOLD, PURPLE, GRAY, MUTED, TEAL

XL, WL = 40, 640
XR, WR = 760, 600


def main():
    d = Diagram('Pilot-history neural soft demapper | model and FPGA runtime engine',
                'equalized I/Q + reliability + local pilot history → signed 6-bit LLRs; one shared model per modulation, run once per axis', 800)
    d.text(XL, 100, 'Model, evaluated for the I axis and for the Q axis', 17, True)
    d.text(XR, 100, 'Runtime engine in the FPGA', 17, True)

    y = 115
    inp = box(d, XL, y, WL, 'inputs per tone', 'equalized I, Q (s16)  •  reliability W (u16)  •  pilot-history record of the nearest comb', fill=GRAY)
    y = bottom(inp) + 26
    wa = 250
    axis = box(d, XL, y, wa, 'axis thermometer', 'q = sat8((x + 64) >> 7)', ['|q| against 48 fixed cutpoints', '48 bits (skip path)'], GOLD)
    ctx = box(d, XL + wa + GAP, y, WL - wa - GAP, 'context encoder: 15 features, 45 bits',
              'comparisons against training-set thresholds',
              ['|axis|, |other axis| (10)  •  W bin (3)  •  sign, I/Q tag (2)',
               'pilot change (6)  •  neighbor-comb change (6)',
               'comb-filter residual (7)  •  phase drift (4)',
               'pilot age, valid (4)  •  previous-tone W change (3)'], GOLD)
    y = max(bottom(axis), bottom(ctx)) + 26
    hid = box(d, XL + wa + GAP, y, WL - wa - GAP, 'binary context layer', '8 neurons  •  8 × 45 weights of ±1  •  8 thresholds',
              ['XNOR + population count, hard ±1 output'], GREEN)
    y = bottom(hid) + 26
    cat = box(d, XL, y, WL, 'concatenate', '48 thermometer bits + 8 context bits = 56-bit activation', fill=GRAY)
    y = bottom(cat) + GAP
    head = box(d, XL, y, WL, 'signed 8-bit head', 'per (bit pair, W bin): 56 × int8 + one int32 bias',
               ['4 W bins  •  1 / 2 / 3 bit pairs  →  224 / 448 / 672 weight bytes (QPSK / 16-QAM / 64-QAM)'], PURPLE)
    y = bottom(head) + GAP
    out = box(d, XL, y, WL, 'round, restore sign, saturate', '(sum + 4) >> 3  •  bit pair 0 takes the sign of q  •  clip to signed 6 bits', fill=PURPLE)
    d.line((XL + wa / 2, bottom(inp)), (XL + wa / 2, top(axis)))
    d.line((cx(ctx), bottom(inp)), (cx(ctx), top(ctx)))
    d.line((cx(ctx), bottom(ctx)), (cx(hid), top(hid)))
    d.line((cx(axis), bottom(axis)), (cx(axis), top(cat)))
    d.line((cx(hid), bottom(hid)), (cx(hid), top(cat)))
    d.line((cx(cat), bottom(cat)), (cx(cat), top(head)))
    d.line((cx(head), bottom(head)), (cx(head), top(out)))
    tot = box(d, XL, bottom(out) + 24, WL, 'Program per modulation, uploaded through registers at run time',
              'QPSK 501 B  •  16-QAM 813 B  •  64-QAM 1,125 B', fill='#f8fafc')

    y = 115
    fifo = box(d, XR, y, WR, 'tone FIFO', '1,024 entries × 66 b: context word, quantized I/Q, W bin, mask, modulation',
               ['decouples the equalizer burst from the engine'], GOLD)
    y = bottom(fifo) + GAP
    bw = (WR - 2 * GAP) / 3
    banks = [box(d, XR + m * (bw + GAP), y, bw, f'{n} bank', '32 × 256 b weights', ['128 × 16 b descriptors', 'and auxiliary words'], BLUE, 13, 11.5)
             for m, n in enumerate(('QPSK', '16-QAM', '64-QAM'))]
    y = bottom(banks[0]) + 30
    lanes = box(d, XR, y, WR, 'four 64-bit XNOR / population-count lanes', 'context layer: 4 neurons per clock, 2 clocks per axis',
                ['head: 8 weight bit planes per bit pair, 4 per clock; factors 1, 2, 4, 8, 16, 32, 64, −128'], GREEN)
    d.line((cx(fifo), bottom(fifo)), (cx(fifo), top(banks[1])), arrow=False)
    yb = bottom(banks[0]) + 15
    d.line((cx(banks[0]), yb), (cx(banks[-1]), yb), arrow=False)
    for b in banks:
        d.line((cx(b), bottom(b)), (cx(b), yb), arrow=False)
    d.line((cx(lanes), yb), (cx(lanes), top(lanes)))
    y = bottom(lanes) + GAP
    acc = box(d, XR, y, WR, 'accumulate, round, saturate', 'bias − Σw + 2·Σ(w·a), half-up shift by 3, signed 6-bit clip', fill=PURPLE)
    d.line((cx(lanes), bottom(lanes)), (cx(acc), top(acc)))
    y = bottom(acc) + GAP
    io = box(d, XR, y, WR, 'output', '2 / 4 / 6 signed 6-bit LLRs per tone → deframer and LDPC decoder', fill=GRAY)
    d.line((cx(acc), bottom(acc)), (cx(io), top(io)))
    y = bottom(io) + GAP
    tim = box(d, XR, y, WR, 'Time per tone at 100 MHz', 'QPSK 10 clocks  •  16-QAM 14 clocks  •  64-QAM 18 clocks',
              ['572 data tones of one symbol: 5,710 / 7,994 / 10,278 clocks; symbol period 14,270 clocks'], '#f8fafc')
    d.line((right(tot), midy(tot)), (XR - 30, midy(tot)), (XR - 30, midy(banks[0])), (banks[0][0], midy(banks[0])), dashed=True, color=TEAL)
    yf = max(bottom(tot), bottom(tim)) + 36
    d.label(30, yf, 'Gray: inputs, outputs     Gold: encoders and buffers     Green: binary layers     Purple: integer arithmetic     Blue: loaded model memory     Dashed teal: model upload', size=13)
    d.save('soft_demapper')


if __name__ == '__main__':
    main()
