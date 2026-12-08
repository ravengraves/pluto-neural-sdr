#!/usr/bin/env python3
"""Layer diagram of the deployed symbol-correction plane model (dec_all_heads4_v9_tdd): Keras layers with output
shape, parameter count and trainability on the left; the folded binary engine image, block by block with its size in
bits, on the right. Run: python3 draw_model.py -> model_fold.png"""
from draw_modem import Diagram, BLUE, GREEN, GOLD, PURPLE, GRAY, RED, INK, MUTED, TEAL

XL, WL = 40, 560
XR, WR = 700, 560
GAP = 12


def box(d, x, y, w, title, sub, lines=(), fill=BLUE, tsize=14, ssize=12.5):
    h = 30 + (18 if sub else 0) + 16 * len(lines) + 6
    d.rect(x, y, w, h, fill)
    d.text(x + 9, y + 20, title, tsize, True)
    yy = y + 20
    if sub:
        yy += 18; d.text(x + 9, yy, sub, ssize)
    for s in lines:
        yy += 16; d.text(x + 9, yy, s, 11.5, color=MUTED)
    return (x, y, w, h)


def cx(b): return b[0] + b[2] / 2
def bottom(b): return b[1] + b[3]
def top(b): return b[1]
def right(b): return b[0] + b[2]
def midy(b): return b[1] + b[3] / 2


def down(d, a, b):
    d.line((cx(a), bottom(a)), (cx(b), top(b)))


def fanout(d, src, dsts):
    yb = bottom(src) + 13
    d.line((cx(src), bottom(src)), (cx(src), yb), arrow=False)
    d.line((cx(dsts[0]), yb), (cx(dsts[-1]), yb), arrow=False)
    for b in dsts:
        d.line((cx(b), yb), (cx(b), top(b)))


def fanin(d, srcs, dst):
    yb = bottom(srcs[0]) + 15
    d.line((cx(srcs[0]), yb), (cx(srcs[-1]), yb), arrow=False)
    for b in srcs:
        d.line((cx(b), bottom(b)), (cx(b), yb), arrow=False)
    d.line((cx(dst), yb), (cx(dst), top(dst)))


def main():
    d = Diagram('Symbol-correction plane | Keras layers and folded binary image',
                'dec_all_heads4_v9_tdd • 63 receiver features → 8×8 ΔI/ΔQ correction table per 78-subcarrier group', 1020)
    d.text(XL, 100, 'Keras model  (output shape • params • trainable)', 17, True)
    d.text(XR, 100, 'Folded binary image  (bits on the FPGA)', 17, True)

    # ---------------- left: keras
    y = 115
    feat = box(d, XL, y, WL, 'features  Input', '(None, 63)  •  0  •  –', fill=GRAY)
    y = bottom(feat) + GAP
    th = box(d, XL, y, WL, 'thermometer_binary_input  ThermometerBinaryInput', '(None, 252)  •  0  •  –', ['4 levels per feature'], GOLD)
    y = bottom(th) + GAP
    l1 = box(d, XL, y, WL, 'xnor_binary_dense  XNORBinaryDense (bipolar)', '(None, 256)  •  66,028  •  Y',
             ['kernel 252×256, bias 256, affine_norm 5×252'], GREEN)
    y = bottom(l1) + GAP
    l2 = box(d, XL, y, WL, 'xnor_binary_dense_1  XNORBinaryDense (bipolar)', '(None, 256)  •  67,072  •  Y',
             ['kernel 256×256, bias 256, affine_norm 5×256'], GREEN)
    for a, b in ((feat, th), (th, l1), (l1, l2)):
        down(d, a, b)
    y = bottom(l2) + 26
    bw = (WL - 2 * GAP) / 3
    heads, bns, tanhs = [], [], []
    for m in range(3):
        x = XL + m * (bw + GAP)
        h = box(d, x, y, bw, f'mod{m}_out', '(None, 128) • 33,920 • Y', ['XNORBinaryDense (raw)', 'kernel 256×128'], GREEN, 13, 11.5)
        b = box(d, x, bottom(h) + GAP, bw, f'mod{m}_bn', '(None, 128) • 512 • Y', ['BatchNormalization'], PURPLE, 13, 11.5)
        t = box(d, x, bottom(b) + GAP, bw, f'mod{m}_tanh', '(None, 128) • 0 • –', ['TanhScale 0.3'], PURPLE, 13, 11.5)
        heads.append(h); bns.append(b); tanhs.append(t)
        down(d, h, b); down(d, b, t)
    fanout(d, l2, heads)
    y = bottom(tanhs[0]) + 30
    sel = box(d, XL, y, WL - 150, 'mod_select  ModSelect', '(None, 128)  •  0  •  –', fill=GRAY)
    modsel = box(d, right(sel) + GAP, y, 150 - GAP, 'modsel  Input', '(None, 3) • 0 • –', fill=GRAY, tsize=13, ssize=11.5)
    fanin(d, tanhs, sel)
    d.line((modsel[0], midy(modsel)), (right(sel), midy(modsel)))
    y = bottom(sel) + 30
    app = box(d, XL, y, WL - 230, 'table_apply  TableApply', '(None, 78, 2)  •  0  •  –', fill=BLUE)
    eqb = box(d, right(app) + GAP, y, 230 - GAP, 'eq, onehot  Input', '(None, 78, 2), (None, 78, 64)', fill=GRAY, tsize=13, ssize=11.5)
    d.line((cx(app), bottom(sel)), (cx(app), top(app)))
    d.line((eqb[0], midy(eqb)), (right(app), midy(eqb)))
    tot = box(d, XL, bottom(app) + 24, WL, 'Total 236,396 params  (233,076 trainable)', 'float32: 923 KB', fill='#f8fafc')

    # ---------------- right: folded image
    y = 115
    fw = box(d, XR, y, WR, 'Feature words (runtime input)', '63 × s16 = 1,008 b', fill=GRAY)
    y = bottom(fw) + GAP
    rth = box(d, XR, y, WR, 'Thermometer thresholds', '63 × 4 × s16 = 4,032 b  (63 rows, 16,128 b in RAM)', fill=GOLD)
    y = bottom(rth) + GAP
    rl1 = box(d, XR, y, WR, 'Layer 1  binary weights 256 × 252', '64,512 b  +  256 × s16 thresholds = 4,096 b', ['256 RAM rows = 65,536 b'], GREEN)
    y = bottom(rl1) + GAP
    rl2 = box(d, XR, y, WR, 'Layer 2  binary weights 256 × 256', '65,536 b  +  256 × s16 thresholds = 4,096 b', ['256 RAM rows'], GREEN)
    for a, b in ((fw, rth), (rth, rl1), (rl1, rl2)):
        down(d, a, b)
    y = bottom(rl2) + 26
    bw2 = (WR - 2 * GAP) / 3
    rheads, raffs = [], []
    for m in range(3):
        x = XR + m * (bw2 + GAP)
        h = box(d, x, y, bw2, f'Head {m}  128 × 256', '32,768 b', ['128 RAM rows'], GREEN, 13, 11.5)
        a = box(d, x, bottom(h) + GAP, bw2, f'Affine {m}  A16, B16', '128 × 2 × s16 = 4,096 b', ['BN + bias folded in'], PURPLE, 13, 11.5)
        rheads.append(h); raffs.append(a); down(d, h, a)
    fanout(d, rl2, rheads)
    y = bottom(raffs[0]) + 30
    rsel = box(d, XR, y, WR - 150, 'Head select', 'by modulation (patched base addresses)', fill=GRAY)
    mcs = box(d, right(rsel) + GAP, y, 150 - GAP, 'mcs_mod', '2 b', fill=GRAY, tsize=13, ssize=11.5)
    fanin(d, raffs, rsel)
    d.line((mcs[0], midy(mcs)), (right(rsel), midy(mcs)))
    y = bottom(rsel) + GAP
    fin = box(d, XR, y, WR, 'tanh ROM', '1,024 × 16 b = 16,384 b  (constant in the bitstream)', fill=BLUE)
    d.line((cx(rsel), bottom(rsel)), (cx(rsel), top(fin)))
    y = bottom(fin) + GAP
    rapp = box(d, XR, y, WR - 230, 'Table apply', '78 × 2 × s16 in / out', fill=BLUE)
    eqr = box(d, right(rapp) + GAP, y, 230 - GAP, 'equalised I/Q', '78 × 2 × s16 + cell', fill=GRAY, tsize=13, ssize=11.5)
    d.line((cx(rapp), bottom(fin)), (cx(rapp), top(rapp)))
    d.line((eqr[0], midy(eqr)), (right(rapp), midy(eqr)))
    rtot = box(d, XR, bottom(rapp) + 24, WR, 'Image total  266,496 b = 33,312 bytes', '228,352 binary weights + 512 s16 thresholds + 768 affine words + program',
               ['959 × 256-bit RAM rows (245,504 b) + 1,312 × 16-bit AUX words (20,992 b);  28× below float32'], '#f8fafc')

    # ---------------- fold arrows
    def fold(a, b, label):
        d.line((right(a), midy(a)), (b[0], midy(b)), dashed=True, color=TEAL)
        tw = d.c.text_extents(label).x_advance + 8
        x0, y0 = (right(a) + b[0]) / 2, (midy(a) + midy(b)) / 2
        d.rect(x0 - tw / 2, y0 - 9, tw, 14, '#ffffff', '#ffffff', 0.5)
        d.text(x0, y0 + 2, label, 11, center=True, color=TEAL)
    fold(th, rth, 'thresholds')
    fold(l1, rl1, 'sign + T')
    fold(l2, rl2, 'sign + T')
    fold(heads[2], rheads[0], 'sign')
    fold(bns[2], raffs[0], 'BN → A, B')
    fold(tanhs[2], fin, 'ROM')
    yf = max(bottom(tot), bottom(rtot)) + 36
    d.label(30, yf, 'Gray: inputs, outputs, selection     Gold: thermometer encoding     Green: binary layers     Purple: integer arithmetic     Blue: stored tables     Dashed teal: what folds into what', size=13)
    d.save('model_fold')


if __name__ == '__main__':
    main()
