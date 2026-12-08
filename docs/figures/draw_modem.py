#!/usr/bin/env python3
"""Fixed-layout block diagram of the Pluto OFDM modem engine (TX and RX chains). Pycairo, no data inputs.
Style after the janestasic docs/figures/draw.py Diagram helper. Run: python3 draw_modem.py  -> modem_engine.png"""
import math
from pathlib import Path

import os
import cairo

INK, MUTED, TEAL = '#24354a', '#64748b', '#157b83'
BLUE, GREEN, GOLD, PURPLE, GRAY, RED = '#e2eefb', '#e1f2e9', '#fff1d5', '#eee7f8', '#eef1f4', '#fbe3e3'


class Diagram:
    def __init__(self, title, subtitle, height):
        self.w, self.h = 1400, height
        # Drawn once onto a recording surface, then replayed to PNG (README) and, when PAPER_FIG_DIR is
        # set, to a vector PDF without the title and subtitle (those go in the paper's caption).
        self.surface = cairo.RecordingSurface(cairo.CONTENT_COLOR_ALPHA, cairo.Rectangle(0, 0, self.w, height))
        self.c = cairo.Context(self.surface)
        self.paper = os.environ.get('PAPER_FIG_DIR')
        if not self.paper:
            self.text(30, 37, title, 27, bold=True)
            self.text(30, 63, subtitle, 16, color=MUTED)

    def color(self, h):
        self.c.set_source_rgb(*(int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)))

    def text(self, x, y, s, size=17, bold=False, center=False, color=INK):
        self.color(color)
        self.c.select_font_face('DejaVu Sans', cairo.FONT_SLANT_NORMAL,
                                cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
        self.c.set_font_size(size)
        if center:
            x -= self.c.text_extents(s).x_advance / 2
        self.c.move_to(x, y); self.c.show_text(s)

    def rect(self, x, y, w, h, fill, stroke=INK, width=1.5):
        self.c.rectangle(x, y, w, h); self.color(fill); self.c.fill_preserve()
        self.color(stroke); self.c.set_line_width(width); self.c.stroke()

    def box(self, x, y, w, h, title, *lines, fill=BLUE, size=13):
        self.rect(x, y, w, h, fill)
        n = len(lines)
        top = y + h / 2 - (n * (size + 4)) / 2 + 5
        self.text(x + w / 2, top, title, 14, True, True)
        for i, line in enumerate(lines):
            self.text(x + w / 2, top + 18 + i * (size + 4), line, size, center=True)

    def group(self, x, y, w, h, title):
        self.rect(x, y, w, h, '#f8fafc', '#a4b2c0')
        self.text(x + 12, y + 22, title, 15, True)

    def line(self, *pts, arrow=True, both=False, dashed=False, color=INK, width=2):
        self.color(color); self.c.set_line_width(width)
        self.c.set_dash([7, 5] if dashed else [])
        self.c.move_to(*pts[0])
        for p in pts[1:]:
            self.c.line_to(*p)
        self.c.stroke(); self.c.set_dash([])

        def head(a, b):
            ang = math.atan2(b[1] - a[1], b[0] - a[0])
            self.c.move_to(*b)
            for off in (-.47, .47):
                self.c.line_to(b[0] - 11 * math.cos(ang + off), b[1] - 11 * math.sin(ang + off))
            self.c.close_path(); self.c.fill()
        if arrow: head(pts[-2], pts[-1])
        if both: head(pts[1], pts[0])

    def label(self, x, y, s, color=MUTED, size=13):
        self.text(x, y, s, size, color=color)

    def save(self, name):
        if self.paper:
            x, y, w, h = self.surface.ink_extents()
            m = 4
            pdf = cairo.PDFSurface(os.path.join(self.paper, name + '.pdf'), w + 2 * m, h + 2 * m)
            c = cairo.Context(pdf)
            c.set_source_surface(self.surface, m - x, m - y); c.paint()
            pdf.finish()
            return
        png = cairo.ImageSurface(cairo.FORMAT_RGB24, self.w * 2, self.h * 2)
        c = cairo.Context(png)
        c.set_source_rgb(1, 1, 1); c.paint()
        c.scale(2, 2)
        c.set_source_surface(self.surface, 0, 0); c.paint()
        png.write_to_png(str(Path(__file__).with_name(name + '.png')))


def col(i, w=172, step=187, x0=45):
    return x0 + i * step, w


def main():
    d = Diagram('Pluto OFDM modem | TX and RX engine pipeline',
                'xc7z010 • 7.68 MSPS, N = 1024, CP 72, 624 subcarriers • NR BG2 LDPC Z = 64 • TDD • '
                'sample clock (AD9363) and 100 MHz processing clock', 1040)
    W = 172
    # ---------------------------------------------------------------- host
    d.group(25, 85, 1350, 92, 'ARM / HOST  •  AXI (100 MHz)  •  libiio over USB')
    d.box(45, 115, 230, 50, 'TX DMA', 'payload bytes (4 per 32-bit word)', fill=GRAY)
    d.box(375, 115, 650, 50, 'AXI-Lite registers  •  kbnn_ctl UDP daemon',
          'MODE, MCS, band, slot table, BNN / neural enables, images, status', fill=BLUE)
    d.box(1125, 115, 230, 50, 'RX DMA', 'decoded CRC-checked bytes', fill=GRAY)
    # ---------------------------------------------------------------- TX
    d.group(25, 200, 1350, 140, 'TRANSMIT  •  sample clock (one I/Q per DAC request)')
    tx = [
        ('Framer', ['CRC-8 segments (78 B)', 'LDPC BG2 encode', 'rate match E = 64·e_blocks', 'repetition R'], GREEN),
        ('Grid builder', ['sync symbol (Gold QPSK)', 'comb pilots, QAM mapper', 'bootstrap profile tones'], GREEN),
        ('Grid RAM', ['2 symbol buffers', 'natural k order'], GOLD),
        ('IFFT', ['shared engine ↓', 'processing clock'], PURPLE),
        ('CP + streamer', ['reorder, CP 72, 3 buffers', 'tx_run slot gating', 'TX gain'], GREEN),
        ('DAC interface', ['axi_ad9361 → AD9363', '2R2T DDR, 1R1T used'], GRAY),
    ]
    for i, (t, lines, f) in enumerate(tx):
        x, w = col(i); d.box(x, 235, w, 92, t, *lines, fill=f, size=12)
    for i in range(len(tx) - 1):
        x, w = col(i); d.line((x + w, 281), (x + w + 15, 281))
    d.line((160, 165), (160, 235))                                   # TX DMA -> framer
    # ---------------------------------------------------------------- shared FFT
    d.group(25, 360, 1350, 72, 'SHARED FFT  •  processing clock')
    d.box(305, 382, 790, 42, 'Memory radix-2 FFT / IFFT, N = 1024',
          '1 butterfly per clock, 5,190 clocks per transform; TX inverse and RX forward, two frame buffers', fill=PURPLE, size=12)
    x3, _ = col(3); d.line((x3 + W / 2, 327), (x3 + W / 2, 382), both=True)
    # ---------------------------------------------------------------- RX sample domain
    d.group(25, 452, 1350, 140, 'RECEIVE  •  sample clock')
    rxa = [
        ('ADC interface', ['AD9363 → axi_ad9361', 'per-slot RX scaling'], GRAY),
        ('Schmidl-Cox sync', ['delay-N/2 correlator', 'CORDIC fractional CFO', 'adaptive threshold'], GREEN),
        ('NCO mixer', ['CFO derotation', 'smoothed, bounded'], GREEN),
        ('CP removal', ['free-running symbol', 'grid after sync'], GREEN),
        ('RX symbol buffer', ['2 symbols', 'sample → processing'], GOLD),
        ('FFT', ['shared engine ↑', 'processing clock'], PURPLE),
        ('Symbol RAM', ['2 buffers', 'natural k order'], GOLD),
    ]
    for i, (t, lines, f) in enumerate(rxa):
        x, w = col(i); d.box(x, 487, w, 92, t, *lines, fill=f, size=12)
    for i in range(len(rxa) - 1):
        x, w = col(i); d.line((x + w, 533), (x + w + 15, 533))
    x5, _ = col(5); d.line((x5 + W / 2, 424), (x5 + W / 2, 487), both=True)
    # ---------------------------------------------------------------- RX processing domain
    d.group(25, 612, 1350, 150, 'RECEIVE  •  processing clock (100 MHz, 14,270 clocks per OFDM symbol)')
    rxb = [
        ('Channel est. + EQ', ['LS at comb pilots, table', 'common-phase tracking', 'MMSE, |H|²/σ² weight', '19 DSP, 2 passes'], GREEN),
        ('BNN correction', ['256-wide XNOR engine', '252→256→256→128 ×3', '8×8 ΔI/ΔQ table per group', 'optional (BNN_CTRL[0])'], RED),
        ('Max-log LLR demap', ['QPSK / 16 / 64-QAM', 'Gray, 6 LLRs per RE', 'weighted, 8-bit output'], GREEN),
        ('Neural LLR', ['compiled thermometer BNN', '+ int8 head in block RAM', 'one tone per clock', 'optional (BNN_CTRL[2])'], RED),
        ('Deframer', ['RE FIFO, frame sync', 'chase combining (R)', 'lane buffer, 2 blocks'], GREEN),
        ('LDPC decoder', ['layered min-sum, Z = 64', 'P = 16 lanes', '≤ 31 iterations, early stop'], GREEN),
        ('CRC-8 + byte FIFO', ['80-byte segments', 'idle filler dropped', 'async FIFO → DMA'], GREEN),
    ]
    for i, (t, lines, f) in enumerate(rxb):
        x, w = col(i); d.box(x, 648, w, 104, t, *lines, fill=f, size=12)
    for i in range(len(rxb) - 1):
        x, w = col(i); d.line((x + w, 700), (x + w + 15, 700))
    x6, _ = col(6); x0, _ = col(0)
    d.line((x6 + W / 2, 579), (x6 + W / 2, 600), (x0 + W / 2, 600), (x0 + W / 2, 648))   # symbol RAM -> equaliser
    d.line((x6 + W, 700), (1388, 700), (1388, 140), (1355, 140))                         # bytes -> RX DMA
    # ---------------------------------------------------------------- control
    d.group(25, 782, 1350, 118, 'CONTROL  •  quasi-static from the AXI clock, re-registered in the sample clock')
    ctl = [
        ('TDD slot controller', ['slot table, frame release', 'tx_run to the CP streamer', 'ENSM / TXNRX pins, RX gate'], BLUE),
        ('Bootstrap profile RX', ['sync-symbol differential', 'decode → MCS / band / role', 'UE follows the NR profile'], BLUE),
        ('Fabric AGC', ['CTRL_IN gain pulses', 'per received slot', 'level from RX_LEVEL'], BLUE),
        ('Noise estimate', ['RX_NOISE / RX_SIG from', 'pilot residuals → host sets', 'σ² and W_SCALE (NN model)'], BLUE),
        ('Engine images', ['.kbd weights, thresholds', 'and neural-LLR tables loaded', 'over BNN_ADDR / BNN_DATA'], BLUE),
    ]
    for i, (t, lines, f) in enumerate(ctl):
        d.box(45 + i * 268, 817, 250, 70, t, *lines, fill=f, size=12)
    if not d.paper:   # the paper carries this text in its caption
        d.label(30, 930, 'Green: datapath engines     Gold: buffers     Purple: shared FFT     Red: optional neural stages (separate enables)     '
                'Blue: control / host     Gray: ADI shell', size=13)
        d.label(30, 955, 'Processing-clock budget per OFDM symbol (14,270 clocks): FFT 5,190 (×2, TX + RX)  •  equaliser about 1,300  •  '
                'LDPC about 1,620 per full iteration  •  neural LLR 1 clock per tone', size=13)
        d.label(30, 980, 'Firmware 0x0007ffff (pluto_tdd_frame_profile): 14,614 LUT, 4,399 / 4,400 slices, 54 BRAM tiles (40 RAMB36 + 28 RAMB18), 59 DSP48; '
                '+0.318 ns at 100 MHz, +0.097 ns at the sample clock.', size=13)
        d.label(30, 1005, 'Source: pluto_tdd/rtl (kbnn_tx_top, kbnn_rx_top, kbnn_fft_shared, kbnn_chan_eq, kbnn_bnn_dec, kbnn_llr_demap, '
                'kbnn_neural_llr, kbnn_rx_deframer, kbnn_ldpc_dec, kbnn_tdd_ctl, kbnn_boot_rx, kbnn_agc).', size=13)
    d.save('modem_engine')


if __name__ == '__main__':
    main()
