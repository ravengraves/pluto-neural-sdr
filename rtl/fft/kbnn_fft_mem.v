// kbnn_fft_mem: memory-based in-place radix-2 DIF FFT/IFFT, one butterfly per clock, shared by the
// transmitter (inverse) and the receiver (forward). Two frame buffers (load / compute / unload overlap),
// each split into two parity banks (addresses i and i+span differ in one bit, so the two operands of
// every butterfly are in different banks: one read and one write per bank per clock).
//   N/2 * LOGN + ~7*LOGN clocks per transform (5,190 for N=1024); 4 x RAMB18 data, 1 RAMB18 twiddles, 4 DSP.
// Protocol: when `ld_ready`, pulse `ld_start` (with `ld_inverse`); then write exactly N samples with
// `ld_valid`/`ld_idx` (natural index, any pace). The frame is transformed and streamed out in storage
// (bit-reversed) order: `out_idx` is the natural frequency/time index of each `out_re/out_im` sample
// (same convention as kbnn_fft_r22sdf). Frames are processed strictly in order.
// Bit-exact model: sim/golden/fft_golden.py::fft_mem_fixed.
// Implementation notes (see OPT_REPORT.md):
//  * butterfly addresses are generated incrementally (registered i, twiddle index, one-hot span) instead of
//    barrel shifts of the butterfly counter; the twiddle ROM address is a register.
//  * the stage shift sh is folded into the arithmetic: a' = (a + b + sh) >> sh (one adder with carry-in);
//    the twiddle is pre-scaled by 2 when sh = 0 so that b' = (d * w' + 2^15) >> 16 for both shift values
//    (identical integers to the model's round(d * w >> (15 + sh))).
//  * the t = 0 bypass of the model is realised by the ROM: entry 0 holds +1.0 exactly (+32768 in an 18-bit
//    field), so (d * 32768 + 2^15) >> 16 == round(d >> sh) bit for bit and no bypass path is needed.
//  * the rounding constant rides on a DSP C port and both post-adders are additions (PCIN cascade).
`timescale 1ns/1ps
module kbnn_fft_mem #(
    parameter integer LOGN = 10,
    parameter integer W = 18,                 // storage word width per component
    parameter integer IN_SHIFT = 2,           // input fractional bits (16-bit input << IN_SHIFT)
    parameter [LOGN-1:0] SHIFTS_FWD = 10'b0000001111,   // bit s = 1: >> 1 after stage s (forward transform)
    parameter [LOGN-1:0] SHIFTS_INV = 10'b0000011111,   // same for the inverse transform
    parameter TW_DIR = "rtl/fft/twiddles/"      // holds twm_<N>.hex (first N/2 twiddles, 18-bit fields)
) (
    input  wire                 clk,
    input  wire                 rst,
    // load
    output wire                 ld_ready,
    input  wire                 ld_start,
    input  wire                 ld_inverse,
    input  wire                 ld_valid,
    input  wire [LOGN-1:0]      ld_idx,
    input  wire signed [15:0]   ld_re,
    input  wire signed [15:0]   ld_im,
    output wire                 ld_frame_done,     // pulse: the N-th sample of the current frame was written
    // output stream
    output reg                  out_valid,
    output reg                  out_sof,
    output reg  [LOGN-1:0]      out_idx,
    output reg  signed [W-1:0]  out_re,
    output reg  signed [W-1:0]  out_im,
    output reg                  out_inverse,
    output wire                 busy
);
    localparam integer N = 1 << LOGN;
    localparam integer HB = LOGN - 1;         // bank address bits (N/2 words per bank)
    localparam integer DRAIN = 7;             // pipeline flush between stages: issue -> RAM write = 7 clocks,
                                              // the next stage's first read (issue + 1) then follows the write
    localparam integer PW = W + 18;           // product/sum width: |d| < 2^W, |w'| <= 2^16 -> |d*w'| < 2^(W+16),
                                              // sum of two products (+ rounding) < 2^(W+17) -> W+18 bits signed
    localparam signed [PW-1:0] RND = 1 << 15; // rounding of the fixed >> 16
    localparam [2:0] S_FREE = 3'd0, S_LOAD = 3'd1, S_QUEUED = 3'd2, S_COMP = 3'd3, S_DONE = 3'd4, S_UNLD = 3'd5;

    function signed [W-1:0] satw;
        input signed [W+1:0] v;
        begin
            if (v > ((1 << (W - 1)) - 1)) satw = {1'b0, {(W-1){1'b1}}};
            else if (v < -(1 << (W - 1))) satw = {1'b1, {(W-1){1'b0}}};
            else satw = v[W-1:0];
        end
    endfunction
    // a' path: t = a + b + sh (W+1 bits).  sh = 1: t >> 1 always fits W bits;  sh = 0: saturate.
    function signed [W-1:0] rsum;
        input [W:0] t;
        input sh;
        begin
            if (sh) rsum = t[W:1];
            else if (t[W] != t[W-1]) rsum = {t[W], {(W-1){~t[W]}}};
            else rsum = t[W-1:0];
        end
    endfunction
    // b' path: (p >> 16) saturated to W bits (p already contains the rounding constant)
    function signed [W-1:0] rprod;
        input [PW-1:0] p;
        reg [W+1:0] r;
        begin
            r = p[PW-1:16];
            if (r[W+1] != r[W] || r[W] != r[W-1]) rprod = {r[W+1], {(W-1){~r[W+1]}}};
            else rprod = r[W-1:0];
        end
    endfunction
    function [LOGN-1:0] bitrev;
        input [LOGN-1:0] v;
        integer b;
        begin for (b = 0; b < LOGN; b = b + 1) bitrev[b] = v[LOGN-1-b]; end
    endfunction

    // ------------------------------------------------------------------ frame buffers: 2 frames x 2 banks
    // write ports (per frame m, bank b) and read ports; each is a simple dual-port RAM with 1-cycle read
    reg  [HB-1:0]   wa   [0:1][0:1];   // [m][b]
    reg  [2*W-1:0]  wd   [0:1][0:1];
    reg             we   [0:1][0:1];
    reg  [HB-1:0]   ra   [0:1][0:1];
    wire [2*W-1:0]  rd   [0:1][0:1];
    genvar gm, gb;
    generate
        for (gm = 0; gm < 2; gm = gm + 1) begin : g_m
            for (gb = 0; gb < 2; gb = gb + 1) begin : g_b
                kbnn_fft_bank #(.AW(HB), .DW(2*W)) u_bank (
                    .clk(clk), .we(we[gm][gb]), .wa(wa[gm][gb]), .wd(wd[gm][gb]), .ra(ra[gm][gb]), .rd(rd[gm][gb]));
            end
        end
    endgenerate

    // twiddle ROM: W_N^t for t < N/2, {re, im} as 18-bit signed Q2.15 fields; entry 0 = {+32768, 0} (= +1.0 exactly)
    reg [35:0] twrom [0:N/2-1];
    initial begin
        case (N)
            4096: $readmemh({TW_DIR, "twm_4096.hex"}, twrom);
            2048: $readmemh({TW_DIR, "twm_2048.hex"}, twrom);
            1024: $readmemh({TW_DIR, "twm_1024.hex"}, twrom);
            512:  $readmemh({TW_DIR, "twm_512.hex"}, twrom);
            256:  $readmemh({TW_DIR, "twm_256.hex"}, twrom);
            128:  $readmemh({TW_DIR, "twm_128.hex"}, twrom);
            64:   $readmemh({TW_DIR, "twm_64.hex"}, twrom);
            32:   $readmemh({TW_DIR, "twm_32.hex"}, twrom);
            default: $readmemh({TW_DIR, "twm_16.hex"}, twrom);
        endcase
    end
    reg [35:0] tw_q, tw_q2;                 // issue+1, issue+2
    reg signed [17:0] tw3_re, tw3_im;       // issue+3, aligned with the registered operands, pre-scaled by 2 if sh = 0

    // ------------------------------------------------------------------ frame state / pointers
    reg [2:0] st [0:1];
    reg       inv [0:1];
    reg       lp, cp, up;                   // next frame to load / compute / unload
    assign ld_ready = (st[lp] == S_FREE);
    assign busy = (st[0] != S_FREE) || (st[1] != S_FREE);

    // ------------------------------------------------------------------ load
    reg [LOGN:0] ld_cnt;
    reg          ld_active;
    wire signed [W-1:0] ld_re_w = $signed({{(W-16-IN_SHIFT){ld_re[15]}}, ld_re, {IN_SHIFT{1'b0}}});
    wire signed [W-1:0] ld_im_x = $signed({{(W-16-IN_SHIFT){ld_im[15]}}, ld_im, {IN_SHIFT{1'b0}}});
    wire signed [W+1:0] ld_im_n = -$signed({{2{ld_im_x[W-1]}}, ld_im_x});
    wire signed [W-1:0] ld_im_w = inv[lp] ? satw(ld_im_n) : ld_im_x;
    wire ld_last = ld_active && ld_valid && (ld_cnt == N - 1);
    assign ld_frame_done = ld_last;

    // ------------------------------------------------------------------ compute
    // Butterfly c of stage s: i = c with a 0 inserted at bit (LOGN-1-s), k = i | span, span = N/2 >> s,
    // twiddle index t = (c mod span) << s.  All three are kept in registers and stepped per butterfly:
    //   i' = ((i | span) + 1) & ~span,  t' = (t + (1 << s)) mod N/2  (wraps exactly when c mod span wraps).
    reg [3:0]      s;                        // stage
    reg [LOGN-2:0] c;                        // butterfly counter (termination only)
    reg [LOGN-1:0] bi;                       // index i of the next butterfly
    reg [LOGN-1:0] span;                     // one-hot N/2 >> s (constant during a stage, incl. its drain)
    reg [LOGN-2:0] twi;                      // twiddle index of the next butterfly
    reg [LOGN-2:0] tstep;                    // one-hot 1 << s (0 in the last stage, where t is always 0)
    reg            comp_run, comp_issue;     // issuing butterflies of the current stage
    reg [3:0]      drain;
    wire [LOGN-1:0] bk     = bi | span;                  // index k
    wire [LOGN-1:0] bi_inc = (bk + 1'b1) & ~span;
    wire [LOGN-2:0] twi_inc = twi + tstep;
    wire            sh_s = (inv[cp] ? SHIFTS_INV[s] : SHIFTS_FWD[s]);   // constant while a stage is in flight
    // pipeline: 1 issue, 2 RAM data, 2b operands registered, 3 sum / products, 4 product sums, 5 saturate -> write
    reg        v1, v2, v2b, v3, v4, v5;
    reg        pi1, pi2, pi2b, pi3, pi4, pi5;   // parity of i (bank holding a)
    reg [HB-1:0] ai1, ai2, ai2b, ai3, ai4, ai5; // bank address of i (k's is ai | span[LOGN-1:1])
    reg signed [W-1:0] a_re, a_im, b_re, b_im;  // registered operands (stage 2b)
    reg signed [W-1:0] sr3, si3, sr4, si4, sr5, si5;     // a' (already rounded) delayed
    reg signed [PW-1:0] p1, p2, p3, p4;                   // products (p1/p3 include the rounding constant)
    reg signed [PW-1:0] mr4, mi4;
    reg signed [W-1:0] br5, bi5;

    wire [W:0] sum_re = {a_re[W-1], a_re} + {b_re[W-1], b_re} + sh_s;   // rounding carry-in
    wire [W:0] sum_im = {a_im[W-1], a_im} + {b_im[W-1], b_im} + sh_s;
    wire signed [W:0] dre = a_re - b_re, dim = a_im - b_im, dim_n = b_im - a_im;

    // ------------------------------------------------------------------ unload
    reg [LOGN:0]   ua;                        // storage address (N = finished)
    reg            u1, u2, u3, usof1, usof2, usof3, upar1, upar2;
    reg [LOGN-1:0] uidx1, uidx2, uidx3;
    reg signed [W-1:0] u3_re, u3_im; reg u3_inv;
    // the unload frame pointer seen by the 2-stage output pipeline (up may already have advanced)
    reg up_q1, up_q2;
    always @(posedge clk) begin up_q1 <= up; up_q2 <= up_q1; end
    wire signed [W-1:0] u_re = upar2 ? $signed(rd[up_q2][1][2*W-1:W]) : $signed(rd[up_q2][0][2*W-1:W]);
    wire signed [W-1:0] u_im = upar2 ? $signed(rd[up_q2][1][W-1:0])   : $signed(rd[up_q2][0][W-1:0]);
    wire signed [W+1:0] u3_im_n = -$signed({{2{u3_im[W-1]}}, u3_im});

    integer m, b;
    always @(posedge clk) begin
        // defaults for the RAM ports
        for (m = 0; m < 2; m = m + 1) for (b = 0; b < 2; b = b + 1) begin we[m][b] <= 1'b0; end
        if (rst) begin
            st[0] <= S_FREE; st[1] <= S_FREE; inv[0] <= 1'b0; inv[1] <= 1'b0; lp <= 1'b0; cp <= 1'b0; up <= 1'b0;
            ld_cnt <= 0; ld_active <= 1'b0; comp_run <= 1'b0; comp_issue <= 1'b0; s <= 0; c <= 0; drain <= 0;
            bi <= 0; span <= 0; twi <= 0; tstep <= 0;
            v1 <= 0; v2 <= 0; v2b <= 0; v3 <= 0; v4 <= 0; v5 <= 0; ua <= N; u1 <= 0; u2 <= 0; u3 <= 0; out_valid <= 1'b0; out_sof <= 1'b0;
        end else begin
            // ---------------- load
            if (ld_start && ld_ready) begin
                st[lp] <= S_LOAD; inv[lp] <= ld_inverse; ld_active <= 1'b1; ld_cnt <= 0;
            end
            if (ld_active && ld_valid) begin
                we[lp][ld_idx[0] ^ (^ld_idx[LOGN-1:1])] <= 1'b1;
                wa[lp][ld_idx[0] ^ (^ld_idx[LOGN-1:1])] <= ld_idx[LOGN-1:1];
                wd[lp][ld_idx[0] ^ (^ld_idx[LOGN-1:1])] <= {ld_re_w, ld_im_w};
                ld_cnt <= ld_cnt + 1'b1;
                if (ld_cnt == N - 1) begin st[lp] <= S_QUEUED; ld_active <= 1'b0; lp <= ~lp; end
            end
            // ---------------- compute: start a queued frame
            if (!comp_run && st[cp] == S_QUEUED) begin
                st[cp] <= S_COMP; comp_run <= 1'b1; comp_issue <= 1'b1; s <= 0; c <= 0; drain <= 0;
                bi <= 0; twi <= 0; span <= N / 2; tstep <= 1;
            end
            v1 <= 1'b0;
            if (comp_run) begin
                if (comp_issue) begin
                    // issue butterfly (bi, bk) of stage s
                    v1 <= 1'b1; pi1 <= ^bi; ai1 <= bi[LOGN-1:1];
                    ra[cp][^bi]  <= bi[LOGN-1:1];
                    ra[cp][~^bi] <= bk[LOGN-1:1];
                    tw_q <= twrom[twi];
                    bi <= bi_inc; twi <= twi_inc;
                    if (&c) begin comp_issue <= 1'b0; drain <= DRAIN; c <= 0; end
                    else c <= c + 1'b1;
                end else if (drain != 0) begin
                    drain <= drain - 1'b1;
                    if (drain == 1) begin
                        if (s == LOGN - 1) begin comp_run <= 1'b0; st[cp] <= S_DONE; cp <= ~cp; end
                        else begin s <= s + 1'b1; comp_issue <= 1'b1; bi <= 0; twi <= 0; span <= span >> 1; tstep <= tstep << 1; end
                    end
                end
            end
            // pipeline stage 2: RAM data available
            v2 <= v1; pi2 <= pi1; ai2 <= ai1; tw_q2 <= tw_q;
            // stage 2b: operands selected by bank parity and registered (keeps the RAM-to-adder path short);
            // twiddle pre-scaled by 2 when the stage does not shift (|w| <= 32768, so no overflow in 18 bits)
            v2b <= v2; pi2b <= pi2; ai2b <= ai2;
            tw3_re <= sh_s ? $signed(tw_q2[35:18]) : $signed({tw_q2[34:18], 1'b0});
            tw3_im <= sh_s ? $signed(tw_q2[17:0])  : $signed({tw_q2[16:0], 1'b0});
            a_re <= pi2 ? $signed(rd[cp][1][2*W-1:W]) : $signed(rd[cp][0][2*W-1:W]);
            a_im <= pi2 ? $signed(rd[cp][1][W-1:0])   : $signed(rd[cp][0][W-1:0]);
            b_re <= pi2 ? $signed(rd[cp][0][2*W-1:W]) : $signed(rd[cp][1][2*W-1:W]);
            b_im <= pi2 ? $signed(rd[cp][0][W-1:0])   : $signed(rd[cp][1][W-1:0]);
            // stage 3: a' rounded/saturated, four products (rounding constant on two of them)
            v3 <= v2b; pi3 <= pi2b; ai3 <= ai2b;
            sr3 <= rsum(sum_re, sh_s); si3 <= rsum(sum_im, sh_s);
            p1 <= dre * tw3_re + RND;   p2 <= dim_n * tw3_im;
            p3 <= dre * tw3_im + RND;   p4 <= dim * tw3_re;
            // stage 4: complex product = p1 + p2, p3 + p4 (two additions -> DSP post-adder cascade)
            v4 <= v3; pi4 <= pi3; ai4 <= ai3; sr4 <= sr3; si4 <= si3;
            mr4 <= p1 + p2; mi4 <= p3 + p4;
            // stage 5: b' = product >> 16, saturated
            v5 <= v4; pi5 <= pi4; ai5 <= ai4; sr5 <= sr4; si5 <= si4;
            br5 <= rprod(mr4); bi5 <= rprod(mi4);
            // write back (the frame being computed is still cp and span is still this stage's: cp/span only
            // advance after the drain)
            if (v5) begin
                we[cp][pi5] <= 1'b1;  wa[cp][pi5] <= ai5;                       wd[cp][pi5] <= {sr5, si5};
                we[cp][~pi5] <= 1'b1; wa[cp][~pi5] <= ai5 | span[LOGN-1:1];    wd[cp][~pi5] <= {br5, bi5};
            end
            // ---------------- unload
            u1 <= 1'b0;
            if (ua == N) begin
                if (st[up] == S_DONE) begin st[up] <= S_UNLD; ua <= 0; end
            end else begin
                ra[up][ua[0] ^ (^ua[LOGN-1:1])] <= ua[LOGN-1:1];
                u1 <= 1'b1; usof1 <= (ua == 0); upar1 <= ua[0] ^ (^ua[LOGN-1:1]); uidx1 <= bitrev(ua[LOGN-1:0]);
                ua <= ua + 1'b1;
                if (ua == N - 1) begin st[up] <= S_FREE; up <= ~up; end
            end
            u2 <= u1; usof2 <= usof1; upar2 <= upar1; uidx2 <= uidx1;
            u3 <= u2; usof3 <= usof2; uidx3 <= uidx2; u3_re <= u_re; u3_im <= u_im; u3_inv <= inv[up_q2];
            out_valid <= u3; out_sof <= usof3; out_idx <= uidx3; out_inverse <= u3_inv;
            out_re <= u3_re; out_im <= u3_inv ? satw(u3_im_n) : u3_im;
        end
    end
endmodule

// simple dual-port RAM, 1-cycle read latency (maps to RAMB18 for AW=9, DW=36)
module kbnn_fft_bank #(
    parameter integer AW = 9,
    parameter integer DW = 36
) (
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] wa,
    input  wire [DW-1:0] wd,
    input  wire [AW-1:0] ra,
    output reg  [DW-1:0] rd
);
    (* ram_style = "block" *) reg [DW-1:0] mem [0:(1<<AW)-1];
    always @(posedge clk) begin
        if (we) mem[wa] <= wd;
        rd <= mem[ra];
    end
endmodule
