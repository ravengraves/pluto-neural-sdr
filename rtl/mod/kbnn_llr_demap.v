// kbnn_llr_demap: max-log LLRs for 3GPP Gray QPSK/16-QAM/64-QAM from an equalised s16 symbol.
//
// Per component (I for even bits, Q for odd bits) the constellation points lie at odd multiples of
// the unit amplitude A (QPSK 5793, 16QAM 2590, 64QAM 1264). With u = y/A (Q4.11) and p0/p1 the nearest
// points carrying bit value 0/1 in the current decision region:
//     LLR = min_{p in S1}(u-p)^2 - min_{p in S0}(u-p)^2 = 2u(p0-p1) + (p1^2-p0^2)        (positive => bit 0)
// The result (Q4.11, |LLR| < 64) is multiplied by the reliability weight w (|H|^2/sigma^2, Q8.8),
// shifted right by LLR_SHIFT and saturated to LLR_W signed bits.
// Implementation: the nearest point is kept as a 3-bit code {sign, |near| index} and the decision as an
// 8-bit code {zero, k sign, |k|/2-1, c8} with k = p0-p1 in {+-2,..,+-8} and c8 = (p1^2-p0^2)/8 in
// {0,+-1,2,+-3,5,+-6}. Since 2k*u is a multiple of 4 the datapath carries l/4 = +-{1,2,3,4}*u + c8*2^12
// (one 4:1 mux and one adder per LLR, 3u shared per component); the weight is applied with six DSP
// multipliers whose post-adder adds the rounding constant (LLR_USE_DSP = 1, 8 DSP) or once per component
// before the shift-adds (LLR_USE_DSP = 0, 4 DSP, more LUTs). LLR_USE_DSP = 2 (default, 2026-10-29 refactor) also forms
// l/4 = k/2 * u + c8 * 2^12 in a DSP per LLR (B = k/2 as a 4-bit signed operand from the code, C = c8 * 2^12): no 4:1 muxes,
// no 3u adders and no LLR adders in LUTs, 14 DSP. Exact integer arithmetic in every mode, same latency
// (sim/golden/mod_golden.py). Seven pipeline stages.
// Bit order per 38.211: b0 = sign(I), b1 = sign(Q), b2/b3 = magnitude bits I/Q, b4/b5 = inner bits.
`timescale 1ns/1ps
module kbnn_llr_demap #(
    parameter integer LLR_W = 8,
    parameter integer LLR_SHIFT = 12,
    parameter integer LLR_USE_DSP = 2
) (
    input  wire               clk,
    input  wire               in_valid,
    input  wire [1:0]         mod,
    input  wire signed [15:0] in_re,
    input  wire signed [15:0] in_im,
    input  wire [15:0]        w,            // reliability weight Q8.8 (unsigned)
    output reg                out_valid,
    output reg  [1:0]         out_mod,
    output reg  signed [6*LLR_W-1:0] llr     // {b5,b4,b3,b2,b1,b0} each LLR_W bits
);
    // reciprocal of A in Q0.15 * 2^11 : u = y * invA >> 15 gives Q4.11
    function [15:0] inv_a;
        input [1:0] m;
        begin
            case (m)
                2'd0: inv_a = 16'd11586;    // 2^26 / 5793
                2'd1: inv_a = 16'd25911;    // 2^26 / 2590
                default: inv_a = 16'd53093; // 2^26 / 1264
            endcase
        end
    endfunction

    // stage 1: normalise
    reg v1; reg [1:0] m1; reg [15:0] w1;
    reg signed [31:0] pr, pi;
    always @(posedge clk) begin
        v1 <= in_valid; m1 <= mod; w1 <= w;
        pr <= in_re * $signed({1'b0, inv_a(mod)});
        pi <= in_im * $signed({1'b0, inv_a(mod)});
    end
    // stage 2: u = p >> 15 (Q4.11), saturate to +-15.999
    reg v2; reg [1:0] m2; reg [15:0] w2;
    reg signed [15:0] ur, ui;
    function signed [15:0] sat16;
        input signed [31:0] v;
        reg signed [31:0] r;
        begin
            r = v >>> 15;
            if (r > 32767) sat16 = 16'sd32767;
            else if (r < -32768) sat16 = -16'sd32768;
            else sat16 = r[15:0];
        end
    endfunction
    always @(posedge clk) begin
        v2 <= v1; m2 <= m1; w2 <= w1;
        ur <= sat16(pr); ui <= sat16(pi);
    end

    // nearest odd integer to u within the constellation range, as {sign, idx}: near = +-(2*idx + 1)
    // (nr = floor(u/2); near = 2*nr + 1; for nr < 0, |near| = 2*(~nr) + 1; idx clamped to 0 / 1 / 3)
    function [2:0] nearest_c;
        input [1:0] m;
        input signed [15:0] u;     // Q4.11
        reg [3:0] nr; reg [2:0] ia, lim;
        begin
            nr = u[15:12];
            ia = nr[3] ? ~nr[2:0] : nr[2:0];
            lim = (m == 2'd0) ? 3'd0 : (m == 2'd1) ? 3'd1 : 3'd3;
            nearest_c = {u[15], (ia > lim) ? lim[1:0] : ia[1:0]};
        end
    endfunction
    // decision code {zero, neg, ks[1:0], c8[3:0]}: k = (neg ? -1 : 1) * 2 * (ks + 1), c8 signed (see sel() of
    // the previous version for the point-pair derivation; this is the same table indexed by the code)
    function [7:0] sel_c;
        input [1:0] m;
        input [2:0] nc;            // from nearest_c()
        input [1:0] bitpos;        // 0 sign, 1 magnitude, 2 inner
        reg sgn; reg [1:0] idx; reg [3:0] tr3;
        begin
            sgn = nc[2]; idx = nc[1:0];
            tr3 = (idx == 2'd0) ? 4'd0 : (idx == 2'd1) ? 4'd1 : (idx == 2'd2) ? 4'd3 : 4'd6;   // idx*(idx+1)/2
            case (bitpos)
                2'd0: sel_c = {1'b0, 1'b0, idx, sgn ? tr3 : -tr3};                 // k = 2(idx+1), c8 = -+idx(idx+1)/2
                2'd1: begin
                    if (m == 2'd0) sel_c = 8'h80;
                    else if (m == 2'd1) sel_c = {1'b0, ~sgn, 2'd0, 4'd1};         // k = -+2, c8 = 1
                    else sel_c = {1'b0, ~sgn, (idx[0] ^ idx[1]) ? 2'd0 : 2'd1,     // |k| = 4,2,2,4
                                  (idx == 2'd0) ? 4'd3 : (idx == 2'd3) ? 4'd5 : 4'd2};   // c8 = 3,2,2,5
                end
                default: begin
                    if (m != 2'd2) sel_c = 8'h80;
                    else sel_c = {1'b0, idx[1] ^ sgn, 2'd0, idx[1] ? 4'd3 : 4'hF};  // |k| = 2, c8 = 3 / -1
                end
            endcase
        end
    endfunction

    reg v3, v4, v5; reg [1:0] m3, m4, m5; reg [15:0] w3;
    // dont_touch: Vivado otherwise packs these stages into the weight DSPs (register absorption) and the decision ->
    // shift-add -> DSP path misses 100 MHz on the Z7010
    (* dont_touch = "true" *) reg [7:0] s0, s1, s2, s3, s4, s5;
    // weighted LLR/4 width: |l/4| < 2^18 and w < 2^16 -> |l*w/4| < 2^34 fits 36 signed bits with the rounding term
    localparam integer PW = 36;
    reg signed [PW-1:0] p0q, p1q, p2q, p3q, p4q, p5q;
    // +-{1,2,3,4} * x selected by the code (x and 3x given), 0 when the code is zero
    function signed [39:0] kmul;
        input [7:0] s;
        input signed [39:0] x, x3;
        reg signed [39:0] a;
        begin
            case (s[5:4])
                2'd0: a = x;
                2'd1: a = x <<< 1;
                2'd2: a = x3;
                default: a = x <<< 2;
            endcase
            if (s[7]) a = 40'sd0;
            kmul = s[6] ? -a : a;
        end
    endfunction
    reg v2b; reg [1:0] m2b; reg [15:0] w2b; reg signed [15:0] ur2b, ui2b; reg [2:0] nc_r, nc_i;
    reg signed [15:0] ur3, ui3; reg signed [17:0] u3r3, u3i3;
    always @(posedge clk) begin
        v2b <= v2; m2b <= m2; w2b <= w2; ur2b <= ur; ui2b <= ui;
        nc_r <= nearest_c(m2, ur); nc_i <= nearest_c(m2, ui);
        v3 <= v2b; m3 <= m2b; w3 <= w2b;
        s0 <= sel_c(m2b, nc_r, 2'd0); s1 <= sel_c(m2b, nc_i, 2'd0);
        s2 <= sel_c(m2b, nc_r, 2'd1); s3 <= sel_c(m2b, nc_i, 2'd1);
        s4 <= sel_c(m2b, nc_r, 2'd2); s5 <= sel_c(m2b, nc_i, 2'd2);
        ur3 <= ur2b; ui3 <= ui2b; u3r3 <= ur2b + (ur2b <<< 1); u3i3 <= ui2b + (ui2b <<< 1);
        v4 <= v3; m4 <= m3; v5 <= v4; m5 <= m4;
    end
    generate if (LLR_USE_DSP == 2) begin : g_dsp2
        reg [15:0] w4;
        // k/2 = +-{1,2,3,4} or 0 as a 4-bit signed multiplier operand (same selection as kmul)
        function signed [3:0] kv;
            input [7:0] s;
            reg [3:0] m;
            begin m = {2'b00, s[5:4]} + 4'd1; kv = s[7] ? 4'sd0 : (s[6] ? -$signed(m) : $signed(m)); end
        endfunction
        function signed [18:0] c12;          // c8 * 2^12
            input [7:0] s;
            begin c12 = {{3{s[3]}}, s[3:0], 12'd0}; end
        endfunction
        // l/4 = u * k/2 + c8 * 2^12 (|.| < 2^18, as raw4 of g_dsp): one DSP each, the product register is the DSP's own
        (* use_dsp = "yes" *) reg signed [18:0] l0, l1, l2, l3, l4, l5;
        always @(posedge clk) begin
            w4 <= w3;
            l0 <= ur3 * kv(s0) + c12(s0); l1 <= ui3 * kv(s1) + c12(s1);
            l2 <= ur3 * kv(s2) + c12(s2); l3 <= ui3 * kv(s3) + c12(s3);
            l4 <= ur3 * kv(s4) + c12(s4); l5 <= ui3 * kv(s5) + c12(s5);
            p0q <= l0 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3)); p1q <= l1 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3));
            p2q <= l2 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3)); p3q <= l3 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3));
            p4q <= l4 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3)); p5q <= l5 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3));
        end
    end else if (LLR_USE_DSP == 1) begin : g_dsp
        reg [15:0] w4;
        (* dont_touch = "true" *) reg signed [18:0] l0, l1, l2, l3, l4, l5;      // raw LLR / 4 (|.| < 2^18)
        wire signed [39:0] ur40 = ur3, ui40 = ui3, u3r40 = u3r3, u3i40 = u3i3;
        function signed [18:0] raw4;        // l/4 = +-{1,2,3,4}*u + c8 * 2^12
            input [7:0] s; input signed [39:0] x, x3;
            reg signed [39:0] t; begin t = kmul(s, x, x3) + ($signed(s[3:0]) <<< 12); raw4 = t[18:0]; end
        endfunction
        always @(posedge clk) begin
            w4 <= w3;
            l0 <= raw4(s0, ur40, u3r40); l1 <= raw4(s1, ui40, u3i40);
            l2 <= raw4(s2, ur40, u3r40); l3 <= raw4(s3, ui40, u3i40);
            l4 <= raw4(s4, ur40, u3r40); l5 <= raw4(s5, ui40, u3i40);
            // product plus rounding constant (DSP post-adder): (l*w + 2^(LLR_SHIFT-1)) >> LLR_SHIFT == (l/4*w + 2^(LLR_SHIFT-3)) >> (LLR_SHIFT-2)
            p0q <= l0 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3)); p1q <= l1 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3));
            p2q <= l2 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3)); p3q <= l3 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3));
            p4q <= l4 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3)); p5q <= l5 * $signed({1'b0, w4}) + (36'sd1 <<< (LLR_SHIFT - 3));
        end
    end else begin : g_lut
        // uw = u*w once per component (2 DSP); w*l/4 = +-{1,2,3,4}*uw + c8*w*2^12 with the c8*w candidates shared
        reg signed [32:0] uwr, uwi;
        reg signed [18:0] w3x, w5x, w6x;          // 3w, 5w, 6w (w < 2^16)
        wire signed [39:0] uwr40 = uwr, uwi40 = uwi;
        wire signed [39:0] uw3r40 = uwr40 + (uwr40 <<< 1), uw3i40 = uwi40 + (uwi40 <<< 1);   // 3uw, shared by three LLRs
        function signed [39:0] c8w;             // c8 * w * 2^12 (+ rounding constant), c8 from the code
            input [7:0] s; input [15:0] ww; input signed [18:0] w3, w5, w6;
            reg signed [19:0] b;
            begin
                case (s[3:0])
                    4'd1: b = $signed({1'b0, ww});
                    4'hF: b = -$signed({1'b0, ww});
                    4'd2: b = $signed({1'b0, ww}) <<< 1;
                    4'd3: b = w3;
                    4'hD: b = -w3;
                    4'd5: b = w5;
                    4'd6: b = w6;
                    4'hA: b = -w6;
                    default: b = 20'sd0;
                endcase
                c8w = (b <<< 12) + (40'sd1 <<< (LLR_SHIFT - 3));
            end
        endfunction
        reg signed [39:0] a0, a1, a2, a3, a4, a5, b0, b1, b2, b3, b4, b5;
        always @(posedge clk) begin
            uwr <= ur2b * $signed({1'b0, w2b});        // aligned with s0..s5 (stage 3)
            uwi <= ui2b * $signed({1'b0, w2b});
            w3x <= $signed({3'b0, w2b}) + ($signed({3'b0, w2b}) <<< 1);
            w5x <= $signed({3'b0, w2b}) + ($signed({3'b0, w2b}) <<< 2);
            w6x <= ($signed({3'b0, w2b}) <<< 1) + ($signed({3'b0, w2b}) <<< 2);
            a0 <= kmul(s0, uwr40, uw3r40); a1 <= kmul(s1, uwi40, uw3i40); a2 <= kmul(s2, uwr40, uw3r40);
            a3 <= kmul(s3, uwi40, uw3i40); a4 <= kmul(s4, uwr40, uw3r40); a5 <= kmul(s5, uwi40, uw3i40);
            b0 <= c8w(s0, w3, w3x, w5x, w6x); b1 <= c8w(s1, w3, w3x, w5x, w6x); b2 <= c8w(s2, w3, w3x, w5x, w6x);
            b3 <= c8w(s3, w3, w3x, w5x, w6x); b4 <= c8w(s4, w3, w3x, w5x, w6x); b5 <= c8w(s5, w3, w3x, w5x, w6x);
            p0q <= a0 + b0; p1q <= a1 + b1; p2q <= a2 + b2; p3q <= a3 + b3; p4q <= a4 + b4; p5q <= a5 + b5;
        end
    end endgenerate
    // stage 6: shift (rounding already added) and saturate: the value fits LLR_W bits iff the bits above are a sign copy
    localparam integer SH = LLR_SHIFT - 2;
    function signed [LLR_W-1:0] wsat;
        input signed [PW-1:0] p;
        reg ovf;
        begin
            ovf = (p[PW-1:SH+LLR_W-1] != {(PW-SH-LLR_W+1){p[PW-1]}});
            wsat = ovf ? (p[PW-1] ? {1'b1, {(LLR_W-1){1'b0}}} : {1'b0, {(LLR_W-1){1'b1}}}) : p[SH +: LLR_W];
        end
    endfunction
    always @(posedge clk) begin
        out_valid <= v5; out_mod <= m5;
        llr[0*LLR_W +: LLR_W] <= wsat(p0q);
        llr[1*LLR_W +: LLR_W] <= wsat(p1q);
        llr[2*LLR_W +: LLR_W] <= wsat(p2q);
        llr[3*LLR_W +: LLR_W] <= wsat(p3q);
        llr[4*LLR_W +: LLR_W] <= wsat(p4q);
        llr[5*LLR_W +: LLR_W] <= wsat(p5q);
    end
endmodule
