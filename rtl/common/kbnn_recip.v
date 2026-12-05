// kbnn_recip: pipelined reciprocal of an unsigned 36-bit integer d > 0.
// Output mantissa m (25 bits, m in (2^23, 2^24]) and shift s such that 1/d ~= m * 2^-(59 - s), where
// d_n = d << s is normalised to [2^35, 2^36). Latency 6 clocks, one result per clock. Bit-exact mirror:
// sim/golden/recip_golden.py.
//
// 2026-10-26 (fixedpt): only the 18-bit mantissa m[24:7] is used (kbnn_chan_eq), so m[6:0] = 0 and m[24:7] is
// round(2^52 / d_n) up to the table error: a 512-entry block-RAM table (one RAMB18, 512 x 36: a_i 25 bits, b_i
// 11 bits) of minimax-shifted chords of 2^59/x over [x_i, x_i + 2^26) and one DSP48 (P = 32 a - b (2 f + 1),
// f = d_n[25:17]) replace the LUT-ROM + Newton step (4 DSP). Max relative error of m[24:7] 2^-16.9
// (the former truncated m[24:7] 2^-16.0), see sim/golden/fixedpt_eval.py recip. Only d_n[34:17] is used, so the
// normalisation shifters produce 24 / 18 bits instead of 36 / 36.
//
// Pipeline (all registered):
//   1: coarse normalisation: first non-zero 6-bit group -> shift by 0/6/../30 (top 24 bits kept)
//   2: fine normalisation 0..5 (18 bits d_n[34:17]), s
//   3: table read (block RAM, registered address = stage-2 register)
//   4: table output register / DSP input registers
//   5: P = {a, 5'b0} - b * {f, 1'b1}   (DSP, a carries the +2^11 rounding constant)
//   6: m = {P[29:12], 7'd0}
// d = 0 is outside the contract (s = 35, m = table entry 0; the equaliser never presents 0 because its
// denominator is |H|^2 + sigma2 + 1).
`timescale 1ns/1ps
module kbnn_recip (
    input  wire        clk,
    input  wire        in_valid,
    input  wire [35:0] d,
    output reg         out_valid,
    output reg  [24:0] m,
    output reg  [5:0]  s
);
    // table: entry i covers d_n in [x0, x0 + 2^26), x0 = 2^35 + i 2^26. f(x) = round(2^59 / x) at the start (f0),
    // middle (fm) and end (f1); chord slope b = round((f0 - f1) / 32) in 2^-4 units per f step; the chord is
    // lowered by half its mid-point error (e2 / 4 = e / 2, minimax) and carries +64 (= 2^11 in P: rounding of P >> 12).
    (* rom_style = "block" *) reg [35:0] lut [0:511];
    integer i;
    reg [63:0] x0, f0, f1, fm, e2, a, b;
    initial begin
        for (i = 0; i < 512; i = i + 1) begin
            x0 = (64'd1 << 35) + (i << 26);
            f0 = ((64'd1 << 59) + (x0 >> 1)) / x0;
            f1 = ((64'd1 << 59) + ((x0 + (64'd1 << 26)) >> 1)) / (x0 + (64'd1 << 26));
            fm = ((64'd1 << 59) + ((x0 + (64'd1 << 25)) >> 1)) / (x0 + (64'd1 << 25));
            e2 = f0 + f1 - 2 * fm;
            a  = f0 - (e2 >> 2) + 64;
            b  = (f0 - f1 + 16) >> 5;
            lut[i] = {a[24:0], b[10:0]};
        end
    end
    // leading-zero count of a 6-bit group (0..5; 5 for an all-zero group)
    function [2:0] lz6; input [5:0] g;
        begin
            casez (g)
                6'b1?????: lz6 = 3'd0;
                6'b01????: lz6 = 3'd1;
                6'b001???: lz6 = 3'd2;
                6'b0001??: lz6 = 3'd3;
                6'b00001?: lz6 = 3'd4;
                default:   lz6 = 3'd5;
            endcase
        end
    endfunction
    // stage 1: coarse normalisation by whole 6-bit groups (only bits 35..12 are needed downstream)
    wire [5:0] gnz = {|d[35:30], |d[29:24], |d[23:18], |d[17:12], |d[11:6], |d[5:0]};
    wire [2:0] nc = lz6(gnz);
    reg [35:12] dc;
    always @(*) begin
        case (nc)
            3'd0: dc = d[35:12];
            3'd1: dc = d[29:6];
            3'd2: dc = d[23:0];
            3'd3: dc = {d[17:0], 6'd0};
            3'd4: dc = {d[11:0], 12'd0};
            default: dc = {d[5:0], 18'd0};
        endcase
    end
    reg v1; reg [35:12] dc1; reg [2:0] nc1;
    always @(posedge clk) begin v1 <= in_valid; dc1 <= dc; nc1 <= nc; end
    // stage 2: fine normalisation (0..5): d_n[34:17]
    wire [2:0] nf = lz6(dc1[35:30]);
    reg [34:17] dn;
    always @(*) begin
        case (nf)
            3'd0: dn = dc1[34:17];
            3'd1: dn = dc1[33:16];
            3'd2: dn = dc1[32:15];
            3'd3: dn = dc1[31:14];
            3'd4: dn = dc1[30:13];
            default: dn = dc1[29:12];
        endcase
    end
    reg v2; reg [34:17] dn2; reg [5:0] s2;
    always @(posedge clk) begin
        v2 <= v1; dn2 <= dn;
        s2 <= {1'b0, nc1, 2'b00} + {2'b00, nc1, 1'b0} + {3'd0, nf};   // 6 * nc1 + nf
    end
    // stage 3: table read
    reg v3; reg [35:0] t3; reg [9:0] f3; reg [5:0] s3;
    always @(posedge clk) begin v3 <= v2; t3 <= lut[dn2[34:26]]; f3 <= {dn2[25:17], 1'b1}; s3 <= s2; end
    // stage 4: registered table output and DSP operands
    reg v4; reg [24:0] a4; reg [10:0] b4; reg [9:0] f4; reg [5:0] s4;
    always @(posedge clk) begin v4 <= v3; a4 <= t3[35:11]; b4 <= t3[10:0]; f4 <= f3; s4 <= s3; end
    // stage 5: P = 32 a - b (2 f + 1)  (< 2^30, > 0)
    reg v5; reg [29:0] p5; reg [5:0] s5;
    always @(posedge clk) begin v5 <= v4; s5 <= s4; p5 <= {a4, 5'd0} - b4 * f4; end
    // stage 6
    always @(posedge clk) begin
        out_valid <= v5; s <= s5;
        m <= {p5[29:12], 7'd0};
    end
endmodule
