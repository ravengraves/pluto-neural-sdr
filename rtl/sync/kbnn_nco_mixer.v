// kbnn_nco_mixer: complex mixer with a phase-accumulator NCO and a quarter-wave sine ROM.
// phase_inc is in turns per sample, Q32 signed. out = in * exp(-j*2*pi*phase) (derotation when
// phase_inc = +CFO). Four pipeline stages, s16 in/out, Q1.15 sin/cos (rounded).
`timescale 1ns/1ps
module kbnn_nco_mixer #(
    parameter integer LUT_BITS = 10      // quarter-wave table of 2^LUT_BITS entries
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    input  wire signed [15:0] in_re,
    input  wire signed [15:0] in_im,
    input  wire signed [31:0] phase_inc,
    input  wire               phase_clear,
    output reg                out_valid,
    output reg  signed [15:0] out_re,
    output reg  signed [15:0] out_im
);
    localparam integer QN = 1 << LUT_BITS;
    // sin(2*pi*(i+0.5)/(4*QN)) * 32767 for i in [0, QN)
    reg [15:0] qsin [0:QN-1];
`ifdef YOSYS
    // yosys cannot evaluate real arithmetic: load the identical table (LUT_BITS = 10) from the generated hex
    initial $readmemh("rtl/sync/kbnn_sincos_q10.hex", qsin);
`else
    integer ii;
    real ang;
    initial begin
        for (ii = 0; ii < QN; ii = ii + 1) begin
            ang = 6.283185307179586 * (ii + 0.5) / (4.0 * QN);
            qsin[ii] = $rtoi($sin(ang) * 32767.0 + 0.5);
        end
    end
`endif

    reg [31:0] phase;
    always @(posedge clk) begin
        if (rst || phase_clear) phase <= 32'd0;
        else if (in_valid) phase <= phase + phase_inc;
    end

    // stage 1: quadrant decode
    wire [1:0]          quad = phase[31:30];
    wire [LUT_BITS-1:0] frac = phase[29 -: LUT_BITS];
    wire [LUT_BITS-1:0] frac_inv = ~frac;
    reg  v1; reg [1:0] q1; reg signed [15:0] r1, i1;
    reg  [15:0] s_lut, c_lut;
    always @(posedge clk) begin
        v1 <= in_valid & ~rst; q1 <= quad; r1 <= in_re; i1 <= in_im;
        // sin uses frac in quadrants 0/2 and inverted frac in 1/3; cos the opposite
        s_lut <= qsin[(quad[0]) ? frac_inv : frac];
        c_lut <= qsin[(quad[0]) ? frac : frac_inv];
    end
    // stage 2: signs. sin positive in quadrants 0,1; cos positive in 0,3
    reg v2; reg signed [15:0] r2, i2, sn, cs;
    always @(posedge clk) begin
        v2 <= v1; r2 <= r1; i2 <= i1;
        sn <= q1[1] ? -$signed({1'b0, s_lut[15:0]}) : $signed({1'b0, s_lut[15:0]});
        cs <= (q1 == 2'd1 || q1 == 2'd2) ? -$signed({1'b0, c_lut[15:0]}) : $signed({1'b0, c_lut[15:0]});
    end
    // stage 3: multiply by exp(-j theta) = cos - j sin : (r + j i)(cos - j sin); the Q15 rounding constant is
    // added here so that it lands in the DSP post-adder instead of a 33-bit LUT adder in the output stage
    reg v3; reg signed [32:0] pr, pi;
    always @(posedge clk) begin
        v3 <= v2;
        pr <= r2 * cs + (i2 * sn + 33'sd16384);
        pi <= i2 * cs + (33'sd16384 - r2 * sn);
    end
    function signed [15:0] rnd15;       // saturating >> 15 of the pre-rounded product
        input signed [32:0] v;
        reg signed [17:0] r;
        begin
            r = v[32:15];
            if (r > 32767) rnd15 = 16'sd32767;
            else if (r < -32768) rnd15 = -16'sd32768;
            else rnd15 = r[15:0];
        end
    endfunction
    always @(posedge clk) begin
        out_valid <= v3 & ~rst;
        out_re <= rnd15(pr);
        out_im <= rnd15(pi);
    end
endmodule
