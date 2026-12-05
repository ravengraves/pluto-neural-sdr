// kbnn_sincos: cos/sin of an angle in turns (Q16 signed, -0.5..0.5) via a quarter-wave ROM, Q1.15 out.
// Latency 2 clocks.
`timescale 1ns/1ps
module kbnn_sincos #(
    parameter integer LUT_BITS = 10
) (
    input  wire               clk,
    input  wire               in_valid,
    input  wire [15:0]        angle,       // turns, unsigned wrap (0 = 0 rad, 0x4000 = pi/2)
    output reg                out_valid,
    output reg  signed [15:0] cos_o,
    output reg  signed [15:0] sin_o
);
    localparam integer QN = 1 << LUT_BITS;
    reg [15:0] qsin [0:QN-1];
`ifdef YOSYS
    // yosys cannot evaluate real arithmetic: load the identical table (LUT_BITS = 10) from the generated hex
    initial $readmemh("rtl/sync/kbnn_sincos_q10.hex", qsin);
`else
    integer ii;
    real ang;
    initial for (ii = 0; ii < QN; ii = ii + 1) begin
        ang = 6.283185307179586 * (ii + 0.5) / (4.0 * QN);
        qsin[ii] = $rtoi($sin(ang) * 32767.0 + 0.5);
    end
`endif
    wire [1:0] quad = angle[15:14];
    wire [LUT_BITS-1:0] frac = angle[13 -: LUT_BITS];
    reg v1; reg [1:0] q1; reg [15:0] s_lut, c_lut;
    always @(posedge clk) begin
        v1 <= in_valid; q1 <= quad;
        s_lut <= qsin[quad[0] ? ~frac : frac];
        c_lut <= qsin[quad[0] ? frac : ~frac];
    end
    always @(posedge clk) begin
        out_valid <= v1;
        sin_o <= q1[1] ? -$signed({1'b0, s_lut}) : $signed({1'b0, s_lut});
        cos_o <= (q1 == 2'd1 || q1 == 2'd2) ? -$signed({1'b0, c_lut}) : $signed({1'b0, c_lut});
    end
endmodule
