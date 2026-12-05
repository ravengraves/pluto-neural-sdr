// kbnn_thermo_enc: one feature per clock thermometer encoder, L parallel signed 16-bit compares (registered):
//   bits[k] = (x >= th[16k +: 16]),  k = 0..L-1
`timescale 1ns/1ps
module kbnn_thermo_enc #(
    parameter integer L = 8
) (
    input  wire            clk,
    input  wire [15:0]     x,
    input  wire [16*L-1:0] th,
    output reg  [L-1:0]    bits
);
    integer k;
    always @(posedge clk)
        for (k = 0; k < L; k = k + 1) bits[k] <= ($signed(x) >= $signed(th[16*k +: 16]));
endmodule
