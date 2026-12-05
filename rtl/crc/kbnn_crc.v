// kbnn_crc: bit-serial-equivalent CRC over a byte stream, W bits (8/16/24), MSB-first bit order,
// polynomial POLY (without the leading 1), initial value INIT, no final XOR (parameterisable).
// One byte per clock. `clear` resets the register; `crc` is valid the cycle after the last byte.
// Defaults: CRC-8 poly 0x07 init 0 (as in PLAN.md); CRC-16-CCITT is POLY=0x1021 INIT=0xFFFF.
`timescale 1ns/1ps
module kbnn_crc #(
    parameter integer W = 8,
    parameter [W-1:0] POLY = 8'h07,
    parameter [W-1:0] INIT = {W{1'b0}},
    parameter [W-1:0] XOROUT = {W{1'b0}}
) (
    input  wire         clk,
    input  wire         clear,
    input  wire         in_valid,
    input  wire [7:0]   in_byte,
    output wire [W-1:0] crc
);
    reg [W-1:0] r;
    assign crc = r ^ XOROUT;
    function [W-1:0] step8;
        input [W-1:0] c;
        input [7:0] b;
        integer k;
        reg [W-1:0] t;
        begin
            t = c ^ ({b, {(W-8){1'b0}}});           // align byte with the MSBs (W >= 8)
            for (k = 0; k < 8; k = k + 1)
                t = t[W-1] ? ((t << 1) ^ POLY) : (t << 1);
            step8 = t;
        end
    endfunction
    always @(posedge clk) begin
        if (clear) r <= INIT;
        else if (in_valid) r <= step8(r, in_byte);
    end
endmodule
