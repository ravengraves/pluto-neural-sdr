// kbnn_re_mask: per-RE resource mask lookup shared by the TX grid builder and the RX deframer feed.
//
// The mask has one bit per (data symbol, subcarrier group): 13 data symbols (sym_l = 1..13; symbol 0 is the
// sync symbol) x 8 groups of 78 used subcarriers (u = 0..623, group g = u / 78). Bit index = (sym_l-1)*8 + g,
// i.e. byte (sym_l-1) of the 104-bit vector holds the 8 groups of that symbol (bit 0 = lowest group).
// Register view (4 x 32 bit): REG_MASK0 = {sym 4, sym 3, sym 2, sym 1}, REG_MASK1 = {8, 7, 6, 5},
// REG_MASK2 = {12, 11, 10, 9}, REG_MASK3[7:0] = sym 13 (upper bits ignored). All-ones = today's behaviour.
// mask_ok = 1: the data RE at (sym_l, u) carries coded bits; 0: the TX writes zero and consumes no bits,
// the RX drops the RE before the LLR FIFO. Pilots are never masked (channel estimation is unchanged).
// band (2026-10-28, asymmetric FDD): active subcarrier groups; a data RE outside the band is masked (8'hFF = unchanged).
// Purely combinational: 7 constant compares (group boundaries) + a 104:1 select.
`timescale 1ns/1ps
module kbnn_re_mask #(
    parameter integer UW = 10
) (
    input  wire [3:0]    sym_l,
    input  wire [UW-1:0] u,
    input  wire [103:0]  mask,
    input  wire [7:0]    band,
    output wire          mask_ok
);
    wire [2:0] g = (u < 78) ? 3'd0 : (u < 156) ? 3'd1 : (u < 234) ? 3'd2 : (u < 312) ? 3'd3 :
                   (u < 390) ? 3'd4 : (u < 468) ? 3'd5 : (u < 546) ? 3'd6 : 3'd7;
    wire [3:0] lm1 = sym_l - 4'd1;                 // 0..12 for data symbols
    wire [6:0] idx = {lm1, g};                     // (sym_l-1)*8 + g
    assign mask_ok = ((idx < 7'd104) ? mask[idx] : 1'b1) & band[g];
endmodule
