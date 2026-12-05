// kbnn_gold_seq: 3GPP 38.211 5.2.1 length-31 Gold sequence generator (Nc = 1600).
// `load` seeds both LFSRs directly with their states after the 1600-step warm-up (GF(2) fast-forward
// matrix in kbnn_gold_ff.vh), so `ready` is high one cycle later. Each `advance` then produces the next
// two bits c(2n), c(2n+1) on bits[1:0] (valid the following cycle).
`timescale 1ns/1ps
module kbnn_gold_seq (
    input  wire        clk,
    input  wire        rst,
    input  wire        load,
    input  wire [30:0] c_init,
    input  wire        advance,
    output reg         ready,
    output reg  [1:0]  bits
);
    `include "kbnn_gold_ff.vh"
    reg [30:0] x1, x2;
    function [30:0] step1; input [30:0] x; begin step1 = {x[3] ^ x[0], x[30:1]}; end endfunction
    function [30:0] step2; input [30:0] x; begin step2 = {x[3] ^ x[2] ^ x[1] ^ x[0], x[30:1]}; end endfunction
    wire [30:0] x1a = step1(x1), x1b = step1(x1a);
    wire [30:0] x2a = step2(x2), x2b = step2(x2a);
    always @(posedge clk) begin
        if (rst) begin ready <= 1'b0; x1 <= GOLD_X1_1600; x2 <= 31'd0; bits <= 2'b00; end
        else if (load) begin
            x1 <= GOLD_X1_1600; x2 <= gold_x2_ff(c_init); ready <= 1'b1;
        end else if (ready && advance) begin
            bits <= {x1a[0] ^ x2a[0], x1[0] ^ x2[0]};   // {c(2n+1), c(2n)}
            x1 <= x1b; x2 <= x2b;
        end
    end
endmodule
