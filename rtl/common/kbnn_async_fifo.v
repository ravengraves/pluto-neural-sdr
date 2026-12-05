// kbnn_async_fifo: dual-clock FIFO with Gray-code pointers (depth 2^AW, width W).
`timescale 1ns/1ps
module kbnn_async_fifo #(
    parameter integer W = 32,
    parameter integer AW = 6
) (
    input  wire         wr_clk,
    input  wire         wr_rst,
    input  wire         wr_en,
    input  wire [W-1:0] wr_data,
    output wire         wr_full,
    input  wire         rd_clk,
    input  wire         rd_rst,
    input  wire         rd_en,
    output reg  [W-1:0] rd_data,
    output wire         rd_empty
);
    reg [W-1:0] mem [0:(1<<AW)-1];
    reg [AW:0] wptr_bin, wptr_gray, rptr_bin, rptr_gray;
    reg [AW:0] wq1_rptr_gray, wq2_rptr_gray, rq1_wptr_gray, rq2_wptr_gray;
    function [AW:0] bin2gray; input [AW:0] b; begin bin2gray = b ^ (b >> 1); end endfunction
    wire [AW:0] wptr_bin_next = wptr_bin + (wr_en & ~wr_full);
    wire [AW:0] wptr_gray_next = bin2gray(wptr_bin_next);
    assign wr_full = (wptr_gray == {~wq2_rptr_gray[AW:AW-1], wq2_rptr_gray[AW-2:0]});
    always @(posedge wr_clk) begin
        if (wr_rst) begin wptr_bin <= 0; wptr_gray <= 0; wq1_rptr_gray <= 0; wq2_rptr_gray <= 0; end
        else begin
            if (wr_en && !wr_full) mem[wptr_bin[AW-1:0]] <= wr_data;
            wptr_bin <= wptr_bin_next; wptr_gray <= wptr_gray_next;
            wq1_rptr_gray <= rptr_gray; wq2_rptr_gray <= wq1_rptr_gray;
        end
    end
    wire [AW:0] rptr_bin_next = rptr_bin + (rd_en & ~rd_empty);
    assign rd_empty = (rptr_gray == rq2_wptr_gray);
    always @(posedge rd_clk) begin
        if (rd_rst) begin rptr_bin <= 0; rptr_gray <= 0; rq1_wptr_gray <= 0; rq2_wptr_gray <= 0; end
        else begin
            if (rd_en && !rd_empty) rd_data <= mem[rptr_bin[AW-1:0]];
            rptr_bin <= rptr_bin_next; rptr_gray <= bin2gray(rptr_bin_next);
            rq1_wptr_gray <= wptr_gray; rq2_wptr_gray <= rq1_wptr_gray;
        end
    end
endmodule
