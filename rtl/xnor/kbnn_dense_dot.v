// kbnn_dense_dot: masked XNOR/popcount chunk dot + per-neuron accumulator + threshold / raw output stage
// (datapath of kbnn_bnn_dense). Stage numbers are those of kbnn_bnn_dense (inputs a/w/mask/t_in are stage-2 registers):
//   s3  x = (a ^ w) & (mlast ? mask : ones)     t3 = nin - T
//   s4..s6 popcount(x) (kbnn_popcnt_pipe)       t pipeline (SRL)
//   s7  acc = first ? pc : acc + pc  (acc_en/acc_first are the stage-6 flags)  -> acc = mismatches of the neuron so far
//   s8  hb  = (nin - 2*acc >= T)  <=>  (2*acc <= nin - T);   oval = nin - 2*acc  (signed 16, valid for the last chunk)
`timescale 1ns/1ps
module kbnn_dense_dot #(
    parameter integer VW      = 256,
    parameter integer MASK_EN = 1
) (
    input  wire          clk,
    input  wire [VW-1:0] a,
    input  wire [VW-1:0] w,
    input  wire [VW-1:0] mask,
    input  wire          mlast,
    input  wire          acc_en,
    input  wire          acc_first,
    input  wire [15:0]   t_in,
    input  wire [15:0]   nin,
    output reg           hb,
    output reg  [15:0]   oval
);
    localparam integer PCW = $clog2(VW) + 1;
    reg  [VW-1:0] x;
    wire [PCW-1:0] pc6;
    reg  signed [17:0] thr3, thr4, thr5, thr6, thr7;
    reg  [15:0] acc;
    kbnn_popcnt_pipe #(.W(VW), .OW(PCW)) u_pop (.clk(clk), .x(x), .count(pc6));
    always @(posedge clk) begin
        x <= (MASK_EN != 0) ? ((a ^ w) & (mlast ? mask : {VW{1'b1}})) : (a ^ w);
        thr3 <= $signed({2'b00, nin}) - $signed({{2{t_in[15]}}, t_in});
        thr4 <= thr3; thr5 <= thr4; thr6 <= thr5; thr7 <= thr6;
        if (acc_en) acc <= acc_first ? {{(16-PCW){1'b0}}, pc6} : acc + {{(16-PCW){1'b0}}, pc6};
        hb <= ($signed({1'b0, acc, 1'b0}) <= thr7);
        oval <= nin - {acc[14:0], 1'b0};
    end
endmodule
