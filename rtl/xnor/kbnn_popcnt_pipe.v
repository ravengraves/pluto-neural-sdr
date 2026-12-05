// kbnn_popcnt_pipe: pipelined population count of a W-bit vector, three register stages.
//   stage 1: 6-bit groups -> 3-bit counts (each output bit is one 6-input function = one LUT6)
//   stage 2: balanced adder trees over 8 group counts -> 6-bit block counts
//   stage 3: balanced adder tree over the (<= 16) block counts -> OW-bit total
// W <= 768 (16 blocks of 48 bits). Latency 3 clocks from x to count; one vector per clock.
`timescale 1ns/1ps
module kbnn_popcnt_pipe #(
    parameter integer W  = 256,
    parameter integer OW = 9            // 2**OW > W
) (
    input  wire          clk,
    input  wire [W-1:0]  x,
    output reg  [OW-1:0] count
);
    localparam integer NG6 = (W + 5) / 6;     // 6-bit groups
    localparam integer NB  = (NG6 + 7) / 8;   // blocks of 8 groups (<= 16)
    localparam integer WP  = NG6 * 6;
    wire [WP-1:0] xp = {{(WP-W){1'b0}}, x};

    reg [2:0] c6 [0:NG6-1];
    reg [5:0] cb [0:NB-1];
    integer g, b, j, k;
    reg [2:0] t3;
    reg [5:0] l8 [0:7];
    reg [OW-1:0] l16 [0:15];

    always @(posedge clk) begin
        for (g = 0; g < NG6; g = g + 1) begin
            t3 = 3'd0;
            for (b = 0; b < 6; b = b + 1) t3 = t3 + {2'b00, xp[g*6 + b]};
            c6[g] <= t3;
        end
        for (j = 0; j < NB; j = j + 1) begin
            for (k = 0; k < 8; k = k + 1) l8[k] = (j*8 + k < NG6) ? {3'b000, c6[(j*8 + k < NG6) ? j*8 + k : 0]} : 6'd0;
            for (k = 0; k < 4; k = k + 1) l8[k] = l8[2*k] + l8[2*k+1];
            for (k = 0; k < 2; k = k + 1) l8[k] = l8[2*k] + l8[2*k+1];
            cb[j] <= l8[0] + l8[1];
        end
        for (k = 0; k < 16; k = k + 1) l16[k] = (k < NB) ? {{(OW-6){1'b0}}, cb[(k < NB) ? k : 0]} : {OW{1'b0}};
        for (k = 0; k < 8; k = k + 1) l16[k] = l16[2*k] + l16[2*k+1];
        for (k = 0; k < 4; k = k + 1) l16[k] = l16[2*k] + l16[2*k+1];
        for (k = 0; k < 2; k = k + 1) l16[k] = l16[2*k] + l16[2*k+1];
        count <= l16[0] + l16[1];
    end
endmodule
