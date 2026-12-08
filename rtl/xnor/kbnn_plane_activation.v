// Experimental drop-in activation stage for the correction plane finalizer.
// Input is the existing saturated address y+512; output is signed Q2.13.
// One synchronous sample, matching the latency of kbnn_bnn_dec's ROM.
// MODE=1 elaborates only signed compares, clip, register and constant shifts;
// it has no ROM, multiplier or tanh. MODE=2 uses an 8-bit coefficient ROM.
// MODE=0 retains the shipped signed16 ROM, for comparison only.
`timescale 1ns/1ps
module kbnn_plane_activation #(
    parameter integer MODE = 1,
    parameter integer INPUT_SHIFT = 1,
    parameter integer OUTPUT_SHIFT = 4,
    parameter integer PER_MOD_SHIFT = 0,
    parameter [1:0] INPUT_SHIFT_M0 = 2'd1,
    parameter [1:0] INPUT_SHIFT_M1 = 2'd2,
    parameter [1:0] INPUT_SHIFT_M2 = 2'd0,
    parameter signed [7:0] MIN_CODE = -8'sd128,
    parameter signed [7:0] MAX_CODE = 8'sd127,
    parameter ROM_FILE = "rtl/xnor/kbnn_tanh_q64.hex"
) (
    input wire clk,
    input wire [9:0] addr,
    output wire signed [15:0] delta,
    input wire [1:0] mod_code
);
    generate
        if (MODE == 1) begin : clipped
            wire signed [10:0] y = $signed({1'b0,addr}) - 11'sd512;
            wire signed [12:0] expanded = {{2{y[10]}},y};
            wire signed [12:0] scaled;
            if (PER_MOD_SHIFT != 0) begin : modulation_shift
                wire [1:0] select_shift = mod_code == 2'd0 ? INPUT_SHIFT_M0 :
                    mod_code == 2'd1 ? INPUT_SHIFT_M1 : INPUT_SHIFT_M2;
                // Only elaborated constant shifts plus a small multiplexer.
                assign scaled = select_shift == 2'd0 ? expanded :
                                select_shift == 2'd1 ? expanded <<< 1 : expanded <<< 2;
            end else begin : constant_shift
                assign scaled = expanded <<< INPUT_SHIFT;
            end
            localparam signed [12:0] MIN_EXT = {{5{MIN_CODE[7]}}, MIN_CODE};
            localparam signed [12:0] MAX_EXT = {{5{MAX_CODE[7]}}, MAX_CODE};
            wire signed [7:0] clipped_code =
                scaled < MIN_EXT ? MIN_CODE : scaled > MAX_EXT ? MAX_CODE : scaled[7:0];
            reg signed [7:0] code_q;
            always @(posedge clk)
                code_q <= clipped_code;
            assign delta = $signed({{8{code_q[7]}}, code_q}) <<< OUTPUT_SHIFT;
        end else if (MODE == 2) begin : quantized_tanh
            (* rom_style = "block" *) reg [7:0] rom [0:1023];
            initial $readmemh(ROM_FILE,rom);
            reg signed [7:0] code_q;
            always @(posedge clk)
                code_q <= rom[addr];
            assign delta = $signed({{8{code_q[7]}}, code_q}) <<< OUTPUT_SHIFT;
        end else begin : legacy
            (* rom_style = "block" *) reg [15:0] rom [0:1023];
            initial $readmemh(ROM_FILE,rom);
            reg signed [15:0] code_q;
            always @(posedge clk)
                code_q <= rom[addr];
            assign delta = code_q;
        end
    endgenerate
endmodule
