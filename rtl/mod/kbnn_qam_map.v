// kbnn_qam_map: 3GPP 38.211 5.1 Gray QAM mapper to s16 I/Q with unit RMS = GRID_RMS (8192).
//   mod 0 = QPSK (2 bits), 1 = 16-QAM (4 bits), 2 = 64-QAM (6 bits). bits[5:0] = {b5..b0}, b0 is the
//   first bit of the symbol (38.211 ordering: b(i), b(i+1), ...). One symbol per clock.
//   QPSK : d = ((1-2b0) + j(1-2b1)) / sqrt(2)
//   16QAM: d = ((1-2b0)(2-(1-2b2)) + j(1-2b1)(2-(1-2b3))) / sqrt(10)
//   64QAM: d = ((1-2b0)(4-(1-2b2)(2-(1-2b4))) + j(1-2b1)(4-(1-2b3)(2-(1-2b5)))) / sqrt(42)
// Amplitudes (rounded): QPSK 5793; 16QAM 2590, 7771; 64QAM 1264, 3792, 6320, 8848.
// 2026-10-24 (opt): the level is one signed constant table over {mod, sign, mid, lsb} (5 inputs -> one LUT5
// per output bit) instead of a magnitude table followed by a 16-bit negate.
`timescale 1ns/1ps
module kbnn_qam_map (
    input  wire        clk,
    input  wire        in_valid,
    input  wire [1:0]  mod,
    input  wire [5:0]  bits,
    output reg         out_valid,
    output reg  signed [15:0] out_re,
    output reg  signed [15:0] out_im
);
    function signed [15:0] level;
        input [1:0] m;
        input b_sign, b_mid, b_lsb;   // (1-2b_sign) * magnitude index from the Gray bits
        begin
            casez ({m, b_sign, b_mid, b_lsb})
                5'b00_0_??: level =  16'sd5793;
                5'b00_1_??: level = -16'sd5793;
                5'b01_0_0?: level =  16'sd2590;      // 2-(1-2b): b=0 -> 1, b=1 -> 3
                5'b01_0_1?: level =  16'sd7770;
                5'b01_1_0?: level = -16'sd2590;
                5'b01_1_1?: level = -16'sd7770;
                // 4-(1-2b_mid)(2-(1-2b_lsb)) : (b_mid,b_lsb)=00->3, 01->1, 10->5, 11->7
                5'b1?_0_00: level =  16'sd3792;
                5'b1?_0_01: level =  16'sd1264;
                5'b1?_0_10: level =  16'sd6320;
                5'b1?_0_11: level =  16'sd8848;
                5'b1?_1_00: level = -16'sd3792;
                5'b1?_1_01: level = -16'sd1264;
                5'b1?_1_10: level = -16'sd6320;
                default:    level = -16'sd8848;
            endcase
        end
    endfunction
    always @(posedge clk) begin
        out_valid <= in_valid;
        if (in_valid) begin
            out_re <= level(mod, bits[0], bits[2], bits[4]);
            out_im <= level(mod, bits[1], bits[3], bits[5]);
        end
    end
endmodule
