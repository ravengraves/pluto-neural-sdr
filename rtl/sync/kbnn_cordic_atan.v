// kbnn_cordic_atan: vectoring-mode CORDIC, angle = atan2(y, x) in turns, Q(AW) two's complement
// (-0.5 .. 0.5 turns = -pi .. pi). ITER serial iterations (one request at a time), latency ITER + 2 clocks.
`timescale 1ns/1ps
module kbnn_cordic_atan #(
    parameter integer W = 24,      // input width (signed)
    parameter integer AW = 16,     // angle output width (turns, signed)
    parameter integer ITER = 14,
    parameter integer NEG1C = 0,   // 1: map x < 0 to the right half plane with one's complement (~x, ~y) instead of
                                   // -x, -y (no negation adders; error <= 1 LSB of the input, for normalised inputs)
    parameter integer ZW = 32,     // angle accumulator width (turns, modulo one turn); 32 = exact former behaviour,
                                   // < 32: atan(2^-i) rounded to ZW bits (error <= ITER/2 LSB of ZW bits)
    parameter integer USE_DSP = 1  // 1: the x / y iteration steps in two DSP48 (C + A*B + cin, B = 2^(16-i)) instead of two LUT
                                   // barrel shifters and adders (same results; needs W <= 23, ITER <= 17); 0: LUT datapath
) (
    input  wire                 clk,
    input  wire                 in_valid,
    input  wire signed [W-1:0]  x,
    input  wire signed [W-1:0]  y,
    output reg                  out_valid,
    output reg  signed [AW-1:0] angle,
    output wire        [W:0]    mag        // final x register = K*|(x, y)| (K = prod sqrt(1 + 2^-2i), ~1.64676 for ITER 14),
                                           // valid with out_valid and held until the next request; leave open if unused
);
    // atan(2^-i) in turns, Q32 (1 turn = 2^32)
    function [31:0] atan_turns;
        input [4:0] i;
        begin
            case (i)
                0: atan_turns = 32'd536870912;   // 0.125 turn (45 deg)
                1: atan_turns = 32'd316933406;
                2: atan_turns = 32'd167458907;
                3: atan_turns = 32'd85004756;
                4: atan_turns = 32'd42667331;
                5: atan_turns = 32'd21354465;
                6: atan_turns = 32'd10679838;
                7: atan_turns = 32'd5340245;
                8: atan_turns = 32'd2670163;
                9: atan_turns = 32'd1335087;
                10: atan_turns = 32'd667544;
                11: atan_turns = 32'd333772;
                12: atan_turns = 32'd166886;
                13: atan_turns = 32'd83443;
                14: atan_turns = 32'd41722;
                15: atan_turns = 32'd20861;
                default: atan_turns = 32'd10430;
            endcase
        end
    endfunction

    // 2026-10-29 (refactor): USE_DSP = 1 moves the x / y steps into two DSP48 (see below), bit-exact with USE_DSP = 0.
    // Serial implementation: one CORDIC iteration per clock in a single register set (both users issue
    // one request at a time and wait for out_valid). Latency ITER + 2 clocks, same arithmetic (and
    // therefore the same result) as the former fully pipelined version, ~1/ITER of its logic.
    // 2026-10-24: the angle accumulator is a 32-bit wrap-around register (one turn = 2^32; only bits
    // [31 -: AW] are output, so the former 34-bit headroom and the +-0.5 turn distinction change nothing), the
    // rounding constant is folded into its start value, and the shift amount is clog2(ITER) bits wide. Bit-exact
    // with the previous version for every input.
    localparam integer ITW = (ITER > 16) ? 5 : 4;
    localparam [ZW-1:0] RND = {{(ZW-1){1'b0}}, 1'b1} << (ZW - AW - 1);   // round the angle to AW bits
    localparam [ZW-1:0] HALF = {1'b1, {(ZW-1){1'b0}}};                 // +-0.5 turn
    reg signed [W+1:0] xr, yr;
    reg        [ZW-1:0] zr;         // turns, Q(ZW) modulo one turn
    reg                busy;
    reg [4:0]          it;
    reg                fin;
    wire [ITW-1:0]      its = it[ITW-1:0];
    wire signed [W+1:0] xsh = xr >>> its;
    wire signed [W+1:0] ysh = yr >>> its;
    wire [31:0]         at32 = atan_turns({{(5-ITW){1'b0}}, its});
    wire [32:0]         at33 = {1'b0, at32} + ((ZW < 32) ? (33'd1 << (31 - ZW)) : 33'd0);   // round to ZW bits
    wire [ZW-1:0]       at  = at33 >> (32 - ZW);
    // USE_DSP: one iteration step v' = v +- (u >>> i) as P = {v, 16 x c} + (u ^ c) * 2^(16-i) + c, v' = P >>> 16, with c = 1 for a
    // subtraction: v - floor(u / 2^i) = v + floor(~u / 2^i) + 1 (~u = -u - 1), so the one's complement on the A input and the carry
    // pattern on the C input give exactly the LUT datapath's result. No shifter; the XOR merges into one LUT per A bit.
    wire                nd  = yr[W+1];                       // yr < 0: x subtracts, y adds
    wire [17:0]         bsh = 18'd65536 >> its;              // 2^(16-i)
    wire signed [W+1:0] ax  = yr ^ {(W+2){nd}};
    wire signed [W+1:0] ay  = xr ^ {(W+2){~nd}};
    (* use_dsp = "yes" *) wire signed [47:0] px = $signed({xr, {16{nd}}}) + ax * $signed(bsh) + $signed({47'd0, nd});
    (* use_dsp = "yes" *) wire signed [47:0] py = $signed({yr, {16{~nd}}}) + ay * $signed(bsh) + $signed({47'd0, ~nd});
    always @(posedge clk) begin
        fin <= 1'b0;
        if (in_valid) begin
            // stage 0: map into the right half plane (|angle| <= 90 deg) by rotating +-180 if x < 0
            busy <= 1'b1; it <= 5'd0;
            if (x < 0) begin
                xr <= NEG1C ? ~$signed({{2{x[W-1]}}, x}) : -$signed({{2{x[W-1]}}, x});
                yr <= NEG1C ? ~$signed({{2{y[W-1]}}, y}) : -$signed({{2{y[W-1]}}, y});
                zr <= HALF + RND;
            end else begin
                xr <= $signed({{2{x[W-1]}}, x});
                yr <= $signed({{2{y[W-1]}}, y});
                zr <= RND;
            end
        end else if (busy) begin
            if (USE_DSP != 0) begin
                xr <= px[16 +: W+2]; yr <= py[16 +: W+2];
            end else if (yr >= 0) begin
                xr <= xr + ysh; yr <= yr - xsh;
            end else begin
                xr <= xr - ysh; yr <= yr + xsh;
            end
            zr <= (yr >= 0) ? zr + at : zr - at;
            it <= it + 1'b1;
            if (it == ITER - 1) begin busy <= 1'b0; fin <= 1'b1; end
        end
    end
    always @(posedge clk) begin
        out_valid <= fin;
        angle <= zr[ZW-1 -: AW];
    end
    assign mag = xr[W:0];        // x >= 0 after the half-plane mapping and only grows: K*sqrt(2)*2^(W-1) < 2^(W+1)
    initial begin busy = 1'b0; fin = 1'b0; it = 5'd0; end
endmodule
