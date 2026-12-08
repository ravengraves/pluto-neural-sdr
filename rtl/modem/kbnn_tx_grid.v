// kbnn_tx_grid: builds one OFDM symbol's resource grid in the kbnn_ofdm_tx grid RAM.
//   symbol 0 of a frame : sync symbol, Gold QPSK x sqrt(2) on the even subcarriers (TDD sync TS, see 2026-10-28 below)
//   other symbols       : pilots (pattern rs below), Gold QPSK, +-5793, and data REs
//                         (QAM from the framer bit stream, mod = QPSK/16/64), unused subcarriers zero.
// Walks the used subcarriers once per symbol (USED clocks + gold warm-up overlap), requesting bits from the framer
// as needed. `sym_go` starts a symbol (grid_can_write must be high); `frame_sym0` marks the sync symbol.
//
// 2026-10-24 (opt):
//  * coded-bit buffer = two 64-bit words used as a 128-bit ring with an even read pointer: a new word always
//    lands in the half at (rp + bcnt) mod 128 = 0 or 64 (words are 64 bits, the ring starts empty), so the
//    64-into-128 insertion barrel shifter and the 128-bit variable right shift are replaced by two 64-bit
//    registers with clock enables and six 64:1 bit selects;
//  * pilots go through the QAM mapper (pilot = QPSK(c(2u), c(2u+1)) at the data QPSK amplitude 5793), and the
//    mapper's output register is the first stage of a single two-stage write pipeline that otherwise carries
//    only k, a 2-bit source select and the ZC ROM index (the ROM is read in the second stage);
//  * running subcarrier counter `ku` instead of two adders per RE, 14*slot as shift-subtract (no DSP);
//  * per-RE resource mask `re_mask` (layout of kbnn_re_mask, 13 data symbols x 8 groups of 78 subcarriers): a masked
//    data RE is written as zero and consumes no coded bits; pilots are never masked. All-ones = unchanged.
// 2026-10-28 (asymmetric FDD, docs/ASYM_FDD.md): `band` = active subcarrier groups (8 groups of USED/8 subcarriers, the
//  re_mask groups; contiguous; 8'hFF = full width, bit-exact with the behaviour above). Outside the band nothing is sent:
//  pilots are written as zero (the Gold sequence still advances per used subcarrier, so in-band pilots keep their values) and
//  data REs count as masked.
// 2026-10-28 (TDD, docs/TDD.md section 2): pilot pattern rs (quasi-static): RS classes per data symbol (comb4: P = 4, comb2: P = 2;
//  class c = (u / 3) mod 4 is a pilot class when its age min((l - c) mod P, l) is 0: the sync TS refreshes every class). The sync
//  symbol is the sync TS: Gold QPSK +-8192 (sqrt(2) x the pilot amplitude, seed of symbol 0) on every even subcarrier k of the band,
//  built on the used-subcarrier walk like a data symbol. (comb1 and the full TS on data symbol 1 are gone, v0x0007_2000.)
`timescale 1ns/1ps
module kbnn_tx_grid #(
    parameter integer LOGN = 10,
    parameter integer USED = 624
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               sym_go,
    input  wire               bootstrap,
    input  wire [43:0]        boot_body,
    input wire [7:0] boot_source,
    input  wire               frame_sym0,      // this symbol is the frame's sync symbol
    input  wire               flush_bits,      // with sym_go: first data symbol of a frame -> drop buffered coded bits
    input  wire [3:0]         sym_l,           // symbol index within the slot (pilot phase)
    input  wire [7:0]         slot,
    input  wire [1:0]         mod,
    input  wire [103:0]       re_mask,         // resource mask, bit (sym_l-1)*8 + u/78 (all-ones: every data RE used)
    input  wire [7:0]         band,            // active subcarrier groups (contiguous, 8'hFF = full width; quasi-static)
    input  wire               rs,              // RS density 0 comb4, 1 comb2 (quasi-static, header)
    output reg                busy,
    output reg                sym_done,
    // framer word interface (64 coded bits per request)
    output reg                word_req,
    input  wire               word_valid,
    input  wire [63:0]        word_data,
    // grid write port (kbnn_ofdm_tx)
    output reg                grid_we,
    output reg  [LOGN-1:0]    grid_k,
    output reg  signed [15:0] grid_re,
    output reg  signed [15:0] grid_im,
    output reg                grid_done,
    output wire [7:0]         ring_bits,       // coded bits requested from the framer but not yet placed (flushed at a frame start)
    output wire               init_busy,       // high during the start-up zeroing of both buffers
    output reg                init_sel         // grid buffer being zeroed (parent drives grid_wsel from it)
);
    localparam integer N = 1 << LOGN;
    localparam integer HALF = USED / 2;
    // Gold pilots: c_init = (2^10 * (14*slot + sym_l + 1)) * 2 + 1
    reg g_load; wire g_adv; wire g_ready; wire [1:0] g_bits;
    wire [11:0] c_v = ({slot, 4'b0000} - {slot, 1'b0}) + {8'd0, sym_l} + 12'd1;     // 14*slot + l + 1
    wire [30:0] c_init = {8'd0, c_v, 10'd0, 1'b1};
    kbnn_gold_seq u_gold (.clk(clk), .rst(rst), .load(g_load), .c_init(c_init), .advance(g_adv), .ready(g_ready), .bits(g_bits));

    // mapper (driven combinationally from the issue logic; its output register is pipeline stage 1)
    wire m_v; wire [1:0] m_mod; wire [5:0] m_bits; wire signed [15:0] m_re, m_im;
    kbnn_qam_map u_map (.clk(clk), .in_valid(m_v), .mod(m_mod), .bits(m_bits), .out_valid(), .out_re(m_re), .out_im(m_im));
    wire [2:0] nbits = (mod == 2'd0) ? 3'd2 : (mod == 2'd1) ? 3'd4 : 3'd6;

    localparam [2:0] S_INIT = 3'd0, S_IDLE = 3'd1, S_USED = 3'd3, S_PRE = 3'd4, S_FIN = 3'd7;
    reg [2:0] state;
    reg [LOGN-1:0] u, ku;              // used-subcarrier index and its subcarrier k (N-HALF+u, then u-HALF+1)
    reg [3:0] u12;                     // u mod 12
    reg [LOGN:0] k;                    // one extra bit: the init pass covers both grid buffers (2N)
    // pilot classes of the symbol (docs/TDD.md section 2), registered with sym_go; sy = the sync symbol
    reg [3:0] pm; reg sy;
    wire [1:0] per_m1 = rs ? 2'd1 : 2'd3;
    function [3:0] pm_of; input [3:0] l;
        reg [1:0] a; integer c;
        begin
            for (c = 0; c < 4; c = c + 1) begin
                a = (l[1:0] - c[1:0]) & per_m1;
                pm_of[c] = (({2'b00, a} > l) ? l[1:0] : a) == 2'd0;
            end
        end
    endfunction
    wire on_comb = (u12 == 4'd0) || (u12 == 4'd3) || (u12 == 4'd6) || (u12 == 4'd9);
    wire [1:0] u_cls = (u12 < 4'd3) ? 2'd0 : (u12 < 4'd6) ? 2'd1 : (u12 < 4'd9) ? 2'd2 : 2'd3;
    wire is_pilot = !sy && on_comb && pm[u_cls];
    wire sy_tone = (u < HALF) ? !u[0] : u[0];          // sync symbol: even subcarrier k
    // resource mask: group g = u / 78 kept as a counter (gcnt = u mod 78) and the mask index (sym_l-1)*8 + g as a
    // register, so the per-RE lookup is one 104:1 select (same bit as kbnn_re_mask(sym_l, u) on the RX side)
    // the mask bit and the band bit of the current group are registered when midx changes (the 104:1 select would otherwise feed
    // re_issue and its clock enables directly: -0.46 ns in the full build 2026-10-28)
    reg [6:0] gcnt, midx; reg g_in, mask_ok;
    function mask_at; input [6:0] mi; begin mask_at = ((mi < 7'd104) ? re_mask[mi] : 1'b1) & band[mi[2:0]]; end endfunction
    wire [6:0] midx0 = {sym_l - 4'd1, 3'b000}, midx1 = midx + 1'b1;

    // coded-bit ring (see header): rw0 = bits 0..63, rw1 = bits 64..127; rp = read pointer / 2
    reg [63:0] rw0, rw1; reg wh; reg [5:0] rp; reg [7:0] bcnt; reg req_pending;
    wire bits_ok = (bcnt >= {5'd0, nbits});
    assign ring_bits = bcnt;
    wire [63:0] r_even, r_odd;         // ring bits by parity: r_even[j] = ring[2j], r_odd[j] = ring[2j+1]
    genvar gi;
    generate for (gi = 0; gi < 32; gi = gi + 1) begin : g_de
        assign r_even[gi] = rw0[2*gi];      assign r_odd[gi] = rw0[2*gi+1];
        assign r_even[32+gi] = rw1[2*gi];   assign r_odd[32+gi] = rw1[2*gi+1];
    end endgenerate
    reg  [5:0] rp1, rp2;               // rp + 1, rp + 2 kept as registers (off the issue path)
    wire [5:0] pick = {r_odd[rp2], r_even[rp2], r_odd[rp1], r_even[rp1], r_odd[rp], r_even[rp]};

    // issue logic (S_USED): the RE at u is consumed this cycle when it is a pilot, masked, or its bits are here
    wire re_issue = (state == S_USED) && (sy || is_pilot || !mask_ok || bits_ok);
    wire consume  = re_issue && !sy && !is_pilot && mask_ok;
    assign m_v    = re_issue && !sy && (is_pilot || mask_ok);
    assign m_mod  = is_pilot ? 2'd0 : mod;
    assign m_bits = is_pilot ? {4'd0, g_bits} : pick;
    // the Gold generator advances in the same cycle a used subcarrier is consumed (and once in S_PRE)
    assign g_adv = (state == S_PRE && g_ready && !g_load) || re_issue;

    // two-stage write pipeline: stage 1 = {w1_*} (+ the mapper output register), stage 2 = grid_* outputs
    localparam [1:0] W_ZERO = 2'd0, W_MAP = 2'd1, W_SYNC = 2'd2;
    // Fixed central carriers on symbol 0, independent of the payload band.
    // Each even Gold pilot is the phase reference for the next odd tone.
    // Transmit body MSB first then CRC-8 (poly 07); lower amplitude on odd
    // tones preserves the repeated-half sync detector.
    // An addressed header appends eight source bits before its CRC.
    reg addressed;
    wire boot_k = ku >= N-52 || (ku >= 2 && ku <= (addressed ? 69 : 53));
    wire boot_crc_k = ku < N/2 && ku >= (addressed ? 54 : 38);
    wire boot_tone = (bootstrap === 1'b1) && sy && boot_k;
    reg [51:0] boot_shift;
    reg [7:0] boot_crc;
    reg [1:0] boot_ref;
    wire boot_bit = boot_crc_k ? boot_crc[7] : boot_shift[51];
    always @(posedge clk) begin
        if (sym_go && frame_sym0) begin
            addressed <= (|boot_source) === 1'b1;
            boot_shift <= {boot_body[43:40], (|boot_source) === 1'b1, boot_body[38:0], boot_source};
            boot_crc <= 8'd0;
        end
        else if (re_issue && boot_tone) begin
            if (!ku[0]) boot_ref <= g_bits;
            else begin
                boot_shift <= {boot_shift[50:0],1'b0};
                boot_crc <= {boot_crc[6:0],1'b0} ^ ((!boot_crc_k && (boot_crc[7]^boot_bit)) ? 8'h07 : 8'd0);
            end
        end
    end
    reg w1_v; reg [LOGN-1:0] w1_k; reg [1:0] w1_sel; reg [1:0] w1_sb; reg w1_buf;
    assign init_busy = (state == S_INIT);

    always @(posedge clk) begin
        grid_done <= 1'b0; sym_done <= 1'b0; g_load <= 1'b0; word_req <= 1'b0; w1_v <= 1'b0;
        if (rst) begin
            state <= S_INIT; busy <= 1'b1; u <= 0; u12 <= 4'd0; ku <= 0; k <= 0;
            bcnt <= 8'd0; rp <= 6'd0; rp1 <= 6'd1; rp2 <= 6'd2; wh <= 1'b0; req_pending <= 1'b0; grid_we <= 1'b0;
            gcnt <= 7'd0; midx <= 7'd0; g_in <= 1'b0; mask_ok <= 1'b0;
        end else begin
            // ring refill: one request outstanding, issued while data REs are being built and a half is free
            if (word_valid) begin
                if (wh) rw1 <= word_data; else rw0 <= word_data;
                wh <= ~wh; req_pending <= 1'b0;
            end
            if (!req_pending && !word_valid && bcnt <= 8'd64 && !sy && (state == S_USED || state == S_PRE)) begin
                word_req <= 1'b1; req_pending <= 1'b1;
            end
            bcnt <= bcnt + (word_valid ? 8'd64 : 8'd0) - (consume ? {5'd0, nbits} : 8'd0);
            if (consume) begin rp <= rp + {4'd0, nbits[2:1]}; rp1 <= rp1 + {4'd0, nbits[2:1]}; rp2 <= rp2 + {4'd0, nbits[2:1]}; end
            // stage 2: grid write
            grid_we <= w1_v; grid_k <= w1_k; init_sel <= w1_buf;
            case (w1_sel)
                W_MAP:   begin grid_re <= m_re; grid_im <= m_im; end
                2'd3:    begin grid_re <= w1_sb[0] ? -16'sd4096 : 16'sd4096; grid_im <= w1_sb[1] ? -16'sd4096 : 16'sd4096; end
                W_SYNC:  begin grid_re <= w1_sb[0] ? -16'sd8192 : 16'sd8192; grid_im <= w1_sb[1] ? -16'sd8192 : 16'sd8192; end
                default: begin grid_re <= 16'sd0; grid_im <= 16'sd0; end
            endcase

            case (state)
            // zero every subcarrier of both grid buffers once (unused subcarriers are never written again)
            S_INIT: begin
                w1_v <= 1'b1; w1_k <= k[LOGN-1:0]; w1_sel <= W_ZERO; w1_buf <= k[LOGN];
                if (k == 2*N - 1) begin state <= S_IDLE; busy <= 1'b0; end     // no symbol-done pulse for the init pass
                k <= k + 1'b1;
            end
            S_IDLE: if (sym_go) begin
                busy <= 1'b1; k <= 0; u <= 0; u12 <= 4'd0; ku <= N - HALF; gcnt <= 7'd0; midx <= midx0; g_in <= band[midx0[2:0]]; mask_ok <= mask_at(midx0);
                sy <= frame_sym0; pm <= pm_of(sym_l);
                g_load <= 1'b1; state <= S_PRE;
                if (flush_bits) begin bcnt <= 8'd0; rp <= 6'd0; rp1 <= 6'd1; rp2 <= 6'd2; wh <= 1'b0; req_pending <= 1'b0; end   // the framer restarts a block here
            end

            // prefetch: one combinational advance so the bits of u = 0 are valid in the first S_USED cycle
            S_PRE: if (g_ready && !g_load) state <= S_USED;
            S_USED: if (re_issue) begin
                w1_v <= 1'b1; w1_k <= ku; w1_sb <= boot_tone && ku[0] ? boot_ref ^ {2{boot_bit}} : g_bits;
                w1_sel <= boot_tone ? (ku[0] ? 2'd3 : W_SYNC) : sy ? ((sy_tone && g_in) ? W_SYNC : W_ZERO) : ((is_pilot && g_in) || mask_ok) ? W_MAP : W_ZERO;
                u <= u + 1'b1; u12 <= (u12 == 4'd11) ? 4'd0 : u12 + 1'b1;
                ku <= (u == HALF - 1) ? 1 : ku + 1'b1;
                if (gcnt == 7'd77) begin gcnt <= 7'd0; midx <= midx1; g_in <= band[midx1[2:0]]; mask_ok <= mask_at(midx1); end else gcnt <= gcnt + 1'b1;
                if (u == USED - 1) state <= S_FIN;
            end
            S_FIN: begin
                // wait for the write pipeline to drain, then report
                if (!w1_v && !grid_we) begin
                    grid_done <= 1'b1; sym_done <= 1'b1; busy <= 1'b0; state <= S_IDLE;
                end
            end
            default: state <= S_IDLE;
            endcase
        end
    end
endmodule
