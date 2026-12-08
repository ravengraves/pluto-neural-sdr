// kbnn_rx_deframer: LLR stream of data REs -> code blocks -> LDPC decode -> CRC-8 check -> payload bytes.
//
// Data REs arrive (bursty, one per clock) with `nbits` LLRs each, packed LSB-first in llr_in
// ({b5..b0}, LLR_W bits each, b0 = first transmitted bit). They are queued in a RE FIFO and serialised
// at one LLR per clock into a lane-organised block buffer (block RAM of P-lane words, 50 x 64/P words per
// block, two blocks). A block is E = 64*e_blocks LLRs; the remaining 3200-E are loaded as zero (punctured tail).
// `frame_sync` restarts at a block boundary (the partial block at the end of a frame is dropped).
// After decoding, the 640 info bits are read as 80 bytes (MSB first): byte 0 = header (bit0 idle),
// bytes 1..78 payload, byte 79 = CRC-8 over bytes 0..78. Good data segments emit 78 bytes.
//
// 2026-10-24 (opt):
//  * RE FIFO: the frame-sync marker lives in a 1024 x 1 distributed RAM beside the 1024 x 6*LLR_W block RAM
//    (a 37-bit word needed a third RAMB18 for one bit);
//  * lane buffer: P/8 block RAMs of 36 bits (8 lanes each as two 4-lane words per chunk) instead of P/4; a
//    chunk is read as two half words, one per cycle, still one chunk per two cycles into the decoder (the
//    first half is held in a P/2 x LLR_W register); the read is stall-safe (a chunk is re-read if the decoder
//    drops in_ready);
//  * the punctured-tail mask `l_base + i < E` is the same for all P lanes of a chunk: `lword < e_blocks`;
//  * `mask_ok` input: a data RE presented with mask_ok = 0 is dropped before the FIFO (per-RE resource mask,
//    see kbnn_re_mask); tie high for today's behaviour.
// Repetition (rep_l2 = log2 R > 0, docs/TDD.md section 10): the transmitter sends every frame's code blocks in R consecutive frames.
// LLR i of the frame (in arrival order, from the frame-sync marker) is summed into cmb[i] (8 bits, saturating; up to 8192 LLRs per
// frame); the frames r = 0 .. R-2 of a group are only accumulated, frame R-1 is decoded from sat(cmb[i] + llr) at the LLR width
// (chase combining). Two clocks per LLR (read, add / write). Group alignment is blind: after three groups in a row without a
// CRC-good (data or idle) block the phase slips by one frame.
`timescale 1ns/1ps
module kbnn_rx_deframer #(
    parameter integer LLR_W = 6,
    parameter integer P = 64,
    parameter EDGE_FILE = "rtl/ldpc/kbnn_ldpc_bg2_z64_edges.hex"
) (
    input wire bootstrap,
    input wire [1:0] frame_phase,
    input  wire               clk,
    input  wire               session_rst,
    input  wire               profile_flush,
    input  wire               frame_sync,
    input  wire [5:0]         e_blocks,
    input  wire [1:0]         mod,
    input  wire [4:0]         max_iter,
    input  wire [1:0]         rep_l2,           // repetition R = 1 << rep_l2, quasi-static
    input  wire               llr_valid,
    input  wire [6*LLR_W-1:0] llr_in,
    input  wire               mask_ok,          // 0: this data RE is masked (carries no coded bits) -> dropped
    output reg                byte_valid,
    output reg  [7:0]         byte_data,
    output reg  [31:0]        blocks_ok,
    output reg  [31:0]        blocks_bad,
    output reg  [31:0]        blocks_idle,
    output reg  [4:0]         last_iters,
    output reg                fifo_overflow
);
    // Acquisition discards partial blocks. Only a receiver session reset clears telemetry.
    wire rst = session_rst || profile_flush;
    localparam integer S = 64 / P;
    wire [2:0] nbits = (mod == 2'd0) ? 3'd2 : (mod == 2'd1) ? 3'd4 : 3'd6;
    wire [11:0] e_llr = {e_blocks, 6'd0};

    // ---------------------------------------------------------------- RE FIFO (sync, 1024 deep)
    reg [6*LLR_W-1:0] refifo [0:1023];    // LLRs (block RAM)
    reg               resync [0:1023];    // frame-sync marker (distributed RAM)
    reg [10:0] fw, fr;
    wire fifo_empty = (fw == fr);
    wire fifo_full  = (fw[9:0] == fr[9:0]) && (fw[10] != fr[10]);
    wire push = (llr_valid && mask_ok) || frame_sync;
    always @(posedge clk) begin
        if (rst) begin fw <= 0; fifo_overflow <= 1'b0; end
        else begin
            if (push && !fifo_full) begin
                refifo[fw[9:0]] <= frame_sync ? {{(6*LLR_W-2){1'b0}},frame_phase} : llr_in; resync[fw[9:0]] <= frame_sync; fw <= fw + 1'b1;
            end
            if (push && fifo_full) fifo_overflow <= 1'b1;
        end
    end

    // ---------------------------------------------------------------- serialiser -> lane buffer
    // P/8 block RAMs of 36 bits (four 9-bit byte lanes with byte-write enables -> one RAMB18 each). Lane L of a
    // chunk lives in RAM L[LPB-1:3], word half L[2], byte lane L[1:0]; word address = {chunk address, half} where
    // chunk address (block*50 + w)*S + chunk holds LLR indices 64*w + chunk*P .. +P-1 of block word w (two blocks).
    localparam integer LPB = (P == 64) ? 6 : (P == 32) ? 5 : 4;     // log2(P)
    localparam integer LBD = 100 * S;                               // chunk addresses (both blocks)
    localparam integer LBA = $clog2(LBD);
    localparam integer NR  = P / 8;                                 // lane RAMs
    localparam integer HLW = (P / 2) * LLR_W;                       // held first half of a chunk
    reg        wsel; reg [1:0] bfull;
    reg [1:0]  bnz;                       // per buffer: any nonzero LLR seen (an all-zero block decodes to the valid all-zero codeword)
    reg [11:0] wpos;                      // LLR index within the block
    reg [2:0]  sbit;                      // LLR index within the current RE
    reg        re_active; reg [6*LLR_W:0] re_cur;
    wire [5:0]  w_lane = wpos[5:0];
    wire [6:0]  w_word = wpos[11:6] + (wsel ? 7'd50 : 7'd0);
    integer i;
    reg lane_we; reg [LPB-1:0] lane_wsel_l; reg [LBA-1:0] lane_waddr; reg [LLR_W-1:0] lane_wdata;
    reg [LBA:0] lane_raddr;               // word address (chunk address, half)
    wire [NR*36-1:0] lane_q;
    genvar gq;
    generate for (gq = 0; gq < NR; gq = gq + 1) begin : g_lb
        (* ram_style = "block" *) reg [35:0] mem [0:2*LBD-1];
        reg [35:0] q;
        integer bl;
        always @(posedge clk) begin
            for (bl = 0; bl < 4; bl = bl + 1)
                if (lane_we && lane_wsel_l[LPB-1:3] == gq && lane_wsel_l[1:0] == bl)
                    mem[{lane_waddr, lane_wsel_l[2]}][bl*9 +: 9] <= {{(9-LLR_W){1'b0}}, lane_wdata};
            q <= mem[lane_raddr];
        end
        assign lane_q[gq*36 +: 36] = q;
    end endgenerate
    localparam integer SW_ = (S <= 1) ? 0 : $clog2(S) - 1;
    wire [SW_:0]   w_chunk = w_lane >> LPB;                                   // chunk index of the lane (unused for S = 1)
    wire [LBA-1:0] w_addr = (S == 1) ? w_word : {w_word, w_chunk};            // (word, chunk)
    // ---- repetition combining
    (* ram_style = "block" *) reg signed [7:0] cmb [0:8191];
    `include "kbnn_rep_scramble.vh"
    reg [6:0] rep_scrambler;
    reg [12:0] fpos; reg [1:0] rr; reg [1:0] c_ph; reg signed [7:0] cq, c_reg; reg [1:0] g_miss; reg g_ok, g_okp;
    wire       rep_on = (rep_l2 != 2'd0);
    wire [1:0] rr_last = (rep_l2 == 2'd2) ? 2'd3 : 2'd1;
    wire       rr_dec = !rep_on || (rr == rr_last);                 // this frame is decoded
    wire signed [LLR_W-1:0] llr_raw = re_cur[sbit*LLR_W +: LLR_W];
    localparam signed [LLR_W-1:0] LMIN = -(1 << (LLR_W-1));
    wire signed [LLR_W-1:0] llr_cur = rep_on && rep_scrambler[6] ?
        ((llr_raw == LMIN) ? ((1 << (LLR_W-1))-1) : -llr_raw) : llr_raw;
    wire signed [8:0] c_sum = $signed({cq[7], cq}) + $signed({{(9-LLR_W){llr_cur[LLR_W-1]}}, llr_cur});
    wire signed [7:0] c_new = (rr == 2'd0) ? {{(8-LLR_W){llr_cur[LLR_W-1]}}, llr_cur} :
                              (c_sum > 9'sd127) ? 8'sd127 : (c_sum < -9'sd127) ? -8'sd127 : c_sum[7:0];
    localparam integer LMAX = (1 << (LLR_W - 1)) - 1;
    wire signed [LLR_W-1:0] c_out = (c_reg > LMAX) ? LMAX[LLR_W-1:0] : (c_reg < -LMAX) ? -LMAX[LLR_W-1:0] : c_reg[LLR_W-1:0];
    wire [LLR_W-1:0] l_wr = rep_on ? c_out : llr_cur;
    // one LLR: without repetition every cycle; with it three (c_ph 0: read cmb[fpos], 1: combine into c_reg, 2: write; the registered
    // sum keeps the BRAM -> sum -> saturation -> lane write path out of one clock: -2.2 ns at 100 MHz) -- an accumulate-only frame never waits
    wire l_go = re_active && !re_cur[6*LLR_W] && (rr_dec ? !bfull[wsel] : 1'b1) && (!rep_on || c_ph == 2'd2);
    always @(posedge clk) begin
        lane_we <= 1'b0;
        if (rst) begin fr <= 0; wsel <= 1'b0; bfull <= 2'b00; bnz <= 2'b00; wpos <= 12'd0; sbit <= 3'd0; re_active <= 1'b0;
                       fpos <= 13'd0; rr <= 2'd0; c_ph <= 2'd0; g_miss <= 2'd0; g_okp <= 1'b0; rep_scrambler <= 7'd0; end
        else begin
            if (dec_loaded) bfull[rsel_q] <= 1'b0;
            if (g_ok) g_okp <= 1'b1;
            if (!re_active) begin
                if (!fifo_empty) begin re_cur <= {resync[fr[9:0]], refifo[fr[9:0]]}; fr <= fr + 1'b1; re_active <= 1'b1; sbit <= 3'd0; end
            end else if (re_cur[6*LLR_W]) begin
                wpos <= 12'd0; re_active <= 1'b0; fpos <= 13'd0; c_ph <= 2'd0;   // frame sync marker: restart at a block boundary
                // repetition phase; the group decoded one group ago has finished: no good block in three groups -> slip one frame
                if (bootstrap === 1'b1) begin
                    rr <= re_cur[1:0]; rep_scrambler <= kbnn_rep_seed(re_cur[1:0]);
                    g_miss <= 0;
                end else if (rep_on && rr == rr_last) begin
                    g_okp <= 1'b0; g_miss <= g_okp ? 2'd0 : (g_miss == 2'd3) ? 2'd3 : g_miss + 1'b1;
                    if (!g_okp && g_miss == 2'd2) begin
                        g_miss <= 2'd0; rep_scrambler <= kbnn_rep_seed(rr_last);
                    end else begin rr <= 2'd0; rep_scrambler <= 7'd0; end
                end else if (rep_on) begin
                    rr <= rr + 1'b1; rep_scrambler <= kbnn_rep_seed(rr + 1'b1);
                end
            end else if (rep_on && c_ph == 2'd0) begin
                cq <= cmb[fpos]; c_ph <= 2'd1;
            end else if (rep_on && c_ph == 2'd1) begin
                c_reg <= c_new; c_ph <= 2'd2;
            end else if (l_go) begin
                rep_scrambler <= {rep_scrambler[5:0],rep_scrambler[6]^rep_scrambler[5]};
                c_ph <= 2'd0;
                if (rep_on && !rr_dec && fpos != 13'h1FFF) cmb[fpos] <= c_reg;
                if (fpos != 13'h1FFF) fpos <= fpos + 1'b1;
                if (rr_dec) begin
                    lane_we <= 1'b1; lane_wsel_l <= w_lane[LPB-1:0]; lane_waddr <= w_addr; lane_wdata <= l_wr;
                    bnz[wsel] <= ((wpos == 12'd0) ? 1'b0 : bnz[wsel]) | (l_wr != {LLR_W{1'b0}});
                    if (wpos == e_llr - 1) begin bfull[wsel] <= 1'b1; wsel <= ~wsel; wpos <= 12'd0; end
                    else wpos <= wpos + 1'b1;
                end
                if (sbit == nbits - 1) re_active <= 1'b0; else sbit <= sbit + 1'b1;
            end
        end
    end

    // ---------------------------------------------------------------- decoder + load
    reg         dec_in_valid; reg [P*LLR_W-1:0] dec_in_llr; wire dec_in_ready;
    reg         dec_start; wire dec_busy, dec_done, dec_conv; wire [4:0] dec_iters; wire dec_out_valid; wire [P-1:0] dec_out_bits;
    kbnn_ldpc_dec #(.Z(64), .P(P), .W(LLR_W), .EDGE_FILE(EDGE_FILE)) u_dec (
        .clk(clk), .rst(rst), .in_valid(dec_in_valid), .in_llr(dec_in_llr), .in_ready(dec_in_ready),
        .start(dec_start), .max_iter(max_iter), .n_layers((e_blocks > 6'd12) ? e_blocks - 6'd8 : 6'd4), .busy(dec_busy), .done(dec_done), .iters(dec_iters), .converged(dec_conv),
        .out_valid(dec_out_valid), .out_bits(dec_out_bits));
    localparam [2:0] D_IDLE = 3'd0, D_LOAD = 3'd1, D_RUN = 3'd2, D_CHECK = 3'd3, D_EMIT = 3'd4, D_START = 3'd5, D_CMP = 3'd6;
    reg [2:0] dstate;
    reg        rsel, rsel_q, dec_loaded;
    reg        decoded_has_energy;  // travels with the decoder after the input buffer is released
    reg [1:0]  l_ph;                      // lane read phase
    reg [5:0]  lword;                     // 0..49 block word being loaded
    reg [SW_:0] lchunk;
    reg [HLW-1:0] hold;                   // first half of the chunk (lanes 8r+0..3 of every RAM r)
    // chunk lanes from the two half words: lane i = 8r + 4h + b
    wire [P*LLR_W-1:0] chunk_llr;
    genvar gl;
    generate for (gl = 0; gl < P; gl = gl + 1) begin : g_cl
        if (gl % 8 < 4) begin : g_h0
            assign chunk_llr[gl*LLR_W +: LLR_W] = hold[((gl/8)*4 + gl%4)*LLR_W +: LLR_W];
        end else begin : g_h1
            assign chunk_llr[gl*LLR_W +: LLR_W] = lane_q[(gl/8)*36 + (gl%4)*9 +: LLR_W];
        end
    end endgenerate
    // hard decisions: 640 bits in a small RAM of HW-bit words (P-bit decoder outputs collected into words
    // for P < 32) instead of a 640-bit register; bytes are read one cycle ahead of their use
    localparam integer HW = (P >= 32) ? P : 32;
    localparam integer HAW = (HW == 64) ? 4 : 5;            // word address bits (10 or 20 words)
    localparam integer HBW = (HW == 64) ? 3 : 2;            // byte-in-word bits
    reg [HW-1:0] hram [0:(640/HW)-1];
    reg [31:0] hcol;                                        // collector for P = 16
    reg [5:0]  ob;
    reg [HW-1:0] hq; reg [6:0] hidx_q; reg h_rv, h_emit_q;  // read pipeline: data, byte index, valid, emit/check tag
    reg [7:0]  hdr_byte, crc_exp;
    reg        any_one;                                      // any decoded bit set (the all-zero block is rejected: noise decodes to it)
    reg [6:0]  ecnt, ccnt;
    reg crc_clear, crc_v; reg [7:0] crc_byte; wire [7:0] crc8;
    kbnn_crc #(.W(8), .POLY(8'h07), .INIT(8'h00)) u_crc (.clk(clk), .clear(crc_clear), .in_valid(crc_v), .in_byte(crc_byte), .crc(crc8));
    function [7:0] rev8; input [7:0] v; integer b; begin for (b = 0; b < 8; b = b + 1) rev8[7-b] = v[b]; end endfunction
    wire [7:0] hbyte = rev8(hq[hidx_q[HBW-1:0]*8 +: 8]);  // segment byte idx = bits [idx*8 .. idx*8+7], MSB first
    wire [6:0] h_ridx = (dstate == D_CHECK) ? ccnt : ecnt;
    wire       h_rd   = (dstate == D_CHECK && ccnt <= 7'd79) || (dstate == D_EMIT && ecnt <= 7'd78);
    always @(posedge clk) begin
        hq <= hram[h_ridx[6:HBW]]; hidx_q <= h_ridx; h_rv <= h_rd && !rst; h_emit_q <= (dstate == D_EMIT);
    end
    // LLR indices 64*lword .. 64*lword+63 are below E = 64*e_blocks exactly when lword < e_blocks (punctured tail -> 0)
    wire l_keep = ({1'b0, lword} < {1'b0, e_blocks});

    always @(posedge clk) begin
        dec_in_valid <= 1'b0; dec_start <= 1'b0; dec_loaded <= 1'b0; byte_valid <= 1'b0; crc_clear <= 1'b0; crc_v <= 1'b0; g_ok <= 1'b0;
        if (rst) begin
            dstate <= D_IDLE; rsel <= 1'b0; lword <= 0; lchunk <= 0; l_ph <= 2'd0; last_iters <= 0; ob <= 0;
            if (session_rst) begin blocks_ok <= 0; blocks_bad <= 0; blocks_idle <= 0; end
        end else begin
            case (dstate)
            D_IDLE: if (bfull[rsel] && dec_in_ready) begin
                dstate <= D_LOAD; lword <= 0; lchunk <= 0; l_ph <= 2'd0; lane_raddr <= rsel ? LBD : 0;   // half 0 of the first chunk
            end
            D_LOAD: begin
                // one lane read per cycle: h0(a), h1(a), h0(a+1), h1(a+1) ...; q shows a read one cycle after issue
                case (l_ph)
                2'd0: begin lane_raddr <= lane_raddr + 1'b1; l_ph <= 2'd1; end                   // h0 in flight, issue h1
                2'd1: begin hold <= half0(lane_q); lane_raddr <= lane_raddr + 1'b1; l_ph <= 2'd2; end   // q = h0; issue next h0
                2'd2: begin                                                                      // q = h1
                    if (dec_in_ready) begin
                        dec_in_llr <= l_keep ? chunk_llr : {P*LLR_W{1'b0}};
                        dec_in_valid <= 1'b1;
                        lane_raddr <= lane_raddr + 1'b1; l_ph <= 2'd1;                           // issue next h1
                        if (lchunk == S - 1) begin
                            lchunk <= 0;
                            if (lword == 6'd49) begin dstate <= D_START; dec_loaded <= 1'b1; rsel_q <= rsel; decoded_has_energy <= bnz[rsel]; rsel <= ~rsel; end
                            lword <= lword + 1'b1;
                        end else lchunk <= lchunk + 1'b1;
                    end else begin lane_raddr <= lane_raddr - 1'b1; l_ph <= 2'd3; end            // stall: re-read h1
                end
                default: begin lane_raddr <= lane_raddr + 1'b1; l_ph <= 2'd2; end                // (q = next h0, ignored)
                endcase
            end
            D_START: if (!dec_busy && !dec_in_ready) begin dec_start <= 1'b1; dstate <= D_RUN; ob <= 0; end
            D_RUN: begin
                if (dec_out_valid) begin
                    if (P >= 32) hram[ob[HAW-1:0]] <= dec_out_bits;
                    else begin                                   // P = 16: two outputs per 32-bit word
                        hcol[15:0] <= dec_out_bits[15:0];
                        if (ob[0]) hram[ob[5:1]] <= {dec_out_bits[15:0], hcol[15:0]};
                    end
                    ob <= ob + 1'b1;
                end
                if (dec_done) begin dstate <= D_CHECK; ccnt <= 7'd0; crc_clear <= 1'b1; last_iters <= dec_iters; any_one <= 1'b0; end
            end
            D_CHECK: begin
                // reads of bytes 0..79 are issued one per cycle (h_rd); each byte arrives the next cycle
                if (ccnt <= 7'd79) ccnt <= ccnt + 1'b1;
                if (h_rv && !h_emit_q) begin
                    if (hidx_q < 7'd79) begin crc_v <= 1'b1; crc_byte <= hbyte; if (hbyte != 8'd0) any_one <= 1'b1; end
                    if (hidx_q == 7'd0) hdr_byte <= hbyte;
                    if (hidx_q == 7'd79) begin crc_exp <= hbyte; dstate <= D_CMP; end
                end
            end
            D_CMP: begin                                         // crc8 covers bytes 0..78 now
                if (crc8 != crc_exp || !decoded_has_energy || !any_one) begin blocks_bad <= blocks_bad + 1'b1; dstate <= D_IDLE; end   // CRC fail, no LLR energy, or the all-zero codeword
                else if (hdr_byte != 8'h00) begin blocks_idle <= blocks_idle + 1'b1; dstate <= D_IDLE; g_ok <= 1'b1; end
                else begin blocks_ok <= blocks_ok + 1'b1; dstate <= D_EMIT; ecnt <= 7'd1; g_ok <= 1'b1; end
            end
            D_EMIT: begin
                if (ecnt <= 7'd78) ecnt <= ecnt + 1'b1;
                if (h_rv && h_emit_q) begin
                    byte_valid <= 1'b1; byte_data <= hbyte;
                    if (hidx_q == 7'd78) dstate <= D_IDLE;
                end
            end
            default: dstate <= D_IDLE;
            endcase
        end
    end
    // lanes 8r+0..3 of every RAM word (LLR_W bits each) -> hold register layout (r*4 + b)
    function [HLW-1:0] half0; input [NR*36-1:0] qv; integer r, b;
        begin for (r = 0; r < NR; r = r + 1) for (b = 0; b < 4; b = b + 1) half0[(r*4+b)*LLR_W +: LLR_W] = qv[r*36 + b*9 +: LLR_W]; end
    endfunction
endmodule
