// kbnn_tx_framer: payload bytes -> CRC-8 segments -> LDPC code blocks -> rate-matched coded bits.
//
// Segment = header byte (bit0: 1 = idle filler) + 78 payload bytes + CRC-8 (poly 0x07) = 80 bytes = 640 bits
// = one BG2 Z=64 info block.
// The encoder outputs 3200 coded bits (columns 2..51); the first E bits are emitted (E = 64*e_blocks,
// register, 320..3200) as a bit stream to the mapper. When no payload is available the framer sends
// idle segments (0xFF filler bytes with a valid CRC) so the air interface never stalls.
// `frame_sync` restarts the stream at a code-block boundary: the block that was being sent is resent from
// its first word (the receiver drops the partial copy at the end of a frame).
// 2026-10-28 (afdd): the grid builder buffers up to two words (kbnn_tx_grid bit ring) and flushes them at the frame boundary, so a
// block whose last word had been read here but not yet placed into the frame was lost (counted as sent, never complete on air; a
// frame boundary inside the last 128 bits of a block: no standard MCS of the full band, but one block per frame in many narrow
// control-band MCS). Three coded-block buffers now: a finished block P stays stored until the grid has requested word 1 of the next
// block (then all of P is in the frame); at frame_sync the grid reports its unconsumed bits (ring_bits) and P is resent first
// (not counted again) when some of them belong to P (ring_bits > 64 x words of the next block already read). Unchanged stream
// whenever no block was cut that way.
//
// Repetition (rep_l2 = log2 R, R = 1 / 2 / 4; docs/TDD.md section 10): every frame's coded words are sent R times in R consecutive
// frames. Frame r = 0 of a group is built from the framer as usual and its words recorded (up to 256 words = 16384 coded bits per
// frame); frames r = 1 .. R-1 replay the recording word for word (the grid requests the same words in the same order: every frame
// starts with an empty bit ring), the framer itself is frozen meanwhile and gets the frame boundary only at the group's end.
// 2026-10-24 (opt): the 80-byte segment buffer is gone. Bytes are packed straight into the encoder's 64-bit
// info word (byte b at bits [8*(b%8) +: 8], MSB first within the byte) and every completed word is handed
// to the encoder at once (its in_ready stays high for the whole 10-word load), so a segment needs one
// 64-bit register instead of 640 flops plus eight 80:1 byte muxes. The stream content is unchanged.
`timescale 1ns/1ps
module kbnn_tx_framer #(
    parameter PROG_FILE = "rtl/ldpc/kbnn_ldpc_bg2_z64_prog.hex"
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        enable,
    input  wire        frame_sync,       // pulse: a new frame begins -> restart at a block boundary
    input  wire        bootstrap,
    output wire [5:0]  next_sequence, // next frame: group ID and phase
    input  wire [7:0]  ring_bits,        // with frame_sync: coded bits read from here but not placed into the frame (grid bit ring)
    input  wire [5:0]  e_blocks,         // transmitted coded bits = 64 * e_blocks (5..50)
    input  wire [1:0]  rep_l2,           // repetition R = 1 << rep_l2 (0..2), quasi-static
    // payload bytes (host -> modem)
    input  wire        byte_valid,
    input  wire [7:0]  byte_data,
    output wire        byte_ready,
    // coded bit stream to the grid builder, 64 bits per request (one word per word_req pulse)
    input  wire        word_req,
    output reg         word_valid,
    output wire [63:0] word_data,
    output reg         block_start,      // asserted with the first word of a code block
    output reg  [31:0] blocks_sent,
    output reg  [31:0] idle_blocks
);
    // ---------------------------------------------------------------- segment assembly
    localparam [1:0] S_FILL = 2'd0, S_CRC = 2'd3, S_ENC = 2'd1, S_WAIT = 2'd2;
    reg [1:0] seg_state;
    reg [6:0] seg_cnt;                   // byte index within the segment, 0..79
    reg       seg_idle;
    wire [7:0] crc8;
    reg        crc_clear, crc_in_valid; reg [7:0] crc_byte;
    kbnn_crc #(.W(8), .POLY(8'h07), .INIT(8'h00)) u_crc (.clk(clk), .clear(crc_clear), .in_valid(crc_in_valid), .in_byte(crc_byte), .crc(crc8));

    // ---------------------------------------------------------------- encoder
    reg         enc_in_valid; reg [63:0] enc_in_block;
    wire        enc_in_ready, enc_out_valid, enc_out_last, enc_busy; wire [63:0] enc_out_block;
    wire [5:0] e_words = (e_blocks < 6'd5) ? 6'd5 : (e_blocks > 6'd50) ? 6'd50 : e_blocks;
    kbnn_ldpc_enc #(.PROG_FILE(PROG_FILE)) u_enc (.clk(clk), .rst(rst), .in_valid(enc_in_valid), .in_block(enc_in_block), .n_out(e_words), .in_ready(enc_in_ready),
                         .out_valid(enc_out_valid), .out_last(enc_out_last), .out_block(enc_out_block), .busy(enc_busy));
    // coded block buffers: 3 x 50 x 64-bit words (block RAM), written and read in rotation 0, 1, 2
    reg [63:0] cb_mem [0:191];
    reg [1:0]  cb_wsel, cb_rsel;
    reg [2:0]  cb_full;                  // per buffer
    reg [5:0]  cb_wcnt;
    reg        p_pend, p_resend;         // p_pend: the last finished block (buffer p_buf) may still be partly in the grid's ring
    reg [1:0]  p_buf;
    function [1:0] inc3; input [1:0] b; begin inc3 = (b == 2'd2) ? 2'd0 : b + 2'd1; end endfunction

    // ---------------------------------------------------------------- repetition: replay recording
    reg [63:0] rp_mem [0:255];
    `include "kbnn_rep_scramble.vh"
    reg [6:0] rp_scrambler;
    reg [63:0] rp_mask;
    wire [70:0] rp_whitening=kbnn_rep_word(rp_scrambler);
    reg [7:0]  rp_wa, rp_ra; reg [1:0] rp_r; reg rec_q;
    wire [1:0] rp_last = (rep_l2 == 2'd2) ? 2'd3 : (rep_l2 == 2'd1) ? 2'd1 : 2'd0;
    wire       rp_play = (rp_r != 2'd0);                 // this frame replays the group's first frame
    reg first_group;
    reg [3:0] group_id;
    wire       rp_grp_end = (rp_r == rp_last) || ((bootstrap === 1'b1) && first_group);
    wire [1:0] following_phase = rp_grp_end ? 2'd0 : rp_r + 1'b1;
    wire [3:0] following_id = (rp_grp_end && !first_group) ? group_id + 1'b1 : group_id;
    assign next_sequence = {following_id, following_phase};
    always @(posedge clk) begin
        if (rst) begin first_group <= 1'b1; group_id <= 0; end
        else if (frame_sync) begin first_group <= 1'b0; group_id <= following_id; end
    end
    //           // the frame boundary now ends the group
    // ---------------------------------------------------------------- word reader
    reg [5:0]  rd_word;
    reg        rd_active, req_q;         // req_q: a word request waiting for the next block
    // each memory has its own read register (the word's address is set in the request clock) and the output is muxed after them: one
    // register fed by both memories kept either from block RAM (both went to LUTRAM, +770 LUT)
    reg [63:0] cb_q, rp_q; reg wd_rp;
    always @(posedge clk) begin cb_q <= cb_mem[{cb_rsel, rd_word}]; rp_q <= rp_mem[rp_ra]; end
    assign word_data = wd_rp ? (rp_q ^ rp_mask) : cb_q;
    // a segment byte may be taken while the encoder is idle (loading) and the buffer its output lands in is free;
    // a byte presented with byte_valid is taken in the same cycle byte_ready is high (standard valid/ready)
    wire fill_ok = enable && !cb_full[cb_wsel] && enc_in_ready && !enc_busy;
    assign byte_ready = (seg_state == S_FILL) && fill_ok && (seg_cnt != 7'd0) && !seg_idle;
    // byte to pack this cycle (header / payload / idle filler)
    wire       put_v = (seg_state == S_FILL) && fill_ok &&
                       ((seg_cnt == 7'd0) ? (byte_valid || idle_fill) : (seg_idle || byte_valid));
    wire [7:0] put_b = (seg_cnt == 7'd0) ? {7'd0, ~byte_valid} : seg_idle ? 8'hFF : byte_data;
    always @(posedge clk) begin
        crc_clear <= 1'b0; crc_in_valid <= 1'b0; enc_in_valid <= 1'b0;
        block_start <= 1'b0;
        if (rst) begin
            seg_state <= S_FILL; seg_cnt <= 7'd0; seg_idle <= 1'b0;
            cb_wsel <= 2'd0; cb_rsel <= 2'd0; cb_full <= 3'b000; cb_wcnt <= 6'd0; p_pend <= 1'b0; p_resend <= 1'b0; p_buf <= 2'd0;
            rd_word <= 6'd0; rd_active <= 1'b0; req_q <= 1'b0; blocks_sent <= 32'd0; idle_blocks <= 32'd0; word_valid <= 1'b0;
            crc_clear <= 1'b1; rp_r <= 2'd0; rp_wa <= 8'd0; rp_ra <= 8'd0; rec_q <= 1'b0;
            rp_scrambler <= 7'd0; rp_mask <= 64'd0;
        end else begin
            // ---- segment: pack 79 bytes (or idle filler) into info words, append the CRC, feed the encoder
            case (seg_state)
            S_FILL: if (put_v) begin
                enc_in_block[seg_cnt[2:0]*8 +: 8] <= rev8(put_b);
                crc_in_valid <= 1'b1; crc_byte <= put_b;
                if (seg_cnt[2:0] == 3'd7) enc_in_valid <= 1'b1;       // info word complete -> encoder takes it next cycle
                if (seg_cnt == 7'd0) seg_idle <= ~byte_valid;         // header byte decides data/idle for the whole segment
                if (seg_cnt == 7'd78) seg_state <= S_CRC;
                seg_cnt <= seg_cnt + 1'b1;
            end
            S_CRC: seg_state <= S_ENC;              // the CRC register absorbs the last byte this cycle
            S_ENC: begin
                // CRC byte available one cycle after the last byte: it completes the 10th info word
                enc_in_block[63:56] <= rev8(crc8); enc_in_valid <= 1'b1;
                if (seg_idle) idle_blocks <= idle_blocks + 1'b1;
                seg_state <= S_WAIT;
            end
            S_WAIT: begin                           // the encoder takes the last word now and raises busy
                seg_state <= S_FILL; seg_cnt <= 7'd0; crc_clear <= 1'b1;
            end
            endcase
            // ---- collect the coded block
            if (enc_out_valid) begin
                cb_mem[{cb_wsel, cb_wcnt}] <= enc_out_block;
                if (enc_out_last) begin cb_full[cb_wsel] <= 1'b1; cb_wsel <= inc3(cb_wsel); cb_wcnt <= 6'd0; end
                else cb_wcnt <= cb_wcnt + 1'b1;
            end
            // ---- word reader (a request that arrives between blocks is held in req_q)
            word_valid <= 1'b0; rec_q <= 1'b0;
            if (frame_sync) rp_scrambler <= kbnn_rep_seed(rp_grp_end ? 2'd0 : rp_r + 1'b1);
            if (rec_q && rp_wa != 8'hFF) begin rp_mem[rp_wa] <= word_data; rp_wa <= rp_wa + 1'b1; end   // record frame r = 0
            if (word_req && !rp_play) req_q <= 1'b1;
            if (frame_sync && !rp_grp_end) begin
                rp_r <= rp_r + 1'b1; rp_ra <= 8'd0;                  // next frame of the group: replay
            end else if (frame_sync) begin
                rp_r <= 2'd0; rp_wa <= 8'd0;
                // a block cut by the frame boundary is resent from its first word in the new frame
                // (the receiver drops the partial copy), so no payload is lost at frame boundaries;
                // the previous block too when some of its bits were still in the grid's ring
                rd_active <= 1'b0; rd_word <= 6'd0;
                if (p_pend) begin
                    p_pend <= 1'b0;
                    if ({1'b0, ring_bits} > {(rd_active ? rd_word : 6'd0), 6'd0}) begin cb_rsel <= p_buf; p_resend <= 1'b1; end
                    else cb_full[p_buf] <= 1'b0;
                end
            end else if (rp_play) begin
                if (word_req) begin
                    word_valid <= 1'b1; wd_rp <= 1'b1; rp_ra <= rp_ra + 1'b1;
                    rp_mask <= rp_whitening[63:0]; rp_scrambler <= rp_whitening[70:64];
                end
            end else if (!rd_active) begin
                if (cb_full[cb_rsel]) begin rd_active <= 1'b1; rd_word <= 6'd0; end
            end else if (req_q || word_req) begin
                req_q <= 1'b0;
                word_valid <= 1'b1; wd_rp <= 1'b0; rec_q <= (rep_l2 != 2'd0);
                block_start <= (rd_word == 6'd0);
                if (rd_word == 6'd1 && p_pend) begin cb_full[p_buf] <= 1'b0; p_pend <= 1'b0; end   // word 1 requested: the previous block is complete
                if (rd_word == e_words - 1) begin
                    rd_active <= 1'b0; cb_rsel <= inc3(cb_rsel); p_pend <= 1'b1; p_buf <= cb_rsel; p_resend <= 1'b0;
                    if (!p_resend) blocks_sent <= blocks_sent + 1'b1;
                end else rd_word <= rd_word + 1'b1;
            end
        end
    end
    // idle filling is allowed when the read side is about to starve: no unread block buffered, or only the one being read and the
    // reader past half of it (the previous block kept for a resend does not count)
    wire [2:0] cb_unread = cb_full & ~((p_pend ? 3'b001 : 3'b000) << p_buf);
    wire [1:0] n_unread = {1'b0, cb_unread[0]} + {1'b0, cb_unread[1]} + {1'b0, cb_unread[2]};
    wire idle_fill = (n_unread == 2'd0) || (n_unread == 2'd1 && rd_active && rd_word > (e_words >> 1));
    function [7:0] rev8; input [7:0] b; integer k; begin for (k = 0; k < 8; k = k + 1) rev8[k] = b[7-k]; end endfunction
endmodule
