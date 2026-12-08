// kbnn_bnn_dec: BNN symbol-correction path around kbnn_bnn_dense — feature spec v3 / multi-head images
// (docs/BNN_DEC_INTERFACE.md section 8; the v1 layout of sections 2-5 is no longer supported, VERSION 0x0005_0000).
//
// Per equalised OFDM symbol (processing clock):
//   1. the equaliser output (data REs only: re, im, w) is written into a one-symbol delay buffer while the per-group
//      channel energies h2sum are accumulated from the equaliser's H stream;
//   2. after ce_done the 208 comb-table entries are copied through the equaliser's idle table read port into a local
//      buffer (`hold` keeps the equaliser from starting the next symbol, ~420 clocks) with the per-group maximum
//      magnitude tracked; then the 62 feature words of each group are written into the engine's AUX area
//      (0x220 + 63·g): 52 block-floating table words (t = sat16(entry), x = t << k with k = leading zeros of
//      max|t| as a 15-bit value), the exponent k, phase, drift, group, the SNR word from the noise estimator, the
//      modulation one-hot ×2 (section 8.2 final);
//   3. entry 3's W_BASE is patched to the head of the current modulation (576 + 128·mod) and the engine runs the
//      network once per group (entry 0's A_BASE patched per group); the raw dots (AUX 0x420..) and the head's
//      2-word affine (0x500 + 256·mod + 2n) are read back over the engine bus while the next group already runs,
//      y64 = clamp((dot·A16 + 64·B16) >>> 12), tanh ROM, cell table;
//   4. the symbol is replayed from the delay buffer with the correction of its cell added (saturating), pilots skipped;
//      frame-sync pulses are queued with the symbols so the deframer sees the original ordering.
// BNN_CTRL: [0] enable (0 = synchronous reset of the wrapper, the engine finishes its run; host owns the bus),
//   [1] zero delta, [11:8] modulation code: 0..2 = the image serves that modulation only, 0xF = all heads (image header
//   mod 255); bits [16:12] are ignored (the v1 table shift and the provisional feature mode are gone: one layout).
// Feature spec v4 (2026-10-28, TDD, docs/BNN_DEC_INTERFACE.md section 9): f53 and f60..f62 are the ages of the group's four comb classes
// under the pilot pattern rs with the sync TS (docs/TDD.md section 2), x = 2 age(c_j) - 3 with c_j = (2g + j) mod 4: f53 = j 0 (= the v3 phase word
// for comb4 without TS), f60 / f61 / f62 = j 1 / 2 / 3 (replacing the second copy of the modulation one-hot).
// Overrun (a symbol starts while the previous one is still in flight) drops that symbol's REs (counted).
`timescale 1ns/1ps
module kbnn_bnn_dec #(
    parameter integer USED   = 624,
    parameter integer GROUPS = 8,
    parameter TANH_FILE = "rtl/xnor/kbnn_tanh_q64.hex"
) (
    input  wire               clk,
    input  wire               rst,              // sequencer / buffers (modem core reset)
    input  wire               eng_rst,          // engine control reset (AXI reset only: the loaded image survives MODE changes)
    input  wire [31:0]        ctrl,             // BNN_CTRL (see header)
    input  wire [1:0]         cur_mod,
    input  wire               rs,               // RS density 0 comb4, 1 comb2 (quasi-static): feature v4 class ages
    output wire               active,           // enable && modulation served && a symbol captured since enable
    // host engine bus (valid while ctrl[0] = 0)
    input  wire               h_we,
    input  wire               h_re,
    input  wire [15:0]        h_addr,
    input  wire [31:0]        h_wdata,
    output wire [31:0]        h_rdata,
    output wire               h_rvalid,
    // equaliser side
    input  wire               ce_start,
    input  wire [7:0]         ce_sym,
    input  wire               ce_done,
    input  wire               ce_v,
    input  wire               ce_pilot,
    input  wire signed [15:0] ce_re,
    input  wire signed [15:0] ce_im,
    input  wire [15:0]        ce_w,
    input  wire signed [17:0] ce_h_re,          // equaliser channel estimate of the RE (s18; unused by the final v3 layout, kept on the port)
    input  wire signed [17:0] ce_h_im,
    input  wire               fs_in,
    output reg  [$clog2((USED + 2) / 3)-1:0] tb_addr,
    input  wire [35:0]        tb_data,          // {re, im} s18, sampled 4 clocks after tb_addr changes
    input  wire signed [15:0] drift,
    input  wire               table_filled,
    input  wire [31:0]        noise_acc,        // equaliser noise / signal accumulators (kbnn_chan_eq header)
    input  wire [31:0]        sig_acc,
    output wire               hold,
    // corrected stream (data REs only)
    output reg                out_v,
    output reg  [15:0]        out_u,
    output reg  signed [15:0] out_re,
    output reg  signed [15:0] out_im,
    output reg  [15:0]        out_w,
    output reg  [7:0]         out_sym,
    output reg                fs_out,
    output wire               drained,
    output wire [31:0]        status
);
    localparam integer NCOMB = (USED + 2) / 3;
    localparam integer CAW   = $clog2(NCOMB);
    localparam integer GSC   = USED / GROUPS;         // 78 subcarriers per group
    localparam integer GCOMB = NCOMB / GROUPS;        // 26 combs per group
    localparam integer NFEAT = 2 * GCOMB + 11;        // 63 feature words per group
    localparam integer FEAT_BASE = 16'h0220, OUT_BASE = 16'h0420, AFF_BASE = 16'h0500;
    localparam integer PROG_ABASE = 16'h0004, PROG_WBASE3 = 16'h001B, HEAD_ROW0 = 576, HEAD_STRIDE = 128;
    localparam integer NOUT = 128;
    localparam integer ENTRY_LAT = 4;                 // tb_addr written -> tb_data sampled (chan_eq: h_raddr, h_q, h_rdata)

    wire ctrl_enable = ctrl[0];
    wire ctrl_zero   = ctrl[1];
    wire [3:0] ctrl_mod = ctrl[11:8];
    wire srst = rst | ~ctrl_enable;
    reg  owned;
    wire mod_served = (ctrl_mod == 4'hF) ? (cur_mod != 2'd3) : (ctrl_mod == {2'b00, cur_mod});
    wire cfg_active = ctrl_enable && mod_served;
    assign active = cfg_active & owned;

    // ------------------------------------------------------------------ declarations
    localparam [1:0] B_FREE = 2'd0, B_FILL = 2'd1, B_NET = 2'd2, B_READY = 2'd3;
    reg [1:0]  bstate;
    reg        filling, drop;
    reg [7:0]  bsym;
    reg [1:0]  bmod;                     // modulation of the buffered symbol (head select)
    reg        bfilled;
    reg signed [15:0] bdrift;
    reg [31:0] bnoise, bsig;
    reg [6:0]  wre; reg [2:0] wgrp;
    reg [7:0]  overruns, symbols_done;
    reg [1:0]  q_type [0:7]; reg [2:0] qw, qr;
    reg        q_pop, replay_done, net_done, done_lat;
    // sequencer
    localparam [3:0] S_IDLE = 4'd0, S_CAPT = 4'd1, S_CAPW = 4'd2, S_CAPS = 4'd3, S_PATCHW = 4'd4, S_PATCH = 4'd5,
                     S_START = 4'd6, S_WAIT = 4'd7, S_READ = 4'd8, S_FLUSH = 4'd9;
    reg [3:0]  st;
    reg        s_we, s_re; reg [15:0] s_addr; reg [31:0] s_wdata;
    reg [2:0]  grp, rgrp_rd;
    reg [CAW-1:0] m_issue, m_wr;
    reg        ph, issue_more, rd_pending;
    reg [ENTRY_LAT-1:0] tagd;
    reg [35:0] hword; reg hv1;
    reg [15:0] gmax [0:GROUPS-1];        // per-group max |t| of the s16-saturated table words (|-32768| = 32768)
    reg [2:0]  mg; reg [4:0] mj;         // group / comb of the entry being stored in pass A
    reg        mx_v, mx_last; reg [2:0] mx_g; reg [15:0] mx_m, gcur;   // max pipeline: stage 1 (mag of the entry), running max
    reg signed [15:0] tsh_re, tsh_im;    // shifted table words of the buffered entry (pass B pipeline stage)
    reg [5:0]  l_sig, l_noise; reg signed [15:0] snr_r;
    reg signed [15:0] hs_re, hs_im;      // s16-saturated entry (pass A stage)
    reg [4:0]  wtim;
    reg [6:0]  n_rd; reg [1:0] rphase;
    // pass B (feature writes)
    reg [2:0]  cg;                       // group being written
    reg [4:0]  cj;                       // read address: comb within the group (runs two edges ahead of the writes)
    reg        cph;                      // address phase (a new entry address every second clock)
    reg [2:0]  wd;                       // address tags delayed: wd[1] -> write re, wd[2] -> write im
    reg [5:0]  wc;                       // table words written in the group (0..51)
    reg [3:0]  cs;                       // scalar word index 0..9
    reg [3:0]  kexp_r;                   // block exponent of the group (0..15)
    reg [35:0] tq;                       // table buffer read data
    reg [15:0] fa;                       // AUX address of the word being written
    // finaliser
    reg [1:0]  fphase; reg [6:0] fn;
    reg signed [15:0] f_dot, f_a; reg f_v; reg [6:0] f_n; reg [2:0] f_g;
    reg signed [31:0] p_prod, p_b; reg p_v; reg [6:0] p_n; reg [2:0] p_g;
    reg signed [32:0] acc; reg a_v; reg [6:0] a_n; reg [2:0] a_g;
    reg [9:0]  y_idx; reg y_v; reg [6:0] y_n; reg [2:0] y_g;
    wire signed [15:0] rom_q; reg r_v; reg [6:0] r_n; reg [2:0] r_g;
    reg signed [15:0] d_i;
    // delay buffer / table / replay
    reg [9:0]  wcnt, rcnt;
    reg [31:0] dq_iq; reg [15:0] dq_w;
    reg [31:0] t_q;
    localparam [1:0] E_IDLE = 2'd0, E_GAP = 2'd1, E_REPLAY = 2'd2, E_DRAIN = 2'd3;
    reg [1:0]  est; reg [4:0] egap;
    reg [15:0] ru; reg [3:0] ru12; reg [6:0] rre; reg [2:0] rgrp_e;
    reg x1_v, x2_v, x3_v; reg [15:0] x1_u, x2_u, x3_u; reg [2:0] x1_g;
    reg signed [15:0] x2_re, x2_im, x3_re, x3_im; reg [15:0] x2_w, x3_w; reg [8:0] x2_cell;

    // ------------------------------------------------------------------ engine + bus mux
    wire        e_we = ctrl_enable ? s_we : h_we;
    wire        e_re = ctrl_enable ? s_re : h_re;
    wire [15:0] e_addr = ctrl_enable ? s_addr : h_addr;
    wire [31:0] e_wdata = ctrl_enable ? s_wdata : h_wdata;
    wire [31:0] e_rdata; wire e_rvalid, e_busy, e_done;
    assign h_rdata = e_rdata;
    assign h_rvalid = e_rvalid & ~ctrl_enable;
    kbnn_bnn_dense #(.VW(256), .L(4), .WDEPTH(1024), .XDEPTH(2048), .IN_OFF(FEAT_BASE), .NFEAT(1024)) u_eng (
        .clk(clk), .rst(eng_rst), .bus_we(e_we), .bus_re(e_re), .bus_addr(e_addr), .bus_wdata(e_wdata),
        .bus_rdata(e_rdata), .bus_rvalid(e_rvalid), .in_valid(1'b0), .in_feat_idx(10'd0), .in_value(16'd0),
        .busy(e_busy), .done_pulse(e_done));

    // ------------------------------------------------------------------ delay buffer (one symbol, data REs) + table buffer
    (* ram_style = "block" *) reg [31:0] dbuf_iq [0:1023];
    (* ram_style = "block" *) reg [15:0] dbuf_w  [0:1023];
    (* ram_style = "block" *) reg [35:0] tbuf [0:255];
    wire dbuf_we = ce_v & ~ce_pilot & filling & ~drop;
    wire [CAW-1:0] tb_raddr = {cg, 4'd0} + {cg, 3'd0} + {cg, 1'b0} + cj;     // 26*cg + cj = 16g + 8g + 2g + j
    always @(posedge clk) begin
        if (dbuf_we) begin dbuf_iq[wcnt] <= {ce_re, ce_im}; dbuf_w[wcnt] <= ce_w; end
        dq_iq <= dbuf_iq[rcnt];
        dq_w  <= dbuf_w[rcnt];
        if (hv1) tbuf[m_wr] <= {4'd0, sat16(hword[35:18]), sat16(hword[17:0])};
        tq <= tbuf[tb_raddr];
    end

    // ------------------------------------------------------------------ buffer state, h2 sums, event queue
    wire       q_empty = (qw == qr);
    always @(posedge clk) begin
        if (srst) begin
            bstate <= B_FREE; filling <= 1'b0; drop <= 1'b0; wcnt <= 10'd0; overruns <= 8'd0; symbols_done <= 8'd0;
            qw <= 3'd0; qr <= 3'd0; wre <= 7'd0; wgrp <= 3'd0; bsym <= 8'd0; bfilled <= 1'b0; bdrift <= 16'sd0;
            owned <= 1'b0; bmod <= 2'd0; bnoise <= 32'd0; bsig <= 32'd0;
        end else begin
            if (ce_start) begin
                if (cfg_active && bstate == B_FREE) begin
                    bstate <= B_FILL; filling <= 1'b1; drop <= 1'b0; wcnt <= 10'd0; bsym <= ce_sym; bfilled <= table_filled;
                    wre <= 7'd0; wgrp <= 3'd0; owned <= 1'b1; bmod <= cur_mod;
                    q_type[qw] <= 2'd1; qw <= qw + 1'b1;
                end else begin
                    drop <= 1'b1;                                    // inactive, or the previous symbol is still in flight
                    if (active) overruns <= overruns + 1'b1;
                end
            end
            if (fs_in && active) begin q_type[qw] <= 2'd2; qw <= qw + 1'b1; end
            if (ce_v && filling && !drop) begin
                if (!ce_pilot) wcnt <= wcnt + 1'b1;
                if (wre == GSC - 1) begin wre <= 7'd0; wgrp <= wgrp + 1'b1; end else wre <= wre + 1'b1;
            end
            if (ce_done) begin
                drop <= 1'b0;
                if (filling) begin filling <= 1'b0; bstate <= B_NET; bdrift <= drift; bnoise <= noise_acc; bsig <= sig_acc; end
            end
            if (net_done) begin bstate <= B_READY; symbols_done <= symbols_done + 1'b1; end
            if (replay_done) bstate <= B_FREE;
            if (q_pop) qr <= qr + 1'b1;
        end
    end
    assign hold = active & (ce_done | ((bstate == B_NET) & (st == S_IDLE | st == S_CAPT)));

    // ------------------------------------------------------------------ feature arithmetic
    function [15:0] mag16; input signed [15:0] v; begin mag16 = v[15] ? (16'd0 - v) : v; end endfunction   // |-32768| = 32768
    function [15:0] max16; input [15:0] a, b; begin max16 = (a > b) ? a : b; end endfunction
    // block exponent (section 8.2): 0 if mx >= 16384, 15 if mx == 0, else 14 - floor(log2 mx)
    function [3:0] kexp; input [15:0] m;
        integer b; reg found;
        begin
            kexp = 4'd15; found = 0;
            for (b = 15; b >= 0; b = b - 1)
                if (!found && m[b]) begin found = 1; kexp = (b >= 14) ? 4'd0 : 4'd14 - b; end
        end
    endfunction
    function signed [15:0] blk_sh; input signed [15:0] x; input [3:0] k;     // x << k (no overflow by construction)
        reg signed [31:0] t;
        begin t = $signed({{16{x[15]}}, x}) <<< k; blk_sh = t[15:0]; end
    endfunction
    function signed [15:0] sat16; input signed [17:0] v;
        begin sat16 = (v > 18'sd32767) ? 16'sd32767 : (v < -18'sd32768) ? -16'sd32768 : v[15:0]; end
    endfunction
    function [5:0] ilog2p1; input [31:0] v;          // floor(log2(v + 1))
        reg [32:0] w; integer b; reg found;
        begin
            w = {1'b0, v} + 33'd1; ilog2p1 = 6'd0; found = 0;
            for (b = 32; b >= 0; b = b - 1)
                if (!found && w[b]) begin found = 1; ilog2p1 = b; end
        end
    endfunction
    always @(posedge clk) begin                      // SNR word, pipelined (the encoders are 33-bit priority chains)
        l_sig <= ilog2p1(bsig); l_noise <= ilog2p1(bnoise);
        snr_r <= $signed({10'd0, l_sig}) - $signed({10'd0, l_noise});
        tsh_re <= blk_sh($signed(tq[31:16]), kexp_r); tsh_im <= blk_sh($signed(tq[15:0]), kexp_r);
        hs_re <= sat16(hword[35:18]); hs_im <= sat16(hword[17:0]);
    end
    wire signed [15:0] snr_word = (snr_r > 16'sd31) ? 16'sd31 : (snr_r < -16'sd16) ? -16'sd16 : snr_r;
    // class ages of symbol bsym (docs/TDD.md section 2): age (l - c) mod P, limited to l (sync TS)
    wire [1:0] per_m1 = rs ? 2'd1 : 2'd3;
    function signed [15:0] age_word; input [1:0] j;
        reg [1:0] c, a;
        begin
            c = {cg[0], 1'b0} + j;                                         // class of comb j of the group: (26 g + j) mod 4
            a = (bsym[1:0] - c) & per_m1;
            if ({2'b00, a} > bsym[3:0]) a = bsym[1:0];
            age_word = {{13{1'b0}}, a, 1'b0} - 16'sd3;                     // 2 age - 3
        end
    endfunction
    wire signed [15:0] group_word = {{12{1'b0}}, cg, 1'b0} - 16'sd7;       // 2g - 7
    function signed [15:0] onehot; input [1:0] m; input [1:0] which;
        begin onehot = (m == which) ? 16'sd1 : -16'sd1; end
    endfunction
    reg signed [15:0] scalar_word;
    always @(*) begin
        case (cs)
        4'd0: scalar_word = {12'd0, kexp_r};          // f52 exponent
        4'd1: scalar_word = age_word(2'd0);           // f53 (v3: phase word)
        4'd2: scalar_word = bdrift;                   // f54
        4'd3: scalar_word = group_word;               // f55
        4'd4: scalar_word = snr_word;                 // f56
        4'd5: scalar_word = onehot(bmod, 2'd0);       // f57..59
        4'd6: scalar_word = onehot(bmod, 2'd1);
        4'd7: scalar_word = onehot(bmod, 2'd2);
        4'd8: scalar_word = age_word(2'd1);           // f60..62 (v4; v3: the second modulation one-hot)
        4'd9: scalar_word = age_word(2'd2);
        default: scalar_word = age_word(2'd3);
        endcase
    end

    // ------------------------------------------------------------------ sequencer: capture (two passes), run, read outputs
    integer gi;
    always @(posedge clk) begin
        s_we <= 1'b0; s_re <= 1'b0; net_done <= 1'b0; hv1 <= 1'b0;
        if (srst) begin
            st <= S_IDLE; grp <= 3'd0; tagd <= {ENTRY_LAT{1'b0}}; ph <= 1'b0; issue_more <= 1'b0; tb_addr <= {CAW{1'b0}};
            rgrp_rd <= 3'd0; rd_pending <= 1'b0; wtim <= 5'd0; done_lat <= 1'b0; m_wr <= {CAW{1'b0}}; m_issue <= {CAW{1'b0}};
            cg <= 3'd0; cj <= 5'd0; cph <= 1'b0; cs <= 4'd0; kexp_r <= 4'd0; fa <= 16'd0; wd <= 3'd0; wc <= 6'd0;
            mg <= 3'd0; mj <= 5'd0; mx_v <= 1'b0; mx_last <= 1'b0; mx_g <= 3'd0; mx_m <= 16'd0; gcur <= 16'd0;
        end else begin
            tagd <= {tagd[ENTRY_LAT-2:0], (st == S_CAPT) & ~ph & issue_more};
            if (e_done) done_lat <= 1'b1;               // sticky: the reads of the previous group may still be running
            // pass-A maximum, two stages behind the entry store: |re|,|im| -> running max of the group -> gmax at its end
            // (hs_* = sat16 of the entry latched with hv1, so the max stage runs one clock after the store)
            mx_v <= hv1; mx_last <= (mj == GCOMB - 1); mx_g <= mg;
            if (mx_v) begin
                if (mx_last) begin gmax[mx_g] <= max16(gcur, max16(mag16(hs_re), mag16(hs_im))); gcur <= 16'd0; end
                else gcur <= max16(gcur, max16(mag16(hs_re), mag16(hs_im)));
            end
            case (st)
            S_IDLE: begin
                // (bstate stays B_NET for the clock in which net_done is pulsed: do not re-trigger on it; after a
                // re-enable the engine may still be finishing the run that was abandoned: wait for it)
                if (bstate == B_NET && !net_done && !e_busy) begin
                    st <= S_CAPT; m_issue <= {CAW{1'b0}}; m_wr <= {CAW{1'b0}}; ph <= 1'b0; issue_more <= 1'b1; grp <= 3'd0;
                    mg <= 3'd0; mj <= 5'd0; gcur <= 16'd0;
                end
            end
            // pass A: copy the 208 table entries (one read issued every 2 clocks), track the per-group maximum
            S_CAPT: begin
                ph <= ~ph;
                if (!ph && issue_more) begin
                    tb_addr <= m_issue;
                    if (m_issue == NCOMB - 1) issue_more <= 1'b0; else m_issue <= m_issue + 1'b1;
                end
                if (tagd[ENTRY_LAT-1]) begin hword <= tb_data; hv1 <= 1'b1; end
                if (hv1) begin                                  // tbuf[m_wr] <= hword (memory block above)
                    if (mj == GCOMB - 1) begin mj <= 5'd0; mg <= mg + 1'b1; end else mj <= mj + 1'b1;
                    if (m_wr == NCOMB - 1) begin
                        st <= S_CAPW; cg <= 3'd0; cj <= 5'd0; cph <= 1'b0; fa <= FEAT_BASE; wtim <= 5'd0; wc <= 6'd0; wd <= 3'd0;
                    end else m_wr <= m_wr + 1'b1;
                end
            end
            // pass B: 52 table words per group from tbuf. tq follows tb_raddr (26 cg + cj) one clock later: the re word of
            // entry cj is written with cph = 0 and cj advanced in the same clock, the im word of the same entry one clock
            // later (tq still holds it: the new address only lands after that), so one entry per two clocks
            // pass B: entry cj is read on the tag edge (even phase) and once more on the next edge; tq lands one edge
            // after each read, the shifted words (tsh_*) one more; the re word is written 2 edges and the im word 3 edges
            // after the tag, when tsh_* holds that entry
            S_CAPW: begin
                // prologue: wtim 0-1 wait for gmax (two stages behind the last store), 2 computes kexp_r
                if (wtim < 5'd3) begin
                    wtim <= wtim + 1'b1;
                    if (wtim == 5'd2) kexp_r <= kexp(gmax[cg]);
                end else begin
                    cph <= ~cph;
                    // even phase: tag entry cj (tq <= tbuf[cj] at this edge); odd phase: advance the address, so every
                    // entry is read on two consecutive edges and tsh_* holds it for the re and the im write
                    if (cph && cj != GCOMB) cj <= cj + 1'b1;
                    wd <= {wd[1:0], ~cph & (cj != GCOMB)};
                    if (wd[1] | wd[2]) begin
                        s_we <= 1'b1; s_addr <= 16'h1000 + fa; fa <= fa + 16'd1; s_wdata <= wd[1] ? {16'd0, tsh_re} : {16'd0, tsh_im};
                        wc <= wc + 1'b1;
                        if (wc == 2 * GCOMB - 1) begin st <= S_CAPS; cs <= 4'd0; wd <= 3'd0; end
                    end
                end
            end
            // 10 scalar words per group
            S_CAPS: begin
                s_we <= 1'b1; s_addr <= 16'h1000 + fa; fa <= fa + 16'd1; s_wdata <= {{16{scalar_word[15]}}, scalar_word};
                if (cs == 4'd10) begin
                    if (cg == GROUPS - 1) begin st <= S_PATCHW; grp <= 3'd0; end
                    else begin cg <= cg + 1'b1; cj <= 5'd0; cph <= 1'b0; wtim <= 5'd0; wc <= 6'd0; wd <= 3'd0; st <= S_CAPW; end
                end else cs <= cs + 1'b1;
            end
            // once per symbol: entry 3's W_BASE <- head of the modulation
            S_PATCHW: begin
                s_we <= 1'b1; s_addr <= 16'h1000 + PROG_WBASE3; s_wdata <= HEAD_ROW0 + HEAD_STRIDE * bmod;
                st <= S_PATCH;
            end
            // entry 0's A_BASE <- feature block of `grp`, then start
            S_PATCH: begin
                s_we <= 1'b1; s_addr <= 16'h1000 + PROG_ABASE; s_wdata <= FEAT_BASE + NFEAT * grp;
                st <= S_START; wtim <= 5'd0;
            end
            S_START: begin
                wtim <= wtim + 1'b1;
                if (wtim == 5'd2) begin s_we <= 1'b1; s_addr <= 16'h0000; s_wdata <= 32'd1; done_lat <= 1'b0; end
                if (wtim == 5'd4) begin
                    if (rd_pending) begin st <= S_READ; rd_pending <= 1'b0; end else st <= S_WAIT;
                end
            end
            S_WAIT: begin
                if (done_lat) begin
                    done_lat <= 1'b0; rgrp_rd <= grp; n_rd <= 7'd0; rphase <= 2'd0;
                    if (grp != GROUPS - 1) begin
                        s_we <= 1'b1; s_addr <= 16'h1000 + PROG_ABASE; s_wdata <= FEAT_BASE + NFEAT * (grp + 1);
                        grp <= grp + 1'b1; st <= S_START; wtim <= 5'd0; rd_pending <= 1'b1;
                    end else st <= S_READ;
                end
            end
            // per output: dot, A16, B16 (pipelined bus reads, results assembled below)
            S_READ: begin
                s_re <= 1'b1;
                case (rphase)
                2'd0: begin s_addr <= 16'h1000 + OUT_BASE + {9'd0, n_rd}; rphase <= 2'd1; end
                2'd1: begin s_addr <= 16'h1000 + AFF_BASE + {6'd0, bmod, 8'd0} + {8'd0, n_rd, 1'b0}; rphase <= 2'd2; end
                default: begin
                    s_addr <= 16'h1000 + AFF_BASE + {6'd0, bmod, 8'd0} + {8'd0, n_rd, 1'b1}; rphase <= 2'd0;
                    if (n_rd == NOUT - 1) begin
                        if (rgrp_rd == GROUPS - 1) begin st <= S_FLUSH; wtim <= 5'd0; end else st <= S_WAIT;
                    end else n_rd <= n_rd + 1'b1;
                end
                endcase
            end
            S_FLUSH: begin
                wtim <= wtim + 1'b1;
                if (wtim == 5'd20) begin net_done <= 1'b1; st <= S_IDLE; end
            end
            default: st <= S_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------ finaliser: y = (dot*A16 + 64*B16) >> 12, tanh ROM, table
    always @(posedge clk) begin
        f_v <= 1'b0;
        if (srst || st == S_IDLE) begin fphase <= 2'd0; fn <= 7'd0; end
        else if (e_rvalid && ctrl_enable) begin
            case (fphase)
            2'd0: begin f_dot <= e_rdata[15:0]; fphase <= 2'd1; end
            2'd1: begin f_a <= e_rdata[15:0]; fphase <= 2'd2; end
            default: begin
                p_b <= $signed({{10{e_rdata[15]}}, e_rdata[15:0], 6'd0});     // 64 * B16
                f_v <= 1'b1; f_n <= fn; f_g <= rgrp_rd; fn <= fn + 1'b1; fphase <= 2'd0;
            end
            endcase
        end
    end
    // EXPERIMENTAL hardclip output; requires matching hardclip affine image.
    kbnn_plane_activation #(
        .MODE(1), .OUTPUT_SHIFT(4), .PER_MOD_SHIFT(1),
        .INPUT_SHIFT_M0(2'd1), .INPUT_SHIFT_M1(2'd2), .INPUT_SHIFT_M2(2'd0)
    ) u_activation (
        .clk(clk), .addr(y_idx), .delta(rom_q), .mod_code(bmod)
    );
    wire signed [32:0] acc_sh = acc >>> 12;
    always @(posedge clk) begin
        p_prod <= f_dot * f_a; p_v <= f_v & ~srst; p_n <= f_n; p_g <= f_g;
        acc <= p_prod + p_b; a_v <= p_v; a_n <= p_n; a_g <= p_g;
        y_idx <= (acc_sh > 33'sd511) ? 10'd1023 : (acc_sh < -33'sd512) ? 10'd0 : (acc_sh[9:0] + 10'd512);
        y_v <= a_v; y_n <= a_n; y_g <= a_g;
        r_v <= y_v; r_n <= y_n; r_g <= y_g;
        if (r_v && !r_n[0]) d_i <= rom_q;
    end
    (* ram_style = "block" *) reg [31:0] table_ram [0:511];
    wire       t_we = r_v & r_n[0];
    wire [8:0] t_wa = {r_g, r_n[6:1]};
    always @(posedge clk) begin
        if (t_we) table_ram[t_wa] <= {d_i, rom_q};
        t_q <= table_ram[x2_cell];
    end

    // ------------------------------------------------------------------ emitter: frame syncs and replay
    // pilot REs of symbol bsym under the pattern (docs/TDD.md section 2): a comb position u = 3m whose class (u / 3) mod 4 has age 0,
    wire [1:0] r_cls = (ru12 < 4'd3) ? 2'd0 : (ru12 < 4'd6) ? 2'd1 : (ru12 < 4'd9) ? 2'd2 : 2'd3;
    wire       r_comb = (ru12 == 4'd0) || (ru12 == 4'd3) || (ru12 == 4'd6) || (ru12 == 4'd9);
    wire [1:0] r_age_a = (bsym[1:0] - r_cls) & per_m1;
    wire       r_age0 = ({2'b00, r_age_a} > bsym[3:0]) ? (bsym[1:0] == 2'd0) : (r_age_a == 2'd0);
    wire r_is_pilot = r_comb && r_age0;
    function [2:0] qcell; input signed [15:0] v;
        begin
            qcell = (v >= 16'sd8602) ? 3'd7 : (v >= 16'sd5735) ? 3'd6 : (v >= 16'sd2868) ? 3'd5 : (v >= 16'sd0) ? 3'd4 :
                    (v >= -16'sd2867) ? 3'd3 : (v >= -16'sd5734) ? 3'd2 : (v >= -16'sd8601) ? 3'd1 : 3'd0;
        end
    endfunction
    function signed [15:0] sat_add; input signed [15:0] a, b;
        reg signed [16:0] s; begin s = a + b; sat_add = (s > 17'sd32767) ? 16'sd32767 : (s < -17'sd32768) ? -16'sd32768 : s[15:0]; end
    endfunction
    wire apply = ~ctrl_zero & bfilled;
    wire signed [15:0] d_re = apply ? $signed(t_q[31:16]) : 16'sd0;
    wire signed [15:0] d_im = apply ? $signed(t_q[15:0])  : 16'sd0;
    always @(posedge clk) begin
        q_pop <= 1'b0; replay_done <= 1'b0; fs_out <= 1'b0; out_v <= 1'b0; x1_v <= 1'b0;
        if (srst) begin est <= E_IDLE; rcnt <= 10'd0; x2_v <= 1'b0; x3_v <= 1'b0; egap <= 5'd0; end
        else begin
            case (est)
            E_IDLE: begin
                if (!q_empty) begin
                    if (q_type[qr] == 2'd2) begin fs_out <= 1'b1; q_pop <= 1'b1; est <= E_GAP; egap <= 5'd0; end
                    else if (bstate == B_READY) begin
                        est <= E_REPLAY; ru <= 16'd0; ru12 <= 4'd0; rre <= 7'd0; rgrp_e <= 3'd0; rcnt <= 10'd0;
                    end
                end
            end
            E_REPLAY: begin
                x1_v <= ~r_is_pilot; x1_u <= ru; x1_g <= rgrp_e;
                if (!r_is_pilot) rcnt <= rcnt + 1'b1;
                ru <= ru + 1'b1; ru12 <= (ru12 == 4'd11) ? 4'd0 : ru12 + 1'b1;
                if (rre == GSC - 1) begin rre <= 7'd0; rgrp_e <= rgrp_e + 1'b1; end else rre <= rre + 1'b1;
                if (ru == USED - 1) begin est <= E_DRAIN; egap <= 5'd0; end
            end
            E_DRAIN: begin
                egap <= egap + 1'b1;
                if (egap == 5'd8) begin replay_done <= 1'b1; q_pop <= 1'b1; est <= E_GAP; egap <= 5'd0; end
            end
            E_GAP: begin
                egap <= egap + 1'b1;
                if (egap == 5'd16) est <= E_IDLE;
            end
            default: est <= E_IDLE;
            endcase
            x2_v <= x1_v; x2_u <= x1_u; x2_re <= dq_iq[31:16]; x2_im <= dq_iq[15:0]; x2_w <= dq_w;
            x2_cell <= {x1_g, qcell(dq_iq[31:16]), qcell(dq_iq[15:0])};
            x3_v <= x2_v; x3_u <= x2_u; x3_re <= x2_re; x3_im <= x2_im; x3_w <= x2_w;
            out_v <= x3_v; out_u <= x3_u; out_w <= x3_w; out_sym <= bsym;
            out_re <= sat_add(x3_re, d_re); out_im <= sat_add(x3_im, d_im);
        end
    end
    assign drained = q_empty && bstate == B_FREE && st == S_IDLE && est == E_IDLE && !e_busy;
    assign status = {overruns, symbols_done, 5'd0, grp, st, 2'b00, (st != S_IDLE) | (est != E_IDLE), e_busy};
endmodule
