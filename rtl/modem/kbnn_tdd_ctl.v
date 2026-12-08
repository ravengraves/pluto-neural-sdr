// kbnn_tdd_ctl: TDD slot timing, frame release, ENSM pins and receive gating (docs/TDD.md sections 3 and 4). Sample domain.
//
// Superframe = P slots: slot 0 (the nr's) carries two frames back to back (28 symbols) + GS guard symbols, slots 1 .. P-1 one frame
// (14 symbols) + GS guard symbols. The position counter (slot, symbol in slot, sample in symbol) advances on `adv` (the DAC sample
// cadence, which runs in every ENSM state).
//   nr (role 1): the counter free-runs from enable; ue (role 2): it is set from the nr's slot-0 pair, recognised from the receiver's
//   frame-start events (rx_ev / rx_since_start): two detected starts exactly 14 symbols apart (+-SYM/4) exist only there (all other
//   frames are >= 14 + GS symbols apart, whoever sends them), so the second one is slot 0's second frame. The first such candidate
//   references the counter (position = slot 0 symbol 14 + the samples since the detected start); the ue transmits after a second one
//   within +-REF_TOL of the prediction; a candidate within +-REF_TOL re-references (sample-clock drift), others are counted and
//   ignored; after 8 superframes without a good candidate the reference is dropped (no transmission until the next one).
//   role 0: continuous (tx_run = 1, pins high, nothing gated).
// Frame release: for an own slot s (TXMASK[s]; slot 0 is the nr's) tx_run rises o = LAT + TA samples before the slot start (TA = ue
// timing advance; LAT = the fixed delay from tx_run to the DAC data register, so o = LAT puts the frame's first sample on the slot
// start) and stays high for exactly 14 symbols of `adv` (28 in slot 0); the frame is released only when the CP streamer holds it
// (tx_ready), else the slot is skipped (TDD_STAT counts it). TX window = [release - LEAD, frame end + TAIL]; with the next slot also
// own it bridges the guard.
// ENSM pins (FDD-independent pin control, docs/TDD.md section 4): ENABLE = RX chain, low during the TX window; TXNRX = TX window
// (role 0: both high). Both pins are held low for 64 samples after enable (the level mode needs an edge). When disabled ENABLE = 1
// and TXNRX = idle_tx: an idle board in pin mode keeps its RX on and its TX chain off (MODE 3 tone: on).
// Receive gating: rx_blank zeroes the receiver input during the TX window + RXTAIL x 4 samples, and (nr; referenced ue) outside the
// receive slots: slot s is open from SYM/2 before its start to SYM/2 before the next slot (RXMASK, 0 = the slots not in TXMASK);
// det_mute also holds the detector off for MUTE_TAIL samples after a blanking (end-of-blank edge).
// nr: ul_off = {valid, slot[4:0] of the nearest slot start, offset s16 samples (positive = late)} of the last received frame start.
// Burst tracking (docs/TDD.md section 3.4): once a peer's timing is known the receiver no longer detects its bursts. A tracked
// slot's frames are started by fw_start at their expected sample (ue: slot 0 symbols 0 and 14 of the referenced counter, i.e. where its
// detector saw them; nr: slot start + the slot's offset off_r[s], set from the first accepted frame of the slot), trk tells kbnn_rx_top
// that detector pulses in this slot are only measurements: tr_v / tr_err = a pulse within +-TW of the expected start and its offset.
// Each measurement moves the ue's counter (by -round(err / 4)) or the nr's slot offset (+round(err / 4)) and counts as a good
// reference; a tracked slot without a measurement for TRK_MISS + 1 superframes falls back to detection (ue: drops the reference).
// AGC timing (kbnn_agc, docs/TDD.md section 3.6): agc_tick at AGC_T0 samples into the last symbol before every slot (the nr: at least
// 128 samples after the end of a tracked slot's frame, off_r[slot], so that a late ue's frame tail is not stepped or blanked; counter valid;
// without it once per superframe), with the ending and the next slot's receive flags and table entries (nr: the slot, ue: 0), and the
// entry of a frame start (agc_ev_peer: the slot of the next possible start, as fw_start).
`timescale 1ns/1ps
module kbnn_tdd_ctl #(
    parameter integer SYM = 1096,                 // samples per OFDM symbol (N + CP)
    parameter integer NSYM_FRAME = 14,
    parameter integer LAT = 2,                    // tx_run rise -> first sample in the DAC data register (sim/tb/tb_tdd_link.v)
    parameter integer REF_TOL = 64,
    parameter integer MUTE_TAIL = 1000,
    parameter integer TRK_MISS = 31,
    parameter integer AGC_T0 = 400                // AGC guard tick: samples into the last symbol before a slot (after a frame's level window)
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        enable,                    // MODE 1 / 2
    input  wire [1:0]  role,
    input  wire [4:0]  p_m1,                      // P - 1
    input  wire [2:0]  gs,                        // guard symbols per slot (0 counts as 1)
    input  wire [31:0] txmask,
    input  wire [31:0] rxmask,
    input  wire signed [11:0] ta,
    input  wire [7:0]  lead, tail, rxtail,
    input  wire        idle_tx,                   // TXNRX while disabled (1 = TX chain on: the MODE 3 test tone)
    input  wire        adv,                       // DAC sample tick
    input  wire        rx_tick,                   // ADC sample tick (rx_since_start counts these)
    input  wire        rx_ev,                     // receiver frame start (accept / confirm), rx_since_start valid one clock later
    input  wire [31:0] rx_since_start,
    input  wire        tx_ready,
    input  wire        tr_v,                      // kbnn_rx_top: tracking measurement (a detector pulse near a tracked start)
    input  wire signed [11:0] tr_err,             //   its start - the expected start (samples, positive = late)
    output reg         tx_run,
    output reg         ensm_enable,
    output reg         ensm_txnrx,
    output wire        rx_blank,
    output wire        det_mute,
    output reg         fw_start,                  // tracked frame start: the next receiver input sample is a frame's first
    output wire        trk,                       // the current slot is tracked (detector pulses = measurements only)
    output wire [4:0]  peer,                      // CFO slot of kbnn_rx_top: nr the current slot (one ue each), ue 0 (the nr)
    output wire superframe_tick,
    input wire mask_wait, multi_peer,
    output wire mask_boundary,
    output wire [31:0] stat,
    output reg  [31:0] ul_off,
    output wire        agc_tick,
    output wire        agc_cur_rx, agc_nxt_rx,
    output wire [4:0]  agc_cur_peer, agc_nxt_peer, agc_ev_peer,
    output wire        agc_free
);
    localparam integer FRAME = NSYM_FRAME * SYM;
    localparam [4:0]   TM = TRK_MISS;
    wire        cont = (role == 2'd0);
    wire        is_nr = (role == 2'd1), is_ue = (role == 2'd2);
    wire [5:0]  gse = (gs == 3'd0) ? 6'd1 : {3'd0, gs};
    wire [5:0]  lm1_0 = 2 * NSYM_FRAME - 1 + gse, lm1_n = NSYM_FRAME - 1 + gse;   // last symbol of slot 0 / of the other slots
    wire [31:0] rxm = (rxmask != 32'd0) ? rxmask : ~txmask;
    // ---------------------------------------------------------------- superframe position
    reg [4:0]  slot; reg [5:0] ss; reg [10:0] sub;
    reg        run;                                // counter valid (nr: running, ue: referenced)
    reg        conf;                               // ue: referenced twice (transmits); nr: 1
    reg [31:0] ov;                                 // nr: slot offset known (tracked slot)
    wire       sym_end = (sub == SYM - 1);
    wire [5:0] lm1 = (slot == 5'd0) ? lm1_0 : lm1_n;
    wire       last_before = (ss == lm1);          // the symbol before a slot start
    wire [4:0] nslot = (slot == p_m1) ? 5'd0 : slot + 5'd1;
    wire multi_ue = is_ue && multi_peer === 1'b1;
    wire table_slot = is_nr || (multi_ue && conf && slot!=0);
    assign trk = run && enable && !cont && rxm[slot] && (table_slot ? ov[slot] : conf);
    assign peer = is_nr || (multi_ue && conf) ? slot : 5'd0;
    // tracking correction: round(err / 4), at most 8 samples per measurement
    wire signed [11:0] tr_r = (tr_err + 12'sd2) >>> 2;
    wire signed [4:0]  tr_d = (tr_r > 12'sd8) ? 5'sd8 : (tr_r < -12'sd8) ? -5'sd8 : tr_r[4:0];
    // ue: a measurement on the nr's frames moves the counter (the detected start is late by err -> the position is ahead by err);
    // applied away from the symbol edges (the pulse comes ~1 symbol + 80 samples after the start)
    wire       ue_adj = is_ue && trk && tr_v && (slot == 5'd0) && (tr_d != 5'sd0) && (sub >= 11'd16) && (sub < SYM - 16);
    reg        ref_set; reg [5:0] ref_ss; reg [10:0] ref_sub;   // ue: position from a reference
    always @(posedge clk) begin
        if (rst || !enable || cont) begin slot <= p_m1; ss <= lm1_n; sub <= SYM - 400; end   // nr: the first slot 0 starts 400 samples after enable
        else if (ref_set) begin slot <= 5'd0; ss <= ref_ss; sub <= ref_sub; end
        else if (ue_adj) sub <= sub - {{6{tr_d[4]}}, tr_d} + {10'd0, adv};
        else if (adv) begin
            if (!sym_end) sub <= sub + 1'b1;
            else begin
                sub <= 11'd0;
                if (ss != lm1) ss <= ss + 1'b1;
                else begin ss <= 6'd0; slot <= nslot; end
            end
        end
    end
    // ---------------------------------------------------------------- ue reference
    // rss = samples since the detected start, split into whole symbols + remainder (rss < 3 SYM; larger values are not used)
    reg ev_q; always @(posedge clk) ev_q <= rx_ev && enable;
    wire [11:0] rss = rx_since_start[11:0];                          // 3 SYM < 4096
    wire        rss_ok = (rx_since_start[31:12] == 20'd0) && (rss < 3 * SYM);
    wire        ge2 = (rss >= 2 * SYM), ge1 = (rss >= SYM);
    wire [1:0]  rs_sym = ge2 ? 2'd2 : ge1 ? 2'd1 : 2'd0;
    wire [11:0] rs_sub12 = rss - (ge2 ? 2 * SYM : ge1 ? SYM : 0);
    wire [10:0] rs_sub = rs_sub12[10:0];
    // distance counter (receive ticks): symbols (saturating at 31) and samples since the previous detected start
    reg [4:0] dp_sym; reg [10:0] dp_sub; reg dp_v;
    wire        bor = (dp_sub < rs_sub);
    wire [10:0] d_sub = bor ? dp_sub + SYM - rs_sub : dp_sub - rs_sub;
    wire [5:0]  d_sym = {1'b0, dp_sym} - {4'd0, rs_sym} - {5'd0, bor};
    localparam integer TOL = SYM / 4;
    wire        cand = dp_v && rss_ok && (((d_sym == NSYM_FRAME) && (d_sub < TOL)) || ((d_sym == NSYM_FRAME - 1) && (d_sub >= SYM - TOL)));
    // the candidate is slot 0's second frame: expected position slot 0, symbol 14 + rs_sym, sample rs_sub; prediction error +-1 symbol
    wire [5:0]  ex_ss = NSYM_FRAME + {4'd0, rs_sym};
    wire signed [12:0] perr = (slot == 5'd0 && ss == ex_ss) ? $signed({2'b00, sub}) - $signed({2'b00, rs_sub}) :
                              (slot == 5'd0 && ss == ex_ss + 6'd1) ? $signed({2'b00, sub}) + SYM - $signed({2'b00, rs_sub}) :
                              (slot == 5'd0 && ss + 6'd1 == ex_ss) ? $signed({2'b00, sub}) - SYM - $signed({2'b00, rs_sub}) : 13'sd4095;
    wire        pgood = (perr <= REF_TOL) && (perr >= -REF_TOL);
    reg [4:0] miss; reg [11:0] n_ign; reg [15:0] n_ref; reg [11:0] n_skip;
    // tracked ue: both slot-0 frames must be measured now and then. A counter one frame off (seen on air 2026-10-29: a reference on
    // a wrong pair; one frame of the pair measured every superframe, the other position decoding noise) measures only one of them:
    // TM superframes in a row with exactly one of the two measured drop the reference (re-acquisition)
    reg m_f0, m_f1; reg [4:0] pmiss;
    assign superframe_tick = sf_wrap;
    wire sf_wrap = adv && sym_end && ss == lm1 && slot == p_m1;                      // end of a superframe
    always @(posedge clk) begin
        ref_set <= 1'b0;
        if (rst || !enable || cont) begin
            dp_v <= 1'b0; dp_sym <= 5'd0; dp_sub <= 11'd0; run <= 1'b0; conf <= 1'b0; miss <= 5'd0; n_ign <= 12'd0; n_ref <= 16'd0;
            m_f0 <= 1'b0; m_f1 <= 1'b0; pmiss <= 5'd0;
        end else begin
            if (trk && tr_v && slot == 5'd0) begin if (ss < NSYM_FRAME) m_f0 <= 1'b1; else m_f1 <= 1'b1; end
            if (sf_wrap) begin
                m_f0 <= 1'b0; m_f1 <= 1'b0;
                pmiss <= (m_f0 && m_f1) || !conf ? 5'd0 : (m_f0 || m_f1) ? pmiss + 1'b1 : pmiss;
            end
            if (ev_q && rss_ok) begin
                dp_v <= 1'b1; dp_sym <= {3'd0, rs_sym}; dp_sub <= rs_sub;
            end else if (rx_tick) begin
                if (dp_sub != SYM - 1) dp_sub <= dp_sub + 1'b1;
                else begin dp_sub <= 11'd0; if (dp_sym != 5'd31) dp_sym <= dp_sym + 1'b1; end
            end
            if (is_nr) begin
                run <= 1'b1; conf <= 1'b1;
                if (sf_wrap) n_ref <= n_ref + 1'b1;
            end else if (trk && tr_v && slot == 5'd0) begin                     // tracked: a measurement on the nr's frames
                miss <= 5'd0; n_ref <= n_ref + 1'b1;
            end else if (ev_q && cand) begin
                // An unconfirmed reference is tentative: AGC settling can move the detector within the CP. Replace an
                // inconsistent tentative reference, then still require a second candidate within REF_TOL before transmitting.
                if (!run || !conf || pgood) begin
                    ref_set <= 1'b1; ref_ss <= ex_ss; ref_sub <= rs_sub;
                    conf <= run && pgood; run <= 1'b1; miss <= 5'd0; n_ref <= n_ref + 1'b1;
                end else if (n_ign != 12'hFFF) n_ign <= n_ign + 1'b1;
            end else if (sf_wrap && run && is_ue && pmiss == TM) begin
                run <= 1'b0; conf <= 1'b0; pmiss <= 5'd0;
            end else if (sf_wrap && run) begin
                miss <= miss + 1'b1;
                if (miss == (conf ? TM : 5'd7)) begin run <= 1'b0; conf <= 1'b0; end
            end
        end
    end
    // ---------------------------------------------------------------- frame release and TX window
    wire signed [12:0] o_s = LAT + (is_ue ? ta : 12'sd0);
    wire [10:0] o = (o_s < 1) ? 11'd1 : (o_s > SYM - 300) ? SYM - 300 : o_s[10:0];  // 1 .. SYM-300 (room for LEAD)
    wire        allow = run && conf && enable && !cont;
    wire        own_n = txmask[nslot] && (is_nr || nslot != 5'd0);
    wire        at_trig = adv && last_before && (sub == SYM - o);
    wire        at_lead = adv && last_before && (sub == SYM - o - {3'd0, lead});
    wire rx_nxt = rxm[nslot] && !(txmask[nslot] && allow);                    // the next slot is received
    reg [14:0] run_cnt; reg [4:0] cur_slot; reg lead_on, keep_on; reg [7:0] tail_cnt; reg [9:0] rxt_cnt; reg [9:0] mute_cnt; reg rx_open;
    wire own_after = txmask[(cur_slot == p_m1) ? 5'd0 : cur_slot + 5'd1] && (cur_slot != p_m1 || is_nr);
    wire txwin = lead_on | tx_run | keep_on | (tail_cnt != 8'd0);
    wire draining = mask_wait === 1'b1;
    // At the first sample of the last guard symbol, RX gating, RF lead and
    // trigger for the next slot have not yet been evaluated. Finish an
    // already armed burst, and cancel any bridge between consecutive slots.
    assign mask_boundary = !txwin && !ensm_txnrx &&
        (!run || (adv && last_before && sub==0));
    always @(posedge clk) begin
        if (rst || !enable) begin
            tx_run <= 1'b0; run_cnt <= 15'd0; lead_on <= 1'b0; keep_on <= 1'b0; tail_cnt <= 8'd0; n_skip <= 12'd0; cur_slot <= 5'd0;
        end else if (cont) tx_run <= 1'b1;
        else begin
            if (at_lead && allow && own_n && !txwin && !draining) lead_on <= 1'b1;
            if (at_trig && allow && own_n && (!draining || lead_on)) begin
                lead_on <= 1'b0; keep_on <= 1'b0;
                if (tx_ready && !tx_run) begin tx_run <= 1'b1; run_cnt <= (nslot == 5'd0) ? 2 * FRAME - 1 : FRAME - 1; cur_slot <= nslot; end
                else begin tail_cnt <= tail; if (n_skip != 12'hFFF) n_skip <= n_skip + 1'b1; end
            end else if (tx_run && adv) begin
                if (run_cnt != 15'd0) run_cnt <= run_cnt - 1'b1;
                else begin
                    tx_run <= 1'b0;
                    if (own_after && allow && !draining) keep_on <= 1'b1; else tail_cnt <= tail;
                end
            end else if (tail_cnt != 8'd0 && adv) tail_cnt <= tail_cnt - 1'b1;
            if (draining && keep_on) begin keep_on<=0; tail_cnt<=tail; end
            if (at_trig && lead_on && !own_n) begin lead_on<=0; tail_cnt<=tail; end
            if (!allow) begin lead_on <= 1'b0; keep_on <= 1'b0; end
        end
    end
    // ---------------------------------------------------------------- receive gating
    always @(posedge clk) begin
        if (rst || !enable || cont || !run) rx_open <= 1'b1;
        else if (adv && last_before && sub == SYM / 2) rx_open <= rx_nxt;
        if (rst || !enable) rxt_cnt <= 10'd0;
        else if (txwin) rxt_cnt <= {rxtail, 2'b00};
        else if (rxt_cnt != 10'd0 && rx_tick) rxt_cnt <= rxt_cnt - 1'b1;
        if (rst || !enable) mute_cnt <= 10'd0;
        else if (rx_blank) mute_cnt <= MUTE_TAIL;
        else if (mute_cnt != 10'd0 && rx_tick) mute_cnt <= mute_cnt - 1'b1;
    end
    assign rx_blank = !cont && enable && (txwin || rxt_cnt != 10'd0 || !rx_open);
    assign det_mute = rx_blank || mute_cnt != 10'd0;
    // ---------------------------------------------------------------- ENSM pins
    reg [6:0] init_cnt;
    always @(posedge clk) begin
        if (rst || !enable) begin init_cnt <= 7'd64; ensm_enable <= 1'b1; ensm_txnrx <= idle_tx; end
        else if (init_cnt != 7'd0) begin
            ensm_enable <= 1'b0; ensm_txnrx <= 1'b0;
            if (adv) init_cnt <= init_cnt - 1'b1;
        end else if (cont) begin ensm_enable <= 1'b1; ensm_txnrx <= 1'b1; end
        else begin ensm_enable <= !txwin; ensm_txnrx <= txwin; end
    end
    // ---------------------------------------------------------------- status / nr uplink offset
    assign stat = {run, (miss > 5'd7) ? 3'd7 : miss[2:0], is_nr ? n_skip : n_ign, n_ref};
    // start of the received frame on the slot grid: position - rss (into the previous slot when it crosses a slot start)
    wire        b2 = (sub < rs_sub);
    wire [10:0] st_sub = b2 ? sub + SYM - rs_sub : sub - rs_sub;
    wire [6:0]  st_s0 = {1'b0, ss} - {5'd0, rs_sym} - {6'd0, b2};
    wire [15:0] st_early = {5'd0, st_sub} - SYM[15:0];
    wire        st_late = !st_s0[6] && st_s0[5:0] == 6'd0;                // in the current slot's first symbol: late by st_sub
    wire        st_nxt  = !st_s0[6] && st_s0[5:0] == lm1;                 // in its last symbol: early for the next slot
    wire        st_back = st_s0[6] && st_s0[5:0] == 6'h3F;                // one symbol back: early for the current slot
    // ---------------------------------------------------------------- burst tracking (receive side)
    // nr: slot offset table (expected start - slot start, samples), set by the slot's first accepted frame within +-300 samples of
    // the slot start, then moved by the measurements; tmiss = superframes without a measurement (written once per slot end)
    reg signed [11:0] off_r [0:31]; reg [4:0] tmiss [0:31]; reg hit;
    wire [4:0]  acq_slot = st_nxt ? nslot : slot;
    wire signed [11:0] acq_off = st_late ? {1'b0, st_sub} : st_early[11:0];
    wire        acq = (is_nr || (multi_ue && conf && acq_slot!=0)) && ev_q && rss_ok && ((st_late && st_sub < 11'd300) || ((st_nxt || st_back) && st_sub > SYM - 300)) &&
                      !ov[acq_slot] && rxm[acq_slot];
    // the acquisition write is registered (timing: rx_since_start -> offset arithmetic -> LUTRAM missed by 32 ps in build 6)
    reg acq_q; reg [4:0] acq_slot_q; reg signed [11:0] acq_off_q;
    always @(posedge clk) begin acq_q <= acq; acq_slot_q <= acq_slot; acq_off_q <= acq_off; end
    wire signed [11:0] off_cur = off_r[slot];
    wire signed [11:0] off_upd = off_cur + {{7{tr_d[4]}}, tr_d};
    always @(posedge clk) begin
        if (rst || !enable || !(is_nr || (multi_ue && conf))) begin ov <= 32'd0; hit <= 1'b0; end
        else begin
            if (table_slot && trk && tr_v) begin off_r[slot] <= off_upd; hit <= 1'b1; end
            else if (acq_q) begin off_r[acq_slot_q] <= acq_off_q; ov[acq_slot_q] <= 1'b1; hit <= 1'b1; end
            if (adv && sym_end && last_before) begin                        // end of the current slot
                tmiss[slot] <= hit ? 5'd0 : tmiss[slot] + 1'b1;
                if (!hit && ov[slot] && tmiss[slot] == TM) ov[slot] <= 1'b0;
                hit <= 1'b0;
            end
        end
    end
    // tracked frame starts: ue slot 0 symbols 0 and 14 (and any other received slot's symbol 0) at offset 0; nr each tracked slot's
    // symbol 0 at its offset (negative: in the symbol before)
    wire [4:0]  fs_slot = last_before ? nslot : slot;                       // the slot of the next possible frame start
    wire        use_offset = is_nr || (multi_ue && conf && fs_slot!=0);
    wire        fs_trk = run && rxm[fs_slot] && (use_offset ? ov[fs_slot] : conf);
    wire signed [11:0] off_n = use_offset ? off_r[fs_slot] : 12'sd0;
    wire signed [12:0] off_m = SYM + off_n;
    wire        at_pos = !off_n[11] && !last_before && ((ss == 6'd0) || (slot == 5'd0 && ss == NSYM_FRAME)) && (sub == off_n[10:0]);
    wire        at_neg = off_n[11] && (last_before || (slot == 5'd0 && ss == NSYM_FRAME - 1)) && (sub == off_m[10:0]);
    always @(posedge clk) fw_start <= adv && enable && !cont && fs_trk && (at_pos || at_neg);
    // ---------------------------------------------------------------- AGC timing
    wire signed [12:0] agc_late = {off_cur[11], off_cur} + 13'sd128;
    wire [10:0] agc_t = !(is_nr && ov[slot] && agc_late > AGC_T0) ? AGC_T0 : (agc_late > SYM - 400) ? SYM - 400 : agc_late[10:0];
    assign agc_tick = enable && !cont && (run ? (adv && last_before && sub == agc_t) : sf_wrap);
    assign agc_cur_rx = !run || rx_open;
    assign agc_nxt_rx = !run || rx_nxt;
    assign agc_cur_peer = is_nr ? slot : 5'd0;
    assign agc_nxt_peer = is_nr ? nslot : 5'd0;
    assign agc_ev_peer = is_nr ? fs_slot : 5'd0;
    assign agc_free = !run;
    always @(posedge clk) begin
        if (rst || !enable || !is_nr) ul_off <= 32'd0;
        else if (trk && tr_v) ul_off <= {1'b1, 10'd0, slot, {4{off_upd[11]}}, off_upd};
        else if (ev_q && rss_ok) begin
            if (st_late) ul_off <= {1'b1, 10'd0, slot, 5'd0, st_sub};
            else if (st_nxt) ul_off <= {1'b1, 10'd0, nslot, st_early};
            else if (st_back) ul_off <= {1'b1, 10'd0, slot, st_early};
        end
    end
endmodule
