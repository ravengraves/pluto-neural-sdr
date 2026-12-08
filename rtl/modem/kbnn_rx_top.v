// kbnn_rx_top: complete OFDM receiver.
//   l_clk domain  : sample delay line -> Schmidl-Cox sync -> NCO derotation -> CP removal (free-running
//                   for one frame after each sync) -> RX symbol buffer (2 symbols)
//   cpu_clk domain: [shared FFT, kbnn_fft_shared] -> symbol RAM (2 buffers, natural k order) -> channel
//                   estimation/equalisation -> LLR demapping -> deframer (LDPC, CRC) -> bytes -> async FIFO
//                   back to l_clk (32-bit words = 4 bytes for the DMA).
// Frame: NSYM_FRAME symbols of N+CP samples; symbol 0 is the sync symbol (not equalised).
`timescale 1ns/1ps
module kbnn_rx_top #(
    parameter integer LOGN = 10,
    parameter integer CP = 72,
    parameter integer USED = 624,
    parameter integer NSYM_FRAME = 14,
    parameter integer LLR_W = 6,
    parameter integer LDPC_P = 64,
    parameter integer W = 18,                 // shared FFT word width
    parameter integer SYNC_PIPE_LAT = 4,      // kbnn_sc_sync PIPE_LAT: 4 = as tuned on air (4-8 clocks per sample); 6 for a testbench with one sample per clock
    parameter EDGE_FILE = "rtl/ldpc/kbnn_ldpc_bg2_z64_edges.hex",
    parameter TANH_FILE = "rtl/xnor/kbnn_tanh_q64.hex"
) (
    // sample domain
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    input  wire signed [15:0] in_re,
    input  wire signed [15:0] in_im,
    input  wire               enable,
    // processing domain
    input  wire               pclk,
    input  wire               prst,
    input  wire [1:0]         mod,
    input  wire [5:0]         e_blocks,
    input  wire               bootstrap, boot_local_ue, boot_lost,
    output wire [31:0]        boot_profile,
    output wire [23:0]        boot_status,
    input wire listen_peers,
    output wire [7:0] frame_source,
    input wire [31:0] expected_profile,
    output wire [4:0] neural_status,
    input  wire [1:0]         rep_l2,            // repetition R = 1 << rep_l2 (kbnn_rx_deframer chase combining; processing domain)
    input  wire [4:0]         max_iter,
    input  wire [31:0]        sigma2,
    input  wire [15:0]        w_scale,
    input  wire [23:0]        sync_cfg,          // {squelch exp[7:0], margin[7:0], thr_q8[7:0]} for kbnn_sc_sync (0 = defaults/off)
    input  wire [31:0]        sync_ctl,          // [27:20] rs_thr in samples (0 = 24); [15] grid_en (TDD burst reception, below; kbnn_modem_top sets it
                                                 // for every TDD role); [31:28] tracking threshold (trk below). The detector options are the host
                                                 // preset adaptive-hys as constants (DET_CTL; one missed frame tolerated, no re-sync hysteresis).
    input  wire [103:0]       re_mask,           // per-RE resource mask, same layout/value as the TX (kbnn_re_mask)
    input  wire [7:0]         band,              // active subcarrier groups of the received signal (8'hFF = full width; quasi-static, processing domain)
    input  wire               rs,                // RS density 0 comb4, 1 comb2 (kbnn_chan_eq, docs/TDD.md section 2; processing domain, quasi-static)
    input  wire               mute,              // sample domain: detector pulses ignored (own TX / slots not received, kbnn_tdd_ctl)
    // BNN symbol correction (docs/BNN_DEC_INTERFACE.md): control, host engine bus, status (all processing domain)
    input  wire               eng_rst,           // AXI reset only (the loaded image survives MODE changes)
    input  wire [31:0]        bnn_ctrl,
    input  wire               bnn_we,
    input  wire               bnn_re,
    input  wire [15:0]        bnn_addr,
    input  wire [31:0]        bnn_wdata,
    output wire [31:0]        bnn_rdata,
    output wire               bnn_rvalid,
    output wire [31:0]        bnn_status,
    // byte output (sample domain, 32-bit words)
    input  wire               word_rd,
    output wire [31:0]        word_data,
    output wire               word_empty,
    // status (processing domain unless noted)
    output wire [31:0]        blocks_ok,
    output wire [31:0]        blocks_bad,
    output wire [31:0]        blocks_idle,
    output reg  [31:0]        frames_synced,     // sample domain
    output wire [31:0]        rx_since_start,    // sample domain: valid samples since the last accepted/confirmed frame start
    output wire               rx_locked,
    output wire [31:0]        sync_stat,         // sample domain: {lock drops[7:0] (saturating), 8'd0, confirmed frames + tracking measurements[15:0]}
    output wire               rx_frame_start,    // sample domain: one pulse per accepted/confirmed frame start (detector event)
    // burst tracking (sample domain, kbnn_tdd_ctl; docs/TDD.md section 3.4)
    input  wire               fw_start,          // tracked frame start: the next input sample is the frame's first
    input  wire               trk,               // current slot tracked: detector pulses are measurements, never starts
    input  wire [4:0]         peer,              // CFO table entry of the current slot
    output reg                tr_v,              // measurement: a pulse within +-TW of the tracked start
    output reg  signed [11:0] tr_err,            //   its start - the tracked start (samples)

    output wire signed [31:0] cfo_inc,           // sample domain: correction actually applied to the NCO
    output wire signed [15:0] cpe_angle,
    output wire [31:0]        noise_acc,         // pclk: equaliser pilot noise estimate (kbnn_chan_eq header), per symbol
    output wire [31:0]        sig_acc,           // pclk: pilot energy of the same symbol
    output wire               fifo_overflow,
    output reg  [31:0]        rx_overruns,       // sample domain: symbols dropped because the FFT was late
    // processing clock domain: shared FFT client (kbnn_fft_shared RX port)
    output wire               fft_req,
    input  wire               fft_ack,
    input  wire               fft_rd_en,
    input  wire [LOGN-1:0]    fft_rd_addr,
    output reg  [31:0]        fft_rd_data,
    input  wire               fft_out_valid,
    input  wire               fft_out_sof,
    input  wire [LOGN-1:0]    fft_out_idx,
    input  wire signed [W-1:0] fft_out_re,
    input  wire signed [W-1:0] fft_out_im,
    output wire [31:0]        dbg
);
    localparam integer N = 1 << LOGN;
    localparam integer SEARCH = 2 * CP + 64;
    localparam integer SEARCH_MAX = 700;          // adaptive end rule: longest window; the delay line below is sized for the legacy SEARCH only,
                                                  // because the adaptive rule reports the start relative to the plateau end, not to the window end
    // detector options (kbnn_sc_sync ctl_in): the host preset adaptive-hys: gate 1, two-sample open, adaptive plateau end, default DTHR,
    // K = 3 (the other syncfix modes, SYNC_CTL[13:0] / [19:16], are gone with v0x0007_2000)
    localparam [15:0] DET_CTL = 16'h200D;
    localparam integer DLY = N + CP + SEARCH + 64;
    localparam integer DAW = $clog2(DLY);

    // ---------------------------------------------------------------- sync (on the undelayed stream)
    wire sync_pulse; wire [LOGN:0] sync_delay; wire signed [31:0] metric_dbg;
    reg  arm;
    // tracked slot: SYNC_CTL[31:28] != 0 lowers the detector threshold to [31:28] x 8 / 256 (its pulses only measure, within +-TW)
    reg  trk_q; always @(posedge clk) trk_q <= trk && sync_ctl[15];
    wire [7:0] thr_rx = (trk_q && sync_ctl[31:28] != 4'd0) ? {1'b0, sync_ctl[31:28], 3'b000} : sync_cfg[7:0];
    wire signed [31:0] cfo_est;
    kbnn_sc_sync #(.LOGN(LOGN), .CP(CP), .SEARCH(SEARCH), .SEARCH_MAX(SEARCH_MAX), .PIPE_LAT(SYNC_PIPE_LAT)) u_sync (
        .thr_q8_in(thr_rx), .margin_in(sync_cfg[15:8]), .sq_in(sync_cfg[23:16]),
        .clk(clk), .rst(rst), .in_valid(in_valid), .in_re(in_re), .in_im(in_im), .arm(arm), .ctl_in(DET_CTL),
        .sync_pulse(sync_pulse), .sync_delay(sync_delay), .cfo_inc(cfo_est), .metric_dbg(metric_dbg));

    // ---------------------------------------------------------------- sample delay line
    reg [31:0] dline [0:(1<<DAW)-1];
    reg [DAW-1:0] dp;
    reg [31:0] d_out; reg d_valid;
    always @(posedge clk) begin
        d_valid <= in_valid & ~rst;
        if (rst) dp <= 0;
        else if (in_valid) begin
            dline[dp] <= {in_re, in_im};
            d_out <= dline[(dp + 1 >= DLY) ? dp + 1 - DLY : dp + 1];
            dp <= (dp + 1 >= DLY) ? dp + 1 - DLY : dp + 1;
        end
    end
    // schedule the symbol start on the delayed stream. The detector stays armed; a pulse is accepted when
    // not locked, or inside a window around one frame length after the previous accepted start (re-sync
    // every frame). The start is queued until the CP remover has finished its current symbol.
    localparam integer FRAME_LEN = NSYM_FRAME * (N + CP);
    localparam integer WIN = 512;
    reg [DAW:0] start_wait; reg start_pending, start_q;
    reg sym_start, locked;
    reg [31:0] since_start;
    reg signed [31:0] cfo_hold; reg cfo_wait,cfo_track_update; reg [5:0] cfo_cnt;
    assign cfo_inc=cfo_hold;

    // The accept / confirm decision is pipelined (the single-clock version closed at -0.45 ns): clock T = sync_pulse, the start-to-start
    // distance is registered; T+1 = the decision flags are computed from it; T+2 = they are applied (rx_frame_start is that registered flag).
    // The samples that arrive meanwhile (e_cnt, only more than 0 when valids come faster than every 3 clocks) are added back so that
    // since_start / start_wait are the values the single-clock version produced.
    assign rx_since_start = since_start; assign rx_locked = locked;
    reg        pend;                  // T+1: decision in flight
    reg [19:0] dist_r;                // start-to-start distance (the pulse arrives sync_delay samples after the start it reports; 20 bits cover
                                      // 4 frames + window; larger or negative (wrapped) values are "late" either way)
    reg [3:0]  e_cnt;                 // valids since the pulse cycle
    reg ap_acc, ap_conf, ap_tr;                    // T+2: decision flags (registered)
    wire ap_any = ap_acc | ap_conf | ap_tr;
    // ---- [15] grid_en: TDD burst reception (kbnn_modem_top sets it for every TDD role): ghost-frame suppression (below) and burst
    // tracking (trk). An acquisition accepts a late detection at its detected start: the grid accept and the post-frame
    // refusal of builds <= 4 are gone with burst tracking (docs/TDD.md section 3.4: a tracked slot's frames start on the expected grid,
    // and the end-of-burst artefact can no longer start one).
    localparam integer SYM = N + CP;
    wire       grid_en = sync_ctl[15];
    wire take = sync_pulse && !mute && (trk_q || !start_pending) && !pend && !ap_any;   // trk: a measurement never moves a start
    // inside the window the free-running timing is kept unless the detected start deviates by more than
    // RESYNC_THR samples (a restart invalidates the persisting channel table for four symbols)
    localparam integer RESYNC_THR = 24;
    // one missed frame tolerated: the window is also open around two frame lengths after the previous start (the free-running symbol
    // counter has kept the phase through the missed detection), and the lock times out after two frames
    wire [7:0]  rs_thr  = (sync_ctl[27:20] == 8'd0) ? RESYNC_THR[7:0] : sync_ctl[27:20];
    localparam [19:0] F1 = FRAME_LEN, F2 = 2 * FRAME_LEN;
    wire win1 = (dist_r >= F1 - WIN) && (dist_r <= F1 + WIN);
    wire win2 = (dist_r >= F2 - WIN) && (dist_r <= F2 + WIN);
    wire in_window = win1 | win2;
    wire [19:0] kF = win1 ? F1 : F2;                                        // whole frames matched by the detection
    wire signed [20:0] off_s = $signed({1'b0, dist_r}) - $signed({1'b0, kF});
    wire off_small = (off_s <= $signed({13'd0, rs_thr})) && (off_s >= -$signed({13'd0, rs_thr}));
    // a detection later than one frame + window after the previous start means frames were missed (TDD bursts arrive
    // every `period` symbols, FDD after a dropout): re-align on it instead of waiting for the lock timeout — otherwise the
    // free-running symbol counter keeps its old phase and the burst's pilots land on the wrong symbol indices
    wire late_sync = (dist_r > F1 + WIN) && !in_window;
    wire deviant = in_window && !off_small;                                 // re-syncs at once (no hysteresis)
    reg [19:0] ap_kF;
    wire accept = ap_acc, confirm = ap_conf;
    // ---- burst tracking (trk, docs/TDD.md section 3.4): in a tracked slot kbnn_tdd_ctl starts the frames (fw_start); a detector pulse
    // within +-TW of the tracked start is only a measurement (tr_v / tr_err, back to kbnn_tdd_ctl) and refreshes the peer's CFO entry by
    // 1/8 of its estimate. Per-peer CFO table: the nr keeps one entry per ue slot (each ue has its own oscillator), the ue one for the nr;
    // a tracked start loads its peer's entry into the NCO when it reaches the delayed stream, an accept (acquisition) writes it.
    localparam integer TW = 64;
    reg signed [31:0] cfo_tab [0:31]; reg [31:0] cfo_tv; reg fw_ld;
    reg signed [31:0] cfo_raw1 [0:31], cfo_raw2 [0:31];
    reg signed [31:0] cfo_med_q;
    function signed [31:0] median_cfo;
        input signed [31:0] a,b,c;
        begin
            if (a<b) median_cfo=(b<c)?b:((a<c)?c:a);
            else median_cfo=(a<c)?a:((b<c)?c:b);
        end
    endfunction
    // A timing-admitted detector estimate can still be a frequency outlier.
    // Keep history per peer, before the existing 1/8 smoother. Unlike a hard
    // innovation limit, the median follows a genuine step after two samples.
    always @(posedge clk) begin
        if (rst) cfo_med_q<=0;
        else cfo_med_q<=median_cfo(cfo_est,cfo_raw1[peer],cfo_raw2[peer]);
    end
    wire signed [19:0] dist_s = dist_r;
    wire signed [31:0] tab_cur = cfo_tab[peer];
    // every estimate (accept, confirm, measurement) moves the current peer's entry by 1/8 once it holds one (base + (estimate - base)
    // / 8), else loads it raw: one transmitter per entry (the nr: one per ue slot), so ues never mix; role 0 (no grid_en) never writes
    // the table and uses each raw estimate
    wire signed [31:0] cfo_base = tab_cur;
    wire        cfo_smooth = cfo_tv[peer];
    // Bound a tracked update to 1/128 subcarrier (58.6 Hz at 7.68 MS/s,
    // N=1024). Two nearby outliers can pass the median; they must not kick
    // the NCO across the equaliser's phase-drift ambiguity. Acquisition is
    // deliberately unrestricted, and sustained real drift still follows.
    localparam signed [31:0] CFO_MAX_STEP = 32'sd1 << (25-LOGN);
    wire signed [31:0] cfo_step = (cfo_med_q-cfo_base) >>> 3;
    wire signed [31:0] cfo_step_limited = (cfo_step>CFO_MAX_STEP) ? CFO_MAX_STEP :
                                         (cfo_step < -CFO_MAX_STEP) ? -CFO_MAX_STEP : cfo_step;
    wire signed [31:0] cfo_new = cfo_smooth && cfo_track_update ? cfo_base+cfo_step_limited : cfo_est;
    wire fw_go = fw_start && grid_en;
    assign rx_frame_start = ap_acc | ap_conf;
    wire [31:0] e_all = e_cnt + (in_valid ? 1 : 0);
    wire lock_timeout = locked && since_start > F2 + 4 * WIN;   // missed two frames
    wire would_acc = !locked || deviant || late_sync;
    always @(posedge clk) begin
        sym_start <= 1'b0;
        ap_acc <= 1'b0; ap_conf <= 1'b0; ap_tr <= 1'b0; tr_v <= 1'b0;
        if (rst) begin
            start_pending <= 1'b0; start_q <= 1'b0; locked <= 1'b0; frames_synced <= 0; arm <= 1'b0; cfo_hold <= 0; cfo_wait <= 1'b0; cfo_track_update <= 1'b0; since_start <= 0;
            cfo_tv <= 32'd0; fw_ld <= 1'b0; tr_err <= 12'sd0;
            pend <= 1'b0; e_cnt <= 0;
        end else begin
            arm <= enable;
            // T: take the pulse
            if (take) begin
                pend <= 1'b1; dist_r <= since_start[19:0] - sync_delay[10:0]; e_cnt <= 0;
            end
            else begin pend <= 1'b0; if (in_valid && e_cnt != 4'hF) e_cnt <= e_cnt + 1'b1; end
            // T+1: decide (sets exactly one flag)
            if (pend) begin
                ap_acc  <= !trk_q && would_acc;
                ap_conf <= !trk_q && locked && in_window && off_small;
                ap_tr   <= trk_q && (dist_s <= $signed(20'sd64)) && (dist_s >= -$signed(20'sd64));
                ap_kF <= kF;
            end
            // T+2: apply
            if (ap_tr) begin tr_v <= 1'b1; tr_err <= dist_s[11:0]; cfo_wait <= 1'b1; cfo_cnt <= 6'd0; cfo_track_update <= 1'b1; end
            if (fw_go) begin
                // tracked start: the next input sample is the frame's first
                start_wait <= DLY - 1; start_pending <= 1'b1; since_start <= 0; fw_ld <= 1'b1;
            end else if (accept) begin
                start_wait <= DLY - sync_delay - 1 - e_all; start_pending <= 1'b1; cfo_wait <= 1'b1; cfo_cnt <= 6'd0;
                cfo_track_update <= 1'b0;
                since_start <= sync_delay + e_all;               // samples since the start (undelayed stream)
            end else if (confirm) begin
                since_start <= since_start - ap_kF + (in_valid ? 1 : 0);   // frame confirmed: keep free-running timing
                cfo_wait <= 1'b1; cfo_cnt <= 6'd0;                        // refresh the CFO estimate
                cfo_track_update <= 1'b0;
            end else since_start <= since_start + (in_valid ? 1 : 0);
            if (cfo_wait) begin
                cfo_cnt <= cfo_cnt + 1'b1;
                // smoothing: the detector estimate scatters by ~+-50 Hz (on air: 687k..750k), and jumping to each one cost 16/64-QAM 25-35
                // points of delivery on air at ~19 dB pilot SNR (2026-10-28). A measurement moves the peer's entry and the NCO, ~150 samples
                // before the frame reaches it
                if (cfo_cnt == 6'd44) begin
                    cfo_wait <= 1'b0;
                    cfo_hold <= cfo_new;
                    if (grid_en) begin
                        cfo_tab[peer] <= cfo_new; cfo_tv[peer] <= 1'b1;
                        cfo_raw1[peer] <= cfo_est;
                        cfo_raw2[peer] <= cfo_smooth && cfo_track_update ? cfo_raw1[peer] : cfo_est;
                    end
                end
            end
            if (in_valid && start_pending) begin
                if (start_wait == 0) begin start_q <= 1'b1; start_pending <= 1'b0; end
                else start_wait <= start_wait - 1'b1;
            end
            // apply the start at once (also when not locked): in free-running mode the CP remover is never idle, so waiting
            // for !cp_active left every re-acquisition queued forever (TDD bursts, FDD after a dropout)
            if (start_q) begin
                sym_start <= 1'b1; start_q <= 1'b0; locked <= 1'b1; frames_synced <= frames_synced + 1'b1; fw_ld <= 1'b0;
                if (fw_ld && cfo_tv[peer]) cfo_hold <= tab_cur;
            end
            if (lock_timeout) locked <= 1'b0;                     // missed two frames: fall back to free search
        end
    end
    // diagnostics: confirmed frames (free-running timing kept) and tracking measurements, lock timeouts; frames_synced (RX_FRAMES)
    // counts the re-syncs
    reg [15:0] st_conf; reg [7:0] st_unl;
    always @(posedge clk) begin
        if (rst) begin st_conf <= 0; st_unl <= 0; end
        else begin
            if (confirm || tr_v) st_conf <= st_conf + 1'b1;
            if (lock_timeout && st_unl != 8'hFF) st_unl <= st_unl + 1'b1;
        end
    end
    assign sync_stat = {st_unl, 8'd0, st_conf};
    wire cp_active, cp_active_raw;
    // ---------------------------------------------------------------- derotation, CP removal, FFT
    wire mix_v; wire signed [15:0] mix_re, mix_im;
    kbnn_nco_mixer u_mix (.clk(clk), .rst(rst), .in_valid(d_valid), .in_re(d_out[31:16]), .in_im(d_out[15:0]),
                          .phase_inc(cfo_hold), .phase_clear(1'b0), .out_valid(mix_v), .out_re(mix_re), .out_im(mix_im));
    // the start must reach the CP remover on the valid cycle of its sample (valids are gapped on hardware:
    // one sample every few interface clocks): tag the first delayed sample at/after sym_start and carry the
    // tag through the mixer's 4-cycle pipeline instead of delaying the one-shot by a fixed cycle count
    reg start_hold; reg [3:0] ss_d;
    wire tag0 = d_valid && (sym_start || start_hold);
    always @(posedge clk) begin
        if (rst) start_hold <= 1'b0;
        else if (sym_start && !d_valid) start_hold <= 1'b1;
        else if (d_valid) start_hold <= 1'b0;
        ss_d <= {ss_d[2:0], tag0};
    end
    wire cp_v, cp_sof; wire signed [15:0] cp_re, cp_im; wire [7:0] cp_sym;
    kbnn_cp_remove #(.LOGN(LOGN), .CP(CP)) u_cp (
        .clk(clk), .rst(rst), .in_valid(mix_v), .in_re(mix_re), .in_im(mix_im), .sym_start(ss_d[3]),
        .free_run(1'b1), .wrap(1'b1), .nsym(NSYM_FRAME[7:0]), .adj_req(1'b0), .adj(8'sd0), .adj_done(), .adj_frame(),
        .out_valid(cp_v), .out_sof(cp_sof), .out_re(cp_re), .out_im(cp_im), .out_sym(cp_sym),
        .active(cp_active_raw));
    // the start travels through the 4-stage mixer delay (ss_d): consider the remover busy until the queued
    // start has been consumed too
    assign cp_active = cp_active_raw | (|ss_d) | start_hold;
    reg [7:0] cpsof_cnt; always @(posedge clk) if (rst) cpsof_cnt <= 8'd0; else if (cp_v && cp_sof) cpsof_cnt <= cpsof_cnt + 1'b1;
    assign dbg = {cur_sym, inflight, sr_filled, rx_ready_p, rx_waiting_c, rwb, rrb, pending, ce_busy, locked, start_pending, cp_active, fft_req, cpsof_cnt};
    // frame done: last sample of the last symbol left the CP remover
    reg [LOGN-1:0] cpcnt; reg frame_done;
    always @(posedge clk) begin
        frame_done <= 1'b0;
        if (rst) cpcnt <= 0;
        else if (cp_v) begin
            cpcnt <= cp_sof ? 1 : cpcnt + 1'b1;
            if (!cp_sof && cpcnt == N - 1 && cp_sym == NSYM_FRAME - 1) frame_done <= 1'b1;
        end
    end
    // ---------------------------------------------------------------- RX symbol buffer (clk write, pclk read) -> shared FFT
    // Two N-sample buffers filled by the CP remover; the processing-clock side copies them into the shared
    // FFT (kbnn_fft_shared RX client). A symbol arriving while its buffer is still waiting to be copied is
    // dropped (rx_overruns), which cannot happen when the FFT keeps up with the symbol rate.
    (* ram_style = "block" *) reg [31:0] rxbuf [0:2*N-1];
    reg            rwb;                 // clk: buffer being written
    reg [7:0]      rsym [0:1];          // symbol index of each buffer
    reg [LOGN-1:0] rcnt;
    reg            rdrop;
    reg [1:0]      rtog, atog, rtog_s1, rtog_s2, atog_s1, atog_s2;   // rtog: filled (clk); atog: copied (pclk)
    always @(posedge clk)  begin atog_s1 <= atog; atog_s2 <= atog_s1; end
    always @(posedge pclk) begin rtog_s1 <= rtog; rtog_s2 <= rtog_s1; end
    wire [1:0] rx_waiting_c = rtog ^ atog_s2;      // clk view: filled, not yet copied
    wire [1:0] rx_ready_p   = rtog_s2 ^ atog;      // pclk view
    // ---- ghost frames (grid_en, SYNC_CTL[15]; every TDD role): after a frame the CP remover free-runs (wrap) so that FDD kept its
    // timing through missed detections. Between bursts the next 14 "symbols" are silence: equalising them overwrites the
    // persisting channel table with noise pilots, and the next burst starts with three of its four combs garbage (on air, 16-QAM slot
    // mode: data symbols 1-3 of every burst's first frame at EVM > 0 dB). With grid_en a frame is passed to the FFT only when it was
    // started by an accept (sym_start) or announced by a confirm before its symbol 0 left the CP remover; the others are dropped
    // whole (not counted as overruns). The confirm of frame k+1 always precedes its symbol 0 on the delayed stream (sync_delay < DLY).
    reg g_conf_tok, g_rst_tok, ghost;
    wire g_sof0 = cp_v && cp_sof && (cp_sym == 8'd0);
    wire ghost_now = g_sof0 ? (grid_en && !g_conf_tok && !g_rst_tok) : ghost;
    always @(posedge clk) begin
        if (rst || !arm) begin g_conf_tok <= 1'b0; g_rst_tok <= 1'b0; ghost <= 1'b0; end
        else begin
            if (g_sof0) begin ghost <= ghost_now; g_conf_tok <= 1'b0; g_rst_tok <= 1'b0; end
            if (confirm) g_conf_tok <= 1'b1;
            if (ss_d[3]) g_rst_tok <= 1'b1;          // a start entering the CP remover (its symbol 0 follows CP samples later)
        end
    end
    // single write port (one statement) so that the dual-clock memory maps to block RAM
    wire            rx_we   = cp_v && !ghost_now && (cp_sof ? !rx_waiting_c[rwb] : !rdrop);
    wire [LOGN:0]   rx_wa   = {rwb, cp_sof ? {LOGN{1'b0}} : rcnt};
    always @(posedge clk) if (rx_we) rxbuf[rx_wa] <= {cp_re, cp_im};
    always @(posedge clk) begin
        if (rst) begin rwb <= 1'b0; rtog <= 2'b00; rcnt <= 0; rdrop <= 1'b0; rx_overruns <= 0; end
        else if (cp_v && !ghost_now) begin
            if (cp_sof) begin
                rdrop <= rx_waiting_c[rwb];
                if (rx_waiting_c[rwb]) rx_overruns <= rx_overruns + 1'b1;
                else rsym[rwb] <= cp_sym;
                rcnt <= 1;
            end else begin
                rcnt <= rcnt + 1'b1;
                if (rcnt == N - 1 && !rdrop) begin rtog[rwb] <= ~rtog[rwb]; rwb <= ~rwb; end
            end
        end
    end
    // pclk: FFT client
    reg  rrb;                           // buffer being/next copied
    reg [1:0] inflight;                 // frames copied into the FFT whose output has not started
    reg [7:0] symq [0:3]; reg [1:0] sq_w, sq_r;   // symbol indices of the frames in the FFT (in order)
    always @(posedge pclk) if (fft_rd_en) fft_rd_data <= rxbuf[{rrb, fft_rd_addr}];
    reg [1:0] sr_filled;                // symbol RAM buffers holding a symbol for the equaliser
    wire [1:0] sr_free = 2'd2 - {1'b0, sr_filled[0]} - {1'b0, sr_filled[1]};
    assign fft_req = rx_ready_p[rrb] && (sr_free > inflight);
    always @(posedge pclk) begin
        if (prst) begin rrb <= 1'b0; atog <= 2'b00; inflight <= 2'd0; sq_w <= 0; sq_r <= 0; end
        else begin
            if (fft_ack) begin atog[rrb] <= ~atog[rrb]; rrb <= ~rrb; symq[sq_w] <= rsym[rrb]; sq_w <= sq_w + 1'b1; end
            if (fft_out_valid && fft_out_sof) sq_r <= sq_r + 1'b1;
            case ({fft_ack, fft_out_valid && fft_out_sof})
                2'b10: inflight <= inflight + 1'b1;
                2'b01: inflight <= inflight - 1'b1;
                default: ;
            endcase
        end
    end

    // ---------------------------------------------------------------- symbol RAM (2 buffers, pclk), filled by the FFT output
    reg [31:0] symram [0:2*N-1];
    reg wbuf; reg [7:0] wsym_idx [0:1];
    reg [LOGN-1:0] fcnt; reg sym_ready;
    wire signed [15:0] f16_re = fft_out_re[W-1:W-16], f16_im = fft_out_im[W-1:W-16];     // drop the fractional bits
    always @(posedge pclk) begin
        sym_ready <= 1'b0;
        if (prst) begin fcnt <= 0; wbuf <= 1'b0; end
        else if (fft_out_valid) begin
            symram[{wbuf, fft_out_idx}] <= {f16_re, f16_im};
            if (fft_out_sof) wsym_idx[wbuf] <= symq[sq_r];
            fcnt <= fft_out_sof ? 1 : fcnt + 1'b1;
            if (!fft_out_sof && fcnt == N - 1) begin sym_ready <= 1'b1; wbuf <= ~wbuf; end
        end
    end
    reg rbuf;
    wire ce_rd_en; wire [LOGN-1:0] ce_rd_k; reg [31:0] ce_rd_data;
    always @(posedge pclk) if (ce_rd_en) ce_rd_data <= symram[{rbuf, ce_rd_k}];

    reg [7:0] cur_sym;
    reg ce_start;
    wire use_boot = (bootstrap === 1'b1);
    wire boot_good, boot_changed, boot_usable, boot_sequence_ok;
    wire [1:0] boot_phase = boot_status[2:1];
    kbnn_boot_rx #(.LOGN(LOGN)) u_boot_rx (
        .clk(pclk), .rst(prst || !use_boot), .lost(boot_lost), .local_ue(boot_local_ue), .allowed_band(band),
        .frame_begin(ce_start && cur_sym == 0), .sync_symbol(cur_sym == 0),
        .rd_en(ce_rd_en), .rd_k(ce_rd_k), .rd_data(ce_rd_data),
        .listen_peers(listen_peers), .source(frame_source),
        .profile(boot_profile), .status(boot_status), .accepted(boot_good),
        .changed(boot_changed), .usable(boot_sequence_ok));
    // On the NR, decode only frames which echo the active local profile.
    // Both receivers latch per-frame fields from the validated header, so an
    // AXI profile update never changes the demodulation of an in-flight frame.
    reg peer_matches;
    always @(posedge pclk) if (boot_good)
        peer_matches <= boot_local_ue || boot_profile == expected_profile;
    assign boot_usable = boot_sequence_ok && peer_matches;
    wire inherit = use_boot;
    reg [7:0] frame_band;
    reg frame_rs;
    always @(posedge pclk) begin
        frame_band <= inherit ? (!boot_status[0] ? 8'hff : boot_profile[23:16]) : band;
        frame_rs <= inherit ? boot_profile[15] : rs;
    end
    // quasi-static MCS controls (sample-clock registers in kbnn_modem_top) re-registered in the processing clock
    reg [1:0] mod_p1, mod_p; reg [5:0] e_blocks_p1, e_blocks_p; reg [4:0] max_iter_p1, max_iter_p; reg [1:0] rep_p1, rep_p;
    always @(posedge pclk) begin
        mod_p1 <= mod; mod_p <= inherit ? boot_profile[1:0] : mod_p1; e_blocks_p1 <= e_blocks; e_blocks_p <= inherit ? boot_profile[7:2] : e_blocks_p1; max_iter_p1 <= max_iter; max_iter_p <= inherit ? boot_profile[12:8] : max_iter_p1; rep_p1 <= rep_l2; rep_p <= inherit ? boot_profile[14:13] : rep_p1;
    end
    // ---------------------------------------------------------------- channel estimation / equalisation
    wire ce_busy, ce_done, ce_v, ce_pilot; wire [15:0] ce_u, ce_w; wire signed [15:0] ce_re, ce_im;
    wire signed [17:0] ce_hre, ce_him;
    reg [7:0] pending_sym; reg pending;
    localparam integer CAW = $clog2((USED + 2) / 3);
    wire [CAW-1:0] tb_addr; wire [35:0] tb_data; wire signed [15:0] ce_drift; wire ce_filled, bnn_hold, bnn_active;
    kbnn_chan_eq #(.LOGN(LOGN), .USED(USED)) u_ce (
        .clk(pclk), .rst(prst), .rd_en(ce_rd_en), .rd_k(ce_rd_k), .rd_data(ce_rd_data), .start(ce_start),
        .sym_l(cur_sym[3:0]), .band(frame_band), .rs(frame_rs), .slot(8'd0), .sigma2(sigma2), .w_scale(w_scale), .table_reset(1'b0), .busy(ce_busy), .done(ce_done),
        .out_valid(ce_v), .out_u(ce_u), .out_is_pilot(ce_pilot), .out_re(ce_re), .out_im(ce_im), .out_w(ce_w),
        .out_h_re(ce_hre), .out_h_im(ce_him), .cpe_angle(cpe_angle),
        .ext_raddr(tb_addr), .ext_rdata(tb_data), .drift_o(ce_drift), .table_filled(ce_filled),
        .noise_acc(noise_acc), .sig_acc(sig_acc), .noise_valid());
    reg boot_fs;
    always @(posedge pclk) boot_fs <= boot_good && boot_sequence_ok && (boot_local_ue || boot_profile==expected_profile);
    reg fs_p;   // frame sync pulse for the deframer (processing domain) when symbol 0 arrives
    always @(posedge pclk) begin
        ce_start <= 1'b0; fs_p <= 1'b0;
        if (prst) begin rbuf <= 1'b0; pending <= 1'b0; cur_sym <= 0; sr_filled <= 2'b00; end
        else begin
            if (sym_ready) begin pending <= 1'b1; pending_sym <= wsym_idx[rbuf]; sr_filled[~rbuf] <= 1'b1; end
            if (pending && !ce_busy && !ce_start && !bnn_hold) begin
                pending <= 1'b0; cur_sym <= pending_sym; ce_start <= 1'b1;
                // sync symbol: frame sync for the deframer; equalised only as the sync TS (no outputs, it fills the table)
                if (pending_sym == 8'd0) fs_p <= 1'b1;
            end
            if (ce_done) begin rbuf <= ~rbuf; sr_filled[rbuf] <= 1'b0; end
        end
    end
    // BNN symbol correction: when active, the equaliser output is delayed one symbol, corrected and replayed
    // (pilots dropped, frame sync re-ordered with it); otherwise the stream below is the equaliser's (bit-exact old path)
    wire bnn_v, bnn_fs; wire [15:0] bnn_u, bnn_w; wire signed [15:0] bnn_re_o, bnn_im_o; wire [7:0] bnn_sym;
    // the sync TS (no data REs) is not passed to the BNN wrapper
    wire ce_nodata = (cur_sym == 8'd0);
    wire decoder_bus = bnn_addr[15:10] == 6'h18 || bnn_addr == 16'h6400 || bnn_addr[15:12] == 4'h7;
    wire [31:0] plane_rdata, plane_status;
    wire plane_rvalid, decoder_rvalid;
    wire [17:0] decoder_rdata;
    wire [3:0] decoder_status;
    wire plane_drained;
    wire [1:0] nn_request = {bnn_ctrl[2],bnn_ctrl[0]};
    reg [1:0] frame_nn;
    // A validated sync symbol separates old and new payload. Drain the
    // previous symbol's correction queue before changing either data path.
    always @(posedge pclk) begin
        if (prst || !use_boot || (boot_good && plane_drained)) frame_nn<=nn_request;
    end
    wire [1:0] nn_applied = (use_boot && !prst) ? frame_nn : nn_request;
    wire nn_pending = nn_applied != nn_request;
    wire [31:0] plane_ctrl = {bnn_ctrl[31:1],nn_applied[0]};
    wire [3:0] valid_mods = {1'b0,decoder_status[2:0]};
    wire decoder_match = decoder_status[3] ? valid_mods[mod_p] :
                         decoder_status[0] && mod_p == decoder_status[2:1];
    assign neural_status = {nn_applied[1] && decoder_match,bnn_active,nn_pending,nn_applied};
    assign bnn_rvalid = plane_rvalid || decoder_rvalid;
    assign bnn_rdata = decoder_rvalid ? {14'd0,decoder_rdata} : plane_rdata;
    assign bnn_status = plane_status | {16'd0,decoder_status,11'd0,nn_pending};
    kbnn_bnn_dec #(.USED(USED), .TANH_FILE(TANH_FILE)) u_bnn (
        .clk(pclk), .rst(prst || (use_boot && boot_changed)), .eng_rst(eng_rst), .ctrl(plane_ctrl), .cur_mod(mod_p), .rs(frame_rs), .active(bnn_active),
        .h_we(bnn_we && !decoder_bus), .h_re(bnn_re && !decoder_bus), .h_addr(bnn_addr), .h_wdata(bnn_wdata), .h_rdata(plane_rdata), .h_rvalid(plane_rvalid),
        .ce_start(ce_start && !ce_nodata), .ce_sym(cur_sym), .ce_done(ce_done && !ce_nodata), .ce_v(ce_v), .ce_pilot(ce_pilot), .ce_re(ce_re), .ce_im(ce_im), .ce_w(ce_w),
        .ce_h_re(ce_hre), .ce_h_im(ce_him), .noise_acc(noise_acc), .sig_acc(sig_acc),
        .fs_in(use_boot ? boot_fs : fs_p), .tb_addr(tb_addr), .tb_data(tb_data), .drift(ce_drift), .table_filled(ce_filled), .hold(bnn_hold),
        .out_v(bnn_v), .out_u(bnn_u), .out_re(bnn_re_o), .out_im(bnn_im_o), .out_w(bnn_w), .out_sym(bnn_sym), .fs_out(bnn_fs),
        .drained(plane_drained), .status(plane_status));
    wire               dm_v  = bnn_active ? bnn_v : (ce_v & ~ce_pilot);
    wire [15:0]        dm_u  = bnn_active ? bnn_u : ce_u;
    wire signed [15:0] dm_re = bnn_active ? bnn_re_o : ce_re;
    wire signed [15:0] dm_im = bnn_active ? bnn_im_o : ce_im;
    wire [15:0]        dm_w  = bnn_active ? bnn_w : ce_w;
    wire [3:0]         dm_sym = bnn_active ? bnn_sym[3:0] : cur_sym[3:0];
    wire               dm_fs = bnn_active ? bnn_fs : (use_boot ? boot_fs : fs_p);
    // LLR demapping of data REs
    wire lv; wire [1:0] lmod; wire signed [6*8-1:0] llr8;
    kbnn_llr_demap #(.LLR_W(8), .LLR_SHIFT(12)) u_llr (.clk(pclk), .in_valid(dm_v), .mod(mod_p), .in_re(dm_re), .in_im(dm_im), .w(dm_w),
                                                        .out_valid(lv), .out_mod(lmod), .llr(llr8));
    // Delay the per-tone reliability bin alongside the seven demapper stages.
    reg [13:0] weight_bins;
    wire [1:0] next_bin = dm_w >= 256 ? 2'd3 : dm_w >= 64 ? 2'd2 :
                          dm_w >= 16 ? 2'd1 : 2'd0;
    always @(posedge pclk) weight_bins <= {weight_bins[11:0], next_bin};
    wire [35:0] llr6;
    kbnn_neural_llr u_neural_llr (
        .clk(pclk), .eng_rst(eng_rst), .enable(nn_applied[1]),
        .mod_code(lmod), .weight_bin(weight_bins[13:12]), .baseline(llr8),
        .bus_we(bnn_we), .bus_re(bnn_re), .bus_addr(bnn_addr), .bus_data(bnn_wdata),
        .readback(decoder_rdata), .read_valid(decoder_rvalid), .status(decoder_status), .llr(llr6));
    // deframer
    wire bv; wire [7:0] bd; wire [4:0] last_iters;
    // resource mask: looked up at the equaliser output (cur_sym, ce_u) and delayed by the demapper latency
    // (kbnn_llr_demap: in_valid -> v1 -> v2 -> v2b -> v3 -> v4 -> v5 -> out_valid = 7 clocks) so it lines up with lv
    // (build 44: the lookup's inputs are registered first -- mod_p -> bnn_active mux -> u / 78 -> mask bit missed 10 ns by 0.13 ns --
    // and the delay chain is one stage shorter, same total latency)
    wire mok_ce; reg [5:0] mok_d; reg [3:0] dm_sym_q; reg [LOGN-1:0] dm_u_q;
    always @(posedge pclk) begin dm_sym_q <= dm_sym; dm_u_q <= dm_u[LOGN-1:0]; end
    kbnn_re_mask #(.UW(LOGN)) u_rxmask (.sym_l(dm_sym_q), .u(dm_u_q), .mask(re_mask), .band(frame_band), .mask_ok(mok_ce));
    always @(posedge pclk) mok_d <= {mok_d[4:0], mok_ce};
    reg decoder_valid, decoder_mask, decoder_fs;
    always @(posedge pclk) begin
        decoder_valid <= lv && !prst && (!use_boot || boot_usable);
        decoder_mask <= mok_d[5];
        decoder_fs <= dm_fs && !prst;
    end
    kbnn_rx_deframer #(.LLR_W(LLR_W), .P(LDPC_P), .EDGE_FILE(EDGE_FILE)) u_defr (
        .clk(pclk), .session_rst(prst), .profile_flush(use_boot && boot_changed), .bootstrap(use_boot), .frame_phase(boot_phase), .frame_sync(decoder_fs), .e_blocks(e_blocks_p), .mod(mod_p), .max_iter(max_iter_p), .rep_l2(rep_p),
        .llr_valid(decoder_valid), .llr_in(llr6), .mask_ok(decoder_mask), .byte_valid(bv), .byte_data(bd), .blocks_ok(blocks_ok), .blocks_bad(blocks_bad),
        .blocks_idle(blocks_idle), .last_iters(last_iters), .fifo_overflow(fifo_overflow));
    // bytes -> 32-bit words -> async FIFO to the sample domain
    reg [1:0] bcnt; reg [31:0] bword; reg bword_v;
    always @(posedge pclk) begin
        bword_v <= 1'b0;
        if (prst) bcnt <= 0;
        else if (bv) begin
            bword[bcnt*8 +: 8] <= bd;
            if (bcnt == 2'd3) bword_v <= 1'b1;
            bcnt <= bcnt + 1'b1;
        end
    end
    kbnn_async_fifo #(.W(32), .AW(8)) u_fifo (.wr_clk(pclk), .wr_rst(prst), .wr_en(bword_v), .wr_data(bword), .wr_full(),
                                              .rd_clk(clk), .rd_rst(rst), .rd_en(word_rd), .rd_data(word_data), .rd_empty(word_empty));
endmodule

// Bootstrap receiver observes the channel estimator's natural-order sync-symbol
// RAM walk. Adjacent even/odd tones share the Gold phase. The stronger axis
// of the reference gives a differential hard decision with no channel fit.
module kbnn_boot_rx #(parameter integer LOGN=10) (
    input wire clk,rst,lost,local_ue,listen_peers,frame_begin,sync_symbol,rd_en,
    output reg [7:0] source,
    input wire [LOGN-1:0] rd_k, input wire [31:0] rd_data, input wire [7:0] allowed_band,
    output reg [31:0] profile, output wire [23:0] status,
    output reg accepted,changed,usable
);
    localparam integer N=1<<LOGN;
    reg selected,odd,end_body,after_body,extension,last_short,last_long;
    always @(posedge clk) begin
        selected <= rd_en && sync_symbol && (rd_k >= N-52 || (rd_k >= 2 && rd_k <= 69));
        odd <= rd_k[0]; end_body <= rd_k == 37;
        after_body <= rd_k < N/2 && rd_k >= 38;
        extension <= rd_k >= 38 && rd_k <= 53;
        last_short <= rd_k == 53; last_long <= rd_k == 69;
    end
    // A one's-complement magnitude differs by at most one count.
    wire [14:0] abs_re = rd_data[30:16] ^ {15{rd_data[31]}};
    wire [14:0] abs_im = rd_data[14:0] ^ {15{rd_data[15]}};
    reg ref_re,ref_im,use_im;
    always @(posedge clk) if (selected && !odd) begin
        ref_re <= rd_data[31]; ref_im <= rd_data[15]; use_im <= abs_im > abs_re;
    end
    wire received = use_im ? (ref_im ^ rd_data[15]) : (ref_re ^ rd_data[31]);
    reg [43:0] body;
    reg addressed;
    reg [7:0] address_bits;
    wire [7:0] sender = addressed ? address_bits : 8'd0;
    reg [7:0] crc;
    wire [7:0] crc_next = {crc[6:0],1'b0} ^ ((crc[7]^received) ? 8'h07 : 8'd0);
    wire [31:0] cfg = body[33:2];
    wire [1:0] phase = body[1:0];
    wire [3:0] gid = body[37:34];
    wire peer_ue = body[38];
    reg valid,previous_usable;
    reg [1:0] last_phase;
    reg [3:0] last_id;
    reg last_ue;
    reg [7:0] accepted_count,rejected_count;
    assign status={rejected_count,accepted_count,last_ue,last_id,last_phase,valid};
    wire control_frame = peer_ue != local_ue;
    // A UE echo may carry data only under the lead's currently valid lease.
    wire sidelink = listen_peers === 1'b1 && addressed && local_ue && peer_ue && valid && profile==cfg;
    wire supported = body[43:40]==4'b1011 && (!addressed || sender!=0) &&
                     cfg[1:0]!=3 && cfg[7:2]>=5 && cfg[7:2]<=50 &&
                     cfg[12:8]!=0 && cfg[14:13]!=3 && cfg[23:16]!=0 &&
                     cfg[26:24]!=0 && cfg[31:27]!=0 &&
                     phase < (3'd1 << cfg[14:13]);
    wire denied = local_ue && cfg[23:16]!=allowed_band;
    wire revoke = local_ue && valid && profile[23:16]!=allowed_band;
    wire continuation = previous_usable && source==sender && last_ue==peer_ue &&
                        last_id==gid && phase==last_phase+2'd1 && profile==cfg;
    always @(posedge clk) begin
        accepted<=0; changed<=0;
        if (rst) begin
            valid<=0; usable<=0; previous_usable<=0; crc<=0; profile<=0; source<=0; addressed<=0;
            accepted_count<=0; rejected_count<=0; last_phase<=0; last_id<=0; last_ue<=0;
        end else begin
            if (lost || revoke) begin valid<=0; usable<=0; previous_usable<=0; end
            if (frame_begin) begin crc<=0; usable<=0; end
            if (selected && odd) begin
                crc<=crc_next;
                if (!after_body) body<={body[42:0],received};
                if (end_body) addressed<=body[38];
                if (extension) address_bits<={address_bits[6:0],received};
                if (addressed ? last_long : last_short) begin
                    if (crc_next==0 && supported && (control_frame || sidelink) && !denied && !lost) begin
                        accepted<=1;
                        if (control_frame) begin
                            accepted_count<=accepted_count+1'b1;
                            valid<=1; changed<=!valid || profile!=cfg; profile<=cfg;
                        end
                        usable <= phase==0 || continuation;
                        previous_usable <= phase==0 || continuation;
                        source<=sender; last_id<=gid; last_phase<=phase; last_ue<=peer_ue;
                    end else begin
                        rejected_count<=rejected_count+1'b1; previous_usable<=0;
                        if (crc_next==0 && supported && control_frame && denied) valid<=0;
                    end
                end
            end
        end
    end
endmodule
