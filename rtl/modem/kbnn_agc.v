// kbnn_agc: RX level meter and per-slot analog receive gain control through the AD9363 CTRL_IN pins (docs/TDD.md section 3.6).
// Sample domain.
//
// Level meter (RX_LEVEL, register 29): sum of |I| + |Q| of the raw ADC samples over the LEVEL_SAMPLES valid samples after each frame
// start event (ev: an accept / confirm of the detector, or a tracked start), latched at the end of the window (mean |I|+|Q| per
// sample = RX_LEVEL / LEVEL_SAMPLES). The same window counts the clipped samples (|I| or |Q| >= CLIP_THR).
// Gain loop (enable): the AD9363 runs in MGC with pin control (CTRL_IN0 pulse = gain index + pstep, CTRL_IN1 = - pstep, UG-570
// "MGC Overview"); this block keeps its own copy `cur` of the chip's index. A table holds one target index per entry (the nr: one per
// slot = one per ue; the ue: entry 0 for the nr's slots) and a miss counter.
//   measurement: a window that saw a frame (started by a detector event, or by a tracked start followed by a tracking measurement tr_v)
//     gives L = 4 log2(RX_LEVEL >> 10) (1.5 dB units of amplitude, two fraction bits); e = L - target; |e| <= HYST: no change, else
//     the index moves by -(e + e / 2) (~ -1.5 e dB, at most MAX_STEP) from the index the window was received with; CLIP_N clipped
//     samples: at least FA down (fast attack, also without a detected frame). A window without a tracked start (acquisition: the
//     detector may have fired on noise) raises the index at most to ramp_max. The entry's miss counter is cleared.
//   no frame: at the guard tick of a received slot the entry's miss counter counts up; every 2^MISS_W missed slots the index moves
//     one up, at most to ramp_max (re-acquisition, ~1 dB per 8 superframes); otherwise the index holds. ramp_max below the gain at
//     which the receiver's own noise reaches the target and the squelch (on air ~65 dB): above it a silent slot's noise would trigger
//     detections and the loop would regulate noise.
//   steps: at the guard tick before a received slot (kbnn_tdd_ctl: T0 samples into the last symbol before the slot) the pulse
//     sequencer moves `cur` towards that slot's entry by PSTEP per pulse (the chip's MGC inc / dec step), at most MAXP pulses of 2 HP
//     samples (MAXP PSTEP = 64 indices = the whole table in one guard), and zeroes the receiver input (blank)
//     until SETTLE samples after the last pulse; the gain never changes inside a frame. Without slot timing (go_free: the ue before
//     its reference) it steps right after each update of entry 0.
// enable = 0: cur and every entry follow seed (the host's start-up gain, seed <= idx_max), the pins stay low.
// Index drift: the pulses are relative, a lost pulse leaves cur off the chip's index by pstep. Inside the range that is harmless (every
// update is relative to the index the frame was received with, so the loop converges in shifted units); at the table ends the chip
// clamps: a pulse train that ends at an end of the table (0 or idx_max) sends one more pulse towards it (the chip saturates, cur
// stays), so cur and the chip meet again whenever a slot's gain reaches an end (at most one extra pulse per guard).
`timescale 1ns/1ps
module kbnn_agc #(
    parameter integer LEVEL_SAMPLES = 13 * 1096,
    parameter integer CLIP_THR = 1984,           // |x| of a clipped 12-bit ADC sample (full scale 2047)
    parameter integer CLIP_N = 8,                // clipped samples per window for the fast attack
    parameter integer FA = 10,                   // fast-attack step (index units, ~dB)
    parameter integer HP = 4,                    // pulse high / low time (samples; UG-570: >= 2 ClkRF)
    parameter integer MAXP = 32,                 // pulses per guard
    parameter integer SETTLE = 128,              // receiver input zeroed after the last pulse (samples)
    parameter integer MISS_W = 3,
    parameter integer PSTEP = 2,                 // index units per CTRL_IN pulse (= the chip's adi,mgc-inc/dec-gain-step)
    parameter integer HYST = 2,                  // L units (1.5 dB) without a change
    parameter integer MAX_STEP = 12              // index units per update
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               adc_v,
    input  wire signed [15:0] adc_i,
    input  wire signed [15:0] adc_q,
    output reg  [25:0]        rx_level,
    // loop configuration (quasi-static)
    input  wire               enable,
    input  wire [6:0]         seed,
    input  wire [6:0]         idx_max,
    input  wire [6:0]         ramp_max,          // the miss ramp's ceiling (<= idx_max)
    input  wire [5:0]         target,            // L units (1.5 dB)
    // frame events and slot timing (kbnn_rx_top, kbnn_tdd_ctl)
    input  wire               ev,                // a window starts: detector event or tracked start
    input  wire               ev_trk,            //   it is a tracked start (valid only with a tracking measurement)
    input  wire               tr_v,
    input  wire [4:0]         ev_peer,           // entry of the window's slot
    input  wire               adv,
    input  wire               tick,              // guard tick: the current slot ends, the next one starts after the guard
    input  wire               cur_rx,            //   the current slot is received (miss accounting)
    input  wire [4:0]         cur_peer,
    input  wire               nxt_rx,            //   the next slot is received (step towards its entry)
    input  wire [4:0]         nxt_peer,
    input  wire               go_free,           // no slot timing: step after each update of entry 0
    output wire [3:0]         ctrl_in,           // AD9363 CTRL_IN[3:0]: [0] Rx1 gain up, [1] Rx1 gain down
    output wire               blank,             // zero the receiver input (pulses + SETTLE)
    output wire [31:0]        stat               // {[31:20] pulses (wrap), last update: [19:13] new index, [12:8] entry, [7] fast attack; [6:0] cur}
);
    // The host may change seed and assert enable in the same write. Finish a full table sweep before any pulse or update;
    // otherwise an entry left from the previous seed can move the physical gain to that stale value on the first slot tick.
    reg [6:0] seed_q;
    reg [5:0] init_left;
    wire active = enable && (init_left == 6'd0) && (seed == seed_q);
    always @(posedge clk) begin
        seed_q <= seed;
        if (rst || !enable || seed != seed_q) init_left <= 6'd32;
        else if (init_left != 6'd0) init_left <= init_left - 1'b1;
    end
    // ---------------------------------------------------------------- level meter
    wire [11:0] abs_i = adc_i[15] ? -adc_i[11:0] : adc_i[11:0];
    wire [11:0] abs_q = adc_q[15] ? -adc_q[11:0] : adc_q[11:0];
    wire        clip = (abs_i >= CLIP_THR) || (abs_q >= CLIP_THR);
    reg [25:0] acc; reg [13:0] cnt; reg m_on, m_val, m_trk, m_done; reg [3:0] m_clip; reg [4:0] m_peer; reg [6:0] m_base;
    reg [6:0] cur;
    always @(posedge clk) begin
        m_done <= 1'b0;
        if (rst) begin rx_level <= 26'd0; m_on <= 1'b0; end
        else if (ev) begin
            acc <= 26'd0; cnt <= 14'd1; m_on <= 1'b1; m_val <= !ev_trk; m_trk <= ev_trk; m_clip <= 4'd0; m_peer <= ev_peer; m_base <= cur;
        end else if (m_on) begin
            if (tr_v) m_val <= 1'b1;
            if (adc_v) begin
                if (cnt != LEVEL_SAMPLES) begin
                    acc <= acc + abs_i + abs_q; cnt <= cnt + 1'b1;
                    if (clip && m_clip != 4'hF) m_clip <= m_clip + 1'b1;
                end else begin rx_level <= acc; m_on <= 1'b0; m_done <= 1'b1; end
            end
        end
    end
    // L = 4 log2(rx_level >> 10): leading one of bits [25:10] and the two bits below it. The update is pipelined (L, then the new index:
    // rx_level -> L -> step -> clamp -> table missed the sample clock by 0.6 ns in one stage)
    reg [5:0] lv; integer b;
    always @(*) begin
        lv = 6'd0;
        for (b = 12; b <= 25; b = b + 1) if (rx_level[b]) lv = {b[3:0] - 4'd10, rx_level[b-1 -: 2]};
    end
    // ---------------------------------------------------------------- update
    // table: {index[6:0], miss[MISS_W-1:0]}, one port: address = the update's entry, else the tick's (current, then next) entry
    (* ram_style = "distributed" *) reg [7+MISS_W-1:0] tab [0:31];
    reg m_d1, m_d2, fast; reg [5:0] lv_q; reg [4:0] u_peer; reg [6:0] u_base, u_top; reg [6:0] n_idx;
    wire signed [6:0] e = {1'b0, lv_q} - {1'b0, target};
    wire signed [7:0] dd = e + (e >>> 1);                                  // ~1.5 e
    wire signed [7:0] dlim = (dd > MAX_STEP) ? MAX_STEP : (dd < -MAX_STEP) ? -MAX_STEP : dd;
    wire signed [7:0] dfa = (fast && dlim < FA) ? FA : dlim;                // index down by dfa
    wire        hold = !fast && (e <= HYST) && (e >= -HYST);
    wire signed [8:0] nx = $signed({2'b00, u_base}) - (hold ? 9'sd0 : {dfa[7], dfa});
    always @(posedge clk) begin
        m_d1 <= m_done && (m_val || m_clip >= CLIP_N); lv_q <= lv; fast <= (m_clip >= CLIP_N); u_peer <= m_peer; u_base <= m_base;
        u_top <= m_trk ? idx_max : (m_base > ramp_max) ? m_base : ramp_max;                  // the ceiling of this update
        m_d2 <= m_d1 && !rst; n_idx <= nx[8] ? 7'd0 : (nx > $signed({2'b00, u_top})) ? u_top : nx[6:0];
    end
    reg tk_pend, tk_ph, go_q; reg [4:0] ini; reg [6:0] go_idx;
    wire upd = m_d2 && active;
    wire [4:0] t_addr = upd ? u_peer : tk_ph ? nxt_peer : cur_peer;
    wire [7+MISS_W-1:0] t_rd = tab[t_addr];
    wire [6:0] t_idx = t_rd[7+MISS_W-1:MISS_W]; wire [MISS_W-1:0] t_miss = t_rd[MISS_W-1:0];
    // one write port: initialisation sweep (disabled), update, miss count of the ending slot
    wire        tk_now = tk_pend && !tk_ph && !upd;
    wire        w_en = !active || upd || (tk_now && cur_rx);
    wire [4:0]  w_addr = !active ? ini : t_addr;
    wire [6:0]  w_idx = !active ? seed : upd ? n_idx : (&t_miss && t_idx < ramp_max) ? t_idx + 1'b1 : t_idx;
    wire [MISS_W-1:0] w_miss = (!active || upd) ? {MISS_W{1'b0}} : t_miss + 1'b1;
    always @(posedge clk) if (w_en) tab[w_addr] <= {w_idx, w_miss};
    reg [4:0] st_e; reg [6:0] st_i; reg st_f; reg [11:0] n_pul;
    assign stat = {n_pul, st_i, st_e, st_f, cur};
    always @(posedge clk) begin
        go_q <= 1'b0;
        if (rst) begin ini <= 5'd0; st_f <= 1'b0; st_e <= 5'd0; st_i <= 7'd0; end
        if (rst || !active) begin
            if (!rst) ini <= ini + 1'b1;
            tk_pend <= 1'b0; tk_ph <= 1'b0;
        end else begin
            if (tick) tk_pend <= 1'b1;
            if (upd) begin
                st_f <= fast; st_e <= u_peer; st_i <= n_idx;
                if (go_free && u_peer == 5'd0) begin go_q <= 1'b1; go_idx <= n_idx; end
            end else if (tk_now) tk_ph <= 1'b1;        // the current slot's miss count is written now; next clock: the next slot's entry
            else if (tk_ph) begin tk_ph <= 1'b0; tk_pend <= tick; go_q <= nxt_rx; go_idx <= t_idx; end
        end
    end
    // ---------------------------------------------------------------- pulse sequencer
    reg [6:0] tgt; reg p_on, p_hi, p_up, xtra; reg [2:0] hp; reg [5:0] np; reg [7:0] stl;
    wire [7:0] cur_p = cur + PSTEP, tgt_p = tgt + PSTEP;
    wire at_top = (tgt == idx_max) && (cur == idx_max), at_bot = (tgt == 7'd0) && (cur == 7'd0);    // end resync (header)
    wire want_up = (cur_p <= {1'b0, tgt}) || ((tgt == idx_max) && (cur < idx_max)) || (at_top && !xtra), want_dn = ({1'b0, cur} >= tgt_p) || ((tgt == 7'd0) && (cur != 7'd0)) || (at_bot && !xtra);
    always @(posedge clk) begin
        if (rst) n_pul <= 12'd0;
        if (rst || !active) begin cur <= seed; p_on <= 1'b0; p_hi <= 1'b0; stl <= 8'd0; end
        else begin
            if (go_q) begin tgt <= go_idx; p_on <= 1'b1; np <= 6'd0; hp <= 3'd0; p_hi <= 1'b0; xtra <= 1'b0; end
            else if (p_on && adv) begin
                if (hp != 3'd0) hp <= hp - 1'b1;
                else if (p_hi) begin p_hi <= 1'b0; hp <= HP - 1; end                    // low half of the pulse
                else if (np != MAXP && (want_up || want_dn)) begin                         // next pulse
                    p_hi <= 1'b1; p_up <= want_up; hp <= HP - 1; np <= np + 1'b1; xtra <= at_top || at_bot;
                    cur <= want_up ? ((cur_p > {1'b0, idx_max}) ? idx_max : cur_p[6:0]) : ((cur < PSTEP) ? 7'd0 : cur - PSTEP); n_pul <= n_pul + 1'b1;
                end else begin p_on <= 1'b0; stl <= (np != 6'd0) ? SETTLE : 8'd0; end
            end else if (stl != 8'd0 && adv) stl <= stl - 1'b1;
        end
    end
    assign ctrl_in = {2'b00, p_hi && !p_up, p_hi && p_up};
    assign blank = (p_on && np != 6'd0) || (stl != 8'd0);
endmodule
