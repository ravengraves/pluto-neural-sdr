// kbnn_sc_sync: Schmidl & Cox frame detector for a sync symbol made of two identical halves (L = N/2).
//   P(d) = sum_{m<L} conj(r[d+m]) r[d+m+L],   R(d) = sum_{m<L} |r[d+m+L]|^2
// Detection when |P|^2 >= THR_Q8/256 * R^2 (both reduced to 18 bits). Within a window of
// SEARCH samples after the first crossing the last sample still above threshold is taken as the end
// of the plateau; the symbol start is reported at that sample minus MARGIN (so the FFT window sits
// inside the cyclic prefix). The fractional CFO estimate is angle(P)/pi subcarriers, output in turns
// per sample (Q32) ready for kbnn_nco_mixer: cfo_inc = angle_turns(P) * 2 / N.
// One sample per valid clock; the detector output `sync_pulse` refers to the sample presented
// `LAT` valid samples earlier (constant), reported as `sync_delay` for the caller.
//
// ctl_in (0 = the detector of builds <= 39, bit-exact): options added by the syncfix work (sim/golden/sc_sync_golden.py detect_ex)
//   [1:0]  gate g: 0 off; g = 1..3 require the second-half energy E2 = R >= E1 / 2^g, E1 = R delayed by L samples (one RAMB18).
//          Rejects the end-of-burst Schmidl-Cox spike: the first half is still in the burst, the second half already off it (E2 << E1).
//          A frame's sync symbol has E1 ~ E2; in an FDD stream the ramp in front of the plateau fails the gate (sync symbol -7 dB
//          below the data symbols) but the plateau passes, which is all the detector needs.
//   [2]    conf2: opening needs two consecutive above-threshold samples
//   [3]    adaptive end: the window is not a fixed SEARCH samples long. It runs until lq = log2(|P|^2/R^2) (table log, Q8) has been
//          more than DTHR below its running maximum for K samples (the steep falling edge of the plateau, whose height depends on
//          the SNR: c^2 with c = S/(S+N), sync symbol -7 dB below the frame), at most SEARCH_MAX samples. The start is referenced to
//          the last sample within DTHR of the maximum, so the timing follows the plateau height instead of a fixed threshold, and
//          the open threshold (thr_q8_in) can be as low as 0.1-0.2: detection down to ~1 dB sync-symbol SNR (frame ~8 dB).
//   [11:4] DTHR in Q8 log2 units (0 = DEFAULT_DTHR, 60 = ratio 0.84)       [13:12] K - 1 (1..4 samples below DTHR)
`timescale 1ns/1ps
module kbnn_sc_sync #(
    parameter integer LOGN = 10,
    parameter integer CP = 72,
    parameter integer THR_Q8 = 128,          // threshold on |P|^2/R^2 in 1/256 units (128 = 0.5)
    parameter integer SEARCH = 2 * 72 + 64,
    parameter integer SEARCH_MAX = SEARCH,   // longest window of the adaptive end rule (the caller's sample delay line must cover it)
    parameter integer DEFAULT_DTHR = 60,
    parameter integer PIPE_LAT = 4,          // pipeline registers counted as sample latency in sync_delay. The register stages are not
                                             // valid-gated, so on hardware (4-8 clocks per sample) they take no sample time: 4 = the
                                             // value tuned on air (builds <= 39); the cadence-1 testbench has 6 stages and sets 6
    parameter integer MARGIN = 8,
    parameter integer HOLDOFF = 13 * ((1 << LOGN) + CP)   // samples after a detection during which the metric is ignored: the rest of
                                              // the frame (13 symbols; the next sync symbol follows ~1,000 samples later). On air the
                                              // end of a frame produced a second detection that re-triggered the TDD node's burst.
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    input  wire signed [15:0] in_re,
    input  wire signed [15:0] in_im,
    input  wire               arm,           // allow a new detection
    input  wire [7:0]         thr_q8_in,     // runtime threshold (1/256 units); 0 = THR_Q8 parameter
    input  wire [7:0]         margin_in,     // runtime MARGIN (samples); 0 = MARGIN parameter
    input  wire [7:0]         sq_in,         // energy squelch: detect only while R > 2^sq_in (0 = off); R = sum of |r|^2 >> 9 over L
    input  wire [15:0]        ctl_in,        // detector options (see above); 0 = legacy behaviour
    output reg                sync_pulse,    // one valid-cycle pulse: symbol start was `sync_delay` samples ago
    output wire [LOGN:0]      sync_delay,
    output reg  signed [31:0] cfo_inc,       // turns/sample Q32 for derotation
    output reg  signed [31:0] metric_dbg
);
    localparam integer N = 1 << LOGN;
    localparam integer L = N / 2;
    localparam integer LAW = (LOGN - 1);

    // delay line of r by L samples (for conj(r[d]) term) -> actually we delay the products
    // store r[d] to form conj(r[d+m]) r[d+m+L]: need r L samples ago
    (* ram_style = "block" *) reg [31:0] rdl [0:L-1];
    integer ii;
    initial for (ii = 0; ii < L; ii = ii + 1) rdl[ii] = 32'd0;     // simulation: defined history during warm-up
    reg [LAW-1:0] wp;
    reg [31:0] r_old = 32'd0;      // r[d+m] (L samples ago)
    // Vivado 2025.2 rejected ram_style = block for this delay line ("Synth 8-6849 Infeasible attribute", 352 LUTs of distributed
    // RAM in builds 24-27) as long as the read address was the combinational wp+1 mux and r_old (packed into the DSP48 AREG by
    // the multipliers below) was the only register behind the RAM. With a registered read address (ra) and a dont_touch output
    // register (rdl_q) it maps to one RAMB18 (OOC 1,214 -> 747 LUT). ra is written one sample ahead (wp+3) so that, after the two
    // registers, r_old still holds the sample L back; bit-exact vs sim/golden/sc_sync_golden.py (make -C sim sc_sync).
    (* dont_touch = "yes" *) reg [31:0] rdl_q = 32'd0;
    reg [LAW-1:0] ra = {LAW{1'b0}};
    wire [LAW-1:0] wp_next = (wp == L - 1) ? {LAW{1'b0}} : wp + 1'b1;
    wire [LAW-1:0] wp_next3 = (wp >= L - 3) ? wp + 2'd3 - L : wp + 2'd3;
    always @(posedge clk) if (in_valid) begin rdl[wp] <= {in_re, in_im}; ra <= wp_next3; r_old <= rdl_q; end
    always @(posedge clk) if (in_valid) rdl_q <= rdl[ra];
    always @(posedge clk) begin
        if (rst) wp <= 0;
        else if (in_valid) wp <= wp_next;
    end
    // stage 1: products  p = conj(r_old) * r_new ; e = |r_new|^2
    reg v1;
    reg signed [32:0] p_re, p_im;
    reg [32:0] e_new;
    wire signed [15:0] ar = r_old[31:16], ai = r_old[15:0];
    always @(posedge clk) begin
        v1 <= in_valid & ~rst;
        if (in_valid) begin
            p_re <= ar * in_re + ai * in_im;
            p_im <= ar * in_im - ai * in_re;
            e_new <= in_re * in_re + in_im * in_im;
        end
    end
    // reduce products to 24 bits (>>9) to keep the L-deep delay line and accumulators narrow
    wire signed [23:0] p_re24 = p_re[32:9];
    wire signed [23:0] p_im24 = p_im[32:9];
    wire        [23:0] e_new24 = e_new[32:9];
    // delay line of products/energy by L for the sliding window subtraction
    (* ram_style = "block" *) reg [71:0] pdl [0:L-1];
    initial for (ii = 0; ii < L; ii = ii + 1) pdl[ii] = 72'd0;
    reg [LAW-1:0] pp;
    reg [71:0] p_old = 72'd0;
    wire [LAW-1:0] pp_next = (pp == L - 1) ? {LAW{1'b0}} : pp + 1'b1;
    always @(posedge clk) begin
        if (rst) pp <= 0;
        else if (v1) begin
            pdl[pp] <= {p_re24, p_im24, e_new24};
            p_old <= pdl[pp_next];
            pp <= pp_next;
        end
    end
    // stage 2: sliding sums
    reg v2;
    // |p24|, e24 <= 2^22 and L = 512 terms: |P| <= 2^31 (33 bit signed), R <= 2^31 (32 bit unsigned); exact
    reg signed [32:0] P_re, P_im;
    reg        [31:0] R;
    reg [LOGN:0] warm;             // ignore until the delay lines are full
    wire sub_old = (warm >= L);
    always @(posedge clk) begin
        v2 <= v1 & ~rst;
        if (rst) begin P_re <= 0; P_im <= 0; R <= 0; warm <= 0; end
        else if (v1) begin
            // one 3-input sum per accumulator; the old entry is subtracted once the product delay line has valid
            // history (warm >= L; always true once warm saturates at 2L + 4). Same values as the former two-branch form.
            if (warm < 2*L + 4) warm <= warm + 1'b1;
            P_re <= P_re + p_re24 - (sub_old ? $signed(p_old[71:48]) : 24'sd0);
            P_im <= P_im + p_im24 - (sub_old ? $signed(p_old[47:24]) : 24'sd0);
            R    <= R + e_new24 - (sub_old ? p_old[23:0] : 24'd0);
        end
    end
    // first-half energy of the window for the end-of-burst gate: E1(t) = R(t - L). A read-before-write block RAM of depth L
    // (write R, read the old value at the same address): one RAMB18.
    (* ram_style = "block" *) reg [31:0] edl [0:L-1];
    initial for (ii = 0; ii < L; ii = ii + 1) edl[ii] = 32'd0;
    reg [LAW-1:0] ep;
    reg [31:0] e1_q = 32'd0;
    wire [LAW-1:0] ep_next = (ep == L - 1) ? {LAW{1'b0}} : ep + 1'b1;
    always @(posedge clk) begin
        if (rst) ep <= 0;
        else if (v2) begin
            edl[ep] <= R;
            e1_q <= edl[ep];
            ep <= ep_next;
        end
    end
    // stage 3: block-floating reduction. Find the shift that brings R below 2^17 and apply it to P too
    // (|P| <= R by Cauchy-Schwarz, so P fits 18 signed bits after the same shift).
    reg v3;
    reg [5:0] sh;
    integer b;
    always @(*) begin
        sh = 0;
        for (b = 17; b < 32; b = b + 1) if (R[b]) sh = b - 16;
    end
    // the shift is split: the coarse part (sh & ~3) is applied and registered here (21 bits kept), the fine part
    // (sh & 3) in front of the stage-4 squares: (x >>> 4c) >>> f == x >>> (4c + f), so pr18/pi18/r18 are the same
    // values in the same clock as before (now wires of the stage-3 registers). Exact.
    reg signed [20:0] prc, pic;
    reg        [20:0] rc;
    reg        [1:0]  shf;
    wire [5:0] shc = {sh[5:2], 2'b00};
    always @(posedge clk) begin
        v3 <= v2 & ~rst;
        prc <= P_re >>> shc; pic <= P_im >>> shc; rc <= R >> shc; shf <= sh[1:0];
    end
    wire signed [20:0] prf = prc >>> shf;
    wire signed [20:0] pif = pic >>> shf;
    wire        [20:0] rf  = rc >> shf;
    wire signed [17:0] pr18 = prf[17:0];
    wire signed [17:0] pi18 = pif[17:0];
    wire        [17:0] r18  = rf[17:0];
    // on-air tuning (2026-10-24): with THR 0.5 the 0.5 crossing lies on the slow rising ramp and the 208-sample search
    // window ends inside the plateau, so the start inherits the ramp's noise (jitter std 24 samples, 40 % of frames beyond
    // the 24-sample re-sync threshold); THR 0.75 puts the crossing on the steep falling edge (std 4.7). The host writes
    // both through register 4 (TONE_AMP) bits [31:16].
    wire [7:0] thr_q8 = (thr_q8_in == 8'd0) ? THR_Q8[7:0] : thr_q8_in;
    wire [7:0] margin = (margin_in == 8'd0) ? MARGIN[7:0] : margin_in;
    reg v4;
    reg [36:0] pmag2;      // |P|^2
    reg [36:0] rthr;       // R^2 * THR
    reg signed [17:0] pr4, pi4;
    wire [35:0] r2 = r18 * r18;
    always @(posedge clk) begin
        v4 <= v3 & ~rst;
        pmag2 <= pr18 * pr18 + pi18 * pi18;
        rthr  <= r2[31:8] * thr_q8 + ((r2[33:32] * thr_q8) << 24);   // == (r2 >> 8) * thr_q8 (r2 < 2^34): 24 x 8 DSP + 2 x 8 logic
        pr4 <= pr18; pi4 <= pi18;
    end
    reg [35:0] R_d1, R_d2;                   // R aligned with pmag2/rthr (two stages later)
    reg [31:0] e1_d;                         // E1 = R delayed by L, aligned the same way (e1_q is the stage-3 value)
    always @(posedge clk) begin R_d1 <= R; R_d2 <= R_d1; e1_d <= e1_q; end
    wire sq_ok = (sq_in == 8'd0) || (R_d2 > (36'd1 << sq_in[5:0]));
    wire [1:0]  gate = ctl_in[1:0];
    wire [39:0] r_g = {4'd0, R_d2} << gate;
    wire gate_ok = (gate == 2'd0) || (r_g >= {8'd0, e1_d});          // E2 * 2^g >= E1
    wire above = (pmag2 >= rthr) && (r18 > 18'd64) && sq_ok && gate_ok;

    // log-domain ratio for the adaptive end rule: lq = lg(|P|^2) - 2 lg(R18) = log2(|P|^2 / R^2) in Q8, two more register stages.
    // lg(x) = 256 * msb(x) + LGT[the LGM bits below the msb] (midpoint table), bit-exact with sc_sync_golden.lg_q8.
    localparam integer LGM = 5;
    function [8:0] lgt;
        input [LGM-1:0] f;
        case (f)
            5'd0: lgt = 9'd6;
            5'd1: lgt = 9'd17;
            5'd2: lgt = 9'd28;
            5'd3: lgt = 9'd38;
            5'd4: lgt = 9'd49;
            5'd5: lgt = 9'd59;
            5'd6: lgt = 9'd68;
            5'd7: lgt = 9'd78;
            5'd8: lgt = 9'd87;
            5'd9: lgt = 9'd96;
            5'd10: lgt = 9'd105;
            5'd11: lgt = 9'd113;
            5'd12: lgt = 9'd122;
            5'd13: lgt = 9'd130;
            5'd14: lgt = 9'd138;
            5'd15: lgt = 9'd146;
            5'd16: lgt = 9'd154;
            5'd17: lgt = 9'd161;
            5'd18: lgt = 9'd169;
            5'd19: lgt = 9'd176;
            5'd20: lgt = 9'd183;
            5'd21: lgt = 9'd190;
            5'd22: lgt = 9'd197;
            5'd23: lgt = 9'd203;
            5'd24: lgt = 9'd210;
            5'd25: lgt = 9'd216;
            5'd26: lgt = 9'd223;
            5'd27: lgt = 9'd229;
            5'd28: lgt = 9'd235;
            5'd29: lgt = 9'd241;
            5'd30: lgt = 9'd247;
            5'd31: lgt = 9'd253;
            default: lgt = 9'd0;
        endcase
    endfunction
    function [13:0] lg37;                    // log2 of a 37-bit value, Q8 (0 -> 0)
        input [36:0] x;
        reg [5:0] m; reg [36:0] t; integer k;
        begin
            m = 0;
            for (k = 1; k < 37; k = k + 1) if (x[k]) m = k;
            t = x << (6'd36 - m);
            lg37 = (x == 37'd0) ? 14'd0 : {m, 8'd0} + lgt(t[35 -: LGM]);
        end
    endfunction
    function [12:0] lg18;                    // log2 of an 18-bit value, Q8
        input [17:0] x;
        reg [4:0] m; reg [17:0] t; integer k;
        begin
            m = 0;
            for (k = 1; k < 18; k = k + 1) if (x[k]) m = k;
            t = x << (5'd17 - m);
            lg18 = (x == 18'd0) ? 13'd0 : {m, 8'd0} + lgt(t[16 -: LGM]);
        end
    endfunction
    reg [13:0] lgr4, lgp5, lgr5;
    reg v5, v6, above5, above6;
    reg signed [17:0] pr5, pi5, pr6, pi6;
    reg signed [14:0] lq6;
    always @(posedge clk) begin
        lgr4 <= {lg18(r18), 1'b0};                                   // 2 lg(R18) = lg(R^2), aligned with pmag2
        v5 <= v4 & ~rst; lgp5 <= lg37(pmag2); lgr5 <= lgr4; above5 <= above; pr5 <= pr4; pi5 <= pi4;
        v6 <= v5 & ~rst; lq6 <= $signed({1'b0, lgp5}) - $signed({1'b0, lgr5}); above6 <= above5; pr6 <= pr5; pi6 <= pi5;
    end
    always @(posedge clk) if (v4) metric_dbg <= {pmag2[36:5]};

    // detector state machine (operates on valid cycles aligned with v6)
    wire        conf2    = ctl_in[2];
    wire        adaptive = ctl_in[3];
    wire [7:0]  dthr     = (ctl_in[11:4] == 8'd0) ? DEFAULT_DTHR[7:0] : ctl_in[11:4];
    wire [1:0]  kcode    = ctl_in[13:12];                                // K - 1
    reg searching;
    reg [LOGN:0] win_cnt;
    reg [LOGN:0] last_above;       // samples since the last above-threshold sample
    reg signed [17:0] best_pr, best_pi;
    reg armed;
    reg [15:0] holdoff;
    reg atan_go;
    reg prev_above;
    reg signed [14:0] lmax;        // adaptive rule: running maximum of lq in the window
    reg [2:0] below;               // adaptive rule: consecutive samples more than DTHR below lmax
    wire signed [15:0] lthr = $signed({lmax[14], lmax}) - $signed({8'd0, dthr});
    wire lq_ok = ($signed({lq6[14], lq6}) >= lthr);
    wire [2:0] below_n = lq_ok ? 3'd0 : below + 1'b1;
    wire open_ok = above6 && (!conf2 || prev_above);
    always @(posedge clk) begin
        sync_pulse <= 1'b0; atan_go <= 1'b0;
        if (rst) begin searching <= 1'b0; armed <= 1'b0; win_cnt <= 0; last_above <= 0; holdoff <= 0; prev_above <= 1'b0; below <= 0; end
        else begin
            if (arm) armed <= 1'b1;
            if (v6) begin
                prev_above <= above6;
                if (holdoff != 0) holdoff <= holdoff - 1'b1;
                if (!searching) begin
                    if (armed && open_ok && warm >= 2*L + 4 && holdoff == 0) begin
                        searching <= 1'b1; win_cnt <= 0; last_above <= 0; best_pr <= pr6; best_pi <= pi6; lmax <= lq6; below <= 0;
                    end
                end else begin
                    win_cnt <= win_cnt + 1'b1;
                    if (!adaptive) begin
                        if (above6) begin last_above <= 0; best_pr <= pr6; best_pi <= pi6; end
                        else last_above <= last_above + 1'b1;
                        if (win_cnt == SEARCH - 1) begin
                            // plateau ended `last_above` samples ago; the symbol start is MARGIN earlier
                            searching <= 1'b0; armed <= 1'b0; holdoff <= HOLDOFF;
                            sync_pulse <= 1'b1;
                            delay_r <= last_above + margin + LAT_FIXED;
                            atan_go <= 1'b1;
                        end
                    end else begin
                        if (lq6 > lmax) begin lmax <= lq6; best_pr <= pr6; best_pi <= pi6; end
                        below <= below_n;
                        if (below_n == {1'b0, kcode} + 3'd1 || win_cnt == SEARCH_MAX - 1) begin
                            // lq stayed DTHR below its maximum for K samples: the plateau ended `below_n` samples ago
                            searching <= 1'b0; armed <= 1'b0; holdoff <= HOLDOFF;
                            sync_pulse <= 1'b1;
                            delay_r <= below_n + margin + LAT_FIXED;
                            atan_go <= 1'b1;
                        end
                    end
                end
            end
        end
    end
    // sync_delay bookkeeping (valid samples): the metric for a window starting at d completes when the
    // input reaches d + N - 1; the pipeline from input to `above` is 4 registers (PIPE_LAT; 6 up to the state machine); the plateau end is the
    // symbol body start, so the first CP sample is CP earlier, and MARGIN moves the window into the CP.
    localparam integer LAT_FIXED = PIPE_LAT + (N - 1) + CP + 1;
    reg [LOGN:0] delay_r;
    assign sync_delay = delay_r;

    // CFO from the angle of P at the last above-threshold sample: eps = angle/pi subcarriers,
    // turns per sample = angle_turns * 2 / N
    wire        at_v;
    wire signed [23:0] at_ang;
    kbnn_cordic_atan #(.W(18), .AW(24), .ITER(16)) u_atan (
        .clk(clk), .in_valid(atan_go), .x(best_pr), .y(best_pi), .out_valid(at_v), .angle(at_ang));
    always @(posedge clk) begin
        if (rst) cfo_inc <= 32'sd0;
        else begin
            // angle in turns Q24 -> turns/sample Q32: * 2^8 * 2 / N  => shift left (9 - LOGN)
            if (at_v) cfo_inc <= (LOGN >= 9) ? ($signed({{8{at_ang[23]}}, at_ang}) >>> (LOGN - 9))
                                            : ($signed({{8{at_ang[23]}}, at_ang}) <<< (9 - LOGN));
        end
    end
endmodule
