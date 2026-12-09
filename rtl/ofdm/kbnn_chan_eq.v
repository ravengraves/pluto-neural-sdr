// kbnn_chan_eq: pilot-based channel estimation, common-phase tracking and MMSE equalisation of one
// OFDM symbol (used subcarriers u = 0..USED-1 in natural order, read from a symbol RAM).
//
// Pilot pattern: u is a pilot of symbol l when (u mod 12) == 3*(l mod 4); pilot value is QPSK from
// kbnn_gold_seq (c_init = (2^10*(14*slot+l+1))*2+1, bits (c(2u), c(2u+1))), +-5793 per axis.
// Fixed point: Y, P s16 (1.0 = 8192). LS estimate h = (Y*conj(P)) >>> 13, saturated to s18 (Q2.13).
// Table HRAM[m] holds the channel at comb positions u = 3m (each comb position gets a pilot once per
// four symbols, m mod 4 == l mod 4).
// Pass 1: ls[m] = LS at this symbol's pilots; C = sum ls[m]*conj(HRAM[m]) over those combs (which were
//   last updated four symbols ago; the old entry is read just before ls[m] is written over it, so no
//   second table is needed). angle(C)/4 is the per-symbol common phase drift; it is smoothed (alpha 1/4)
//   into `drift` once the table has been filled by four symbols.
// Pass 2: comb entry m is HRAM[m] as is for this symbol's pilot combs or rotated by drift*age,
//   age = (l - m) mod 4 (R^1..R^3 from the sin/cos ROM); linear interpolation to u = 3m+1, 3m+2
//   ((2a+b)/3, (a+2b)/3, x21845>>16; |result| < 2^17, never saturates).
//   X = Y*conj(H) * recip(|H|^2 + sigma2 + 1) >> (46-s), s16; w = ((|H|^2 >> 18) * w_scale) >> 8.
//   The final product uses the top 25 bits of the numerator and an 18-bit reciprocal mantissa; the
//   rounding constant 2^(27-s) is added in the multiplier's post-adder, the variable shift (28-s) only
//   produces the 16 result bits plus an overflow flag (s16 saturation); it is split into a coarse shift by a
//   multiple of 4 (stage r2) and a fine 0..3 shift merged with the saturation (output stage).
// Multipliers: two shared complex multipliers without operand muxes (A: Y*conj(P) in pass 1 / Y*conj(H)
// in pass 2, both fed from the g-stage registers; B: HRAM*conj(LS) correlation in pass 1 / table rotation
// in pass 2, the table read is the a operand in both), |H|^2, two interpolation and two output products,
// one weight product: 19 DSP48. The symbol RAM is read when the Y value is needed (pass 1: at issue;
// pass 2: four stages later), so Y is not pipelined through the interpolation stages.
// ~2*USED + 53 clocks per symbol on the processing clock. Bit-exact mirror: sim/golden/chan_eq_golden.py.
// Noise estimate (2026-10-26, outputs noise_acc / sig_acc; does not change any other output): the residual of this symbol's
// pilot LS estimates against the table entries they overwrite, after the best common rotation e^(j theta),
//   sum_m |ls_m - e^(j theta) h_m|^2 = sum |ls_m|^2 + sum |h_m|^2 - 2 |C|      (minimum over theta, theta = angle(C)),
// is formed from the correlation C that pass 1 accumulates anyway: |C| is the CORDIC's final x register (K * |C_norm|) times
// 1/K (one DSP), shifted back by the normalisation count; the energies D = sum |ls|^2 + |h_old|^2 are accumulated by one
// time-shared squaring DSP (4 squares per pilot, pilots are >= 12 clocks apart). Per symbol with a full table and sym_l >= 5
// (all references from the same frame): noise_acc = max(0, (D >> 10) - (2|C| >> 10)), sig_acc = D >> 11, both updated
// together (noise_valid pulse), held otherwise. Register units: per pilot E|residual|^2 = 2 sigma2 + channel change, so
//   sigma2 (Q4.26, units of |H|^2) ~= noise_acc * 1024 / (2 * NPIL),  NPIL = USED / 12 pilots per symbol (52),
//   mean pilot |H|^2 ~= sig_acc * 2048 / (2 * NPIL) - sigma2  (host/pluto_modem_test.py calibrate_sigma2).
// Active band (2026-10-28, asymmetric FDD: input `band`, the 8 subcarrier groups of the RE mask, contiguous; 8'hFF = all = the
// behaviour above, bit-exact): only pilots on combs m_lo..m_hi (the band's comb positions, 26 per group) are used: outside the band
// no LS estimate is written to the table and nothing enters the correlation C or the noise estimator (the narrow control link
// transmits no pilots there). Pass 2 holds the last in-band comb for the two subcarriers above it (the same edge rule as at the
// top of the full band), so no in-band RE is interpolated towards an out-of-band entry. Out-of-band REs are still produced (from
// stale table entries); the deframer drops them through the band-restricted RX mask.
// (The FDD narrow-band timing estimate of 2026-10-28, ta_tau / state S_TA, is gone with the timing loop it fed: TDD re-acquires every
// burst on the full-band sync TS.)
// Pilot pattern (2026-10-28, TDD, docs/TDD.md section 2; input rs, quasi-static): rs = RS density, the classes refreshed by a data
// symbol: comb4 (class l mod 4, P = 4, the rule above), comb2 (classes l mod 2 and l mod 2 + 2, P = 2). The sync symbol (sym_l 0, Gold
// QPSK +-8192 on the even subcarriers k) is a training symbol, so class c has age a_c = min((l - c) mod P, l); a class with a_c = 0 is
// a pilot class. Pass 2 rotates class c by R_c = e^(j a_c drift) (one sin/cos lookup per class with a_c > 0), the drift target is
// angle(C) / P, updated only when the overwritten entries are P symbols old (l > P), the noise estimate needs l >= P + 2, and the
// table fill counts the refreshed classes. The training symbol replaces pass 1 by the TS estimate: the LS of every known RE (shift 14
// for the +-8192) passes a three-RE window, and at u = 3m + 1 comb m (in band) is written with (LS[3m-1] + 2 LS[3m] + LS[3m+1]) >> 2
// if all three are known, LS[3m] if it is, (LS[3m-1] + LS[3m+1]) >> 1 if both neighbours are, else the known neighbour; no
// correlation, no drift / noise update, the table counts as full; the symbol then ends (`done`, no outputs). (v0x0007_2000: comb1, the
// full TS on data symbol 1, the patterns without the sync TS and the burst-start rebase they needed are gone.)
`timescale 1ns/1ps
module kbnn_chan_eq #(
    parameter integer LOGN = 10,
    parameter integer USED = 624,
    parameter integer HISTORY = 0
) (
    input  wire               clk,
    input  wire               rst,
    output reg                rd_en,
    output reg  [LOGN-1:0]    rd_k,
    input  wire [31:0]        rd_data,          // {Y_re, Y_im} s16, one cycle after rd_en
    input  wire               start,
    input  wire [3:0]         sym_l,
    input  wire [7:0]         band,             // active subcarrier groups (quasi-static, 8'hFF = full width)
    input  wire               rs,               // pilot pattern (quasi-static, header): RS density 0 comb4, 1 comb2
    input  wire [7:0]         slot,
    input  wire [31:0]        sigma2,           // Q4.26 (units of |H|^2)
    input  wire [15:0]        w_scale,          // Q8.8
    input  wire               table_reset,
    output reg                busy,
    output reg                done,
    output reg                out_valid,
    output reg  [15:0]        out_u,
    output reg                out_is_pilot,
    output reg  signed [15:0] out_re,
    output reg  signed [15:0] out_im,
    output reg  [15:0]        out_w,
    output reg  signed [17:0] out_h_re,
    output reg  signed [17:0] out_h_im,
    output reg  signed [15:0] cpe_angle,
    // BNN feature port (docs/BNN_DEC_INTERFACE.md): while idle the table read address follows ext_raddr and the entry
    // appears on ext_rdata three clocks later ({re, im} s18); drift_o / table_filled expose the tracking state
    input  wire [$clog2((USED + 2) / 3)-1:0] ext_raddr,
    output wire [35:0]        ext_rdata,
    output wire signed [15:0] drift_o,
    output wire               table_filled,
    // pilot noise estimate (see header): updated once per symbol (noise_valid pulse) when the table is full and sym_l >= 5
    output reg  [31:0]        noise_acc,
    output reg  [31:0]        sig_acc,
    output reg                noise_valid,
    input  wire               history_enable,
    output wire [138:0]       history_features
);
    localparam integer N = 1 << LOGN;
    localparam integer NCOMB = (USED + 2) / 3;
    localparam integer CAW = $clog2(NCOMB);
    // sym_l sampled with start (it is constant while busy): the rotation select feeding multiplier B's operand otherwise routed from
    // the caller's symbol register (full build 2026-10-28: 5.6 ns of route, -0.47 ns)
    reg [3:0] syml;
    always @(posedge clk) if (start) syml <= sym_l;
    localparam [3:0] S_IDLE = 4'd0, S_P1 = 4'd1, S_ANG = 4'd2, S_PREP0 = 4'd3, S_PREP1 = 4'd4, S_P2 = 4'd5, S_ROT = 4'd6, S_PREP2 = 4'd7, S_PREP3 = 4'd8, S_PREPX = 4'd9, S_HISTORY = 4'd10, S_HISTORY_WAIT = 4'd11;
    reg [3:0] state;

    // ------------------------------------------------------------------ functions
    function signed [17:0] sat18; input signed [35:0] v;
        begin if (v > 36'sd131071) sat18 = 18'sd131071; else if (v < -36'sd131072) sat18 = -18'sd131072; else sat18 = v[17:0]; end
    endfunction
    // rotation result from the shared multiplier B product (h * R, Q1.15 R): round and saturate
    function signed [17:0] rot_rnd; input signed [36:0] prod;
        reg signed [36:0] t; begin t = (prod + 37'sd16384) >>> 15; rot_rnd = sat18(t[35:0]); end
    endfunction
    // linear interpolation (2a+b)/3, (a+2b)/3 as x21845 >> 16, split over three pipeline stages
    function signed [20:0] interp_t; input signed [17:0] a, b; input [1:0] u3;
        begin interp_t = (u3 == 2'd1) ? (2 * a + b) : (a + 2 * b); end
    endfunction
    // q = t * 21845 (21 x 16 bits); |t| <= 3*2^17 so |(q + 2^15) >> 16| < 2^17: no saturation needed
    function signed [17:0] interp_rnd; input signed [36:0] q;
        reg signed [36:0] r; begin r = (q + 37'sd32768) >>> 16; interp_rnd = r[17:0]; end
    endfunction
    function pilot_of_m; input [CAW-1:0] m; begin pilot_of_m = pm[m[1:0]]; end endfunction
    function [LOGN-1:0] k_of; input [15:0] uu; begin k_of = (uu < USED/2) ? (N - USED/2 + uu) : (uu - USED/2 + 1); end endfunction

    // ------------------------------------------------------------------ channel table (1 write + 1 read port)
    // block RAM (one RAMB18) with a two-cycle read: BRAM output latch h_q, then the dont_touch register h_rdata (else
    // Vivado packs the read register into multiplier B's input register and falls back to 192 LUTRAM). The read
    // address is issued one cycle earlier than with the former one-cycle LUTRAM read, so h_rdata is valid in the
    // same pipeline stages as before (pass 1: b instead of b2; pass 2: one RE ahead; prep: extra state S_PREPX).
    (* ram_style = "block" *) reg [35:0] hram [0:NCOMB-1];
    integer ii;
    initial for (ii = 0; ii < NCOMB; ii = ii + 1) hram[ii] = 36'd0;
    reg [CAW-1:0] h_raddr;
    reg [35:0] h_q;
    (* dont_touch = "yes" *) reg [35:0] h_rdata;
    reg        h_we; reg [CAW-1:0] h_waddr;
    reg signed [17:0] c_ls_re, c_ls_im;          // LS estimate of the current pilot (pass 1), also the table write data
    always @(posedge clk) begin
        if (h_we) hram[h_waddr] <= {c_ls_re, c_ls_im};
        h_q <= hram[h_raddr];
        h_rdata <= h_q;
    end
    reg [2:0] table_fill;
    assign ext_rdata = h_rdata;
    assign table_filled = (table_fill >= 3'd4);

    // ------------------------------------------------------------------ pilot sequence
    reg        g_load, g_adv;
    wire       g_ready;
    wire [1:0] g_bits;
    wire [30:0] c_init = ((31'd1 << 10) * (14 * slot + syml + 1)) * 2 + 1;
    kbnn_gold_seq u_gold (.clk(clk), .rst(rst), .load(g_load), .c_init(c_init), .advance(g_adv), .ready(g_ready), .bits(g_bits));
    // pilot pattern of the symbol (header), registered one clock after start (the first issue waits for the Gold warm-up)
    reg [3:0] pm; reg [7:0] cage; reg sync_s, upd_ok, nz_ok; reg [1:0] shp; reg [2:0] npm;
    wire [1:0] per_m1 = rs ? 2'd1 : 2'd3;                                         // P - 1

    function [1:0] age_of; input [1:0] c;
        reg [1:0] a;
        begin
            a = (syml[1:0] - c) & per_m1;
            age_of = ({2'b00, a} > syml) ? syml[1:0] : a;
        end
    endfunction
    integer pc;
    always @(posedge clk) begin
        for (pc = 0; pc < 4; pc = pc + 1) begin cage[2*pc +: 2] <= age_of(pc); pm[pc] <= (age_of(pc) == 2'd0); end
        sync_s <= (syml == 4'd0);
        shp    <= rs ? 2'd1 : 2'd2;                                             // log2 P
        upd_ok <= (syml > {2'b00, per_m1});
        nz_ok  <= (syml >= {2'b00, per_m1} + 4'd2);
        npm    <= {2'b00, age_of(2'd0) == 2'd0} + (age_of(2'd1) == 2'd0) + (age_of(2'd2) == 2'd0) + (age_of(2'd3) == 2'd0);
    end
    wire signed [17:0] p_amp = sync_s ? 18'sd8192 : 18'sd5793;
    wire signed [17:0] p_re = g_bits[0] ? -p_amp : p_amp;
    wire signed [17:0] p_im = g_bits[1] ? -p_amp : p_amp;

    // ------------------------------------------------------------------ issue counters
    reg [15:0] u; reg [3:0] u12; reg [1:0] u3; reg [CAW-1:0] um;
    wire is_pilot_u = (u3 == 2'd0) && pm[um[1:0]];
    wire kn_u = (u < USED / 2) ? !u[0] : u[0];                             // TS pass: known RE (even subcarrier k)
    // band edges in comb units (registered, quasi-static)
    localparam integer GCOMB = NCOMB / 8;
    reg [2:0] b_lo, b_hi; integer bi;
    always @(*) begin
        b_lo = 3'd0; b_hi = 3'd7;
        for (bi = 7; bi >= 0; bi = bi - 1) if (band[bi]) b_lo = bi;
        for (bi = 0; bi < 8; bi = bi + 1) if (band[bi]) b_hi = bi;
    end
    reg [CAW-1:0] m_lo, m_hi;
    always @(posedge clk) begin
        m_lo <= (band == 8'hFF) ? {CAW{1'b0}} : GCOMB * b_lo;
        m_hi <= (band == 8'hFF) ? NCOMB - 1 : GCOMB * b_hi + GCOMB - 1;
    end
    wire [CAW-1:0] um_next = (um + 1 < NCOMB) ? um + 1'b1 : um;
    wire clamp_next = (um + 1 >= NCOMB) || (um == m_hi);
    wire [CAW-1:0] um_n1 = (u3 == 2'd2) ? um + 1'b1 : um;                        // um of the next issued RE
    wire [CAW-1:0] um_n1_next = (um_n1 + 1 < NCOMB) ? um_n1 + 1'b1 : um_n1;      // its table read address

    // ------------------------------------------------------------------ pass 1 pipeline
    reg a_v, a_pilot; reg [CAW-1:0] a_m;
    reg a2_v, a2_pilot; reg [CAW-1:0] a2_m;
    reg b_v, b_pilot; reg [CAW-1:0] b_m;
    reg b2_v, b2_pilot; reg [CAW-1:0] b2_m;
    reg b3_v, b3_pilot; reg [CAW-1:0] b3_m;
    wire b3_inb = (b3_m >= m_lo) && (b3_m <= m_hi);   // the pilot lies in the active band
    // TS pass: u mod 3 along the pass-1 pipeline, the LS window of the two previous REs, the estimate
    reg [1:0] a_u3, a2_u3, b_u3, b2_u3, b3_u3;
    reg signed [17:0] ts_l1re, ts_l1im, ts_l2re, ts_l2im; reg ts_k1, ts_k2;
    wire signed [17:0] ts_lsre = sat18(cma_re >>> (sync_s ? 14 : 13)), ts_lsim = sat18(cma_im >>> (sync_s ? 14 : 13));
    function signed [17:0] ts_est; input signed [17:0] a, b, c; input ka, kb, kc;
        reg signed [19:0] t;
        begin
            if (ka && kb && kc) begin t = ($signed({{2{a[17]}}, a}) + $signed({b[17], b, 1'b0}) + $signed({{2{c[17]}}, c})) >>> 2; ts_est = t[17:0]; end
            else if (kb) ts_est = b;
            else if (ka && kc) begin t = ($signed({{2{a[17]}}, a}) + $signed({{2{c[17]}}, c})) >>> 1; ts_est = t[17:0]; end
            else if (ka) ts_est = a;
            else ts_est = c;
        end
    endfunction
    reg c_v, c2_v, c3_v;
    reg signed [42:0] C_re, C_im;                // sum of 52 products of 37 bits
    reg p1_done, p2_done;

    // ------------------------------------------------------------------ angle / rotation
    reg at_go; wire at_v; wire signed [15:0] at_ang; wire [18:0] at_mag;
    // C is block-normalised in S_ANG (both components shifted left together until one of them uses bit 41,
    // at most 42 shifts; the angle is invariant under the common scale), so 18 bits C[42:25] carry >= 16
    // significant bits and an 18-bit CORDIC with a 20-bit angle accumulator suffices.
    reg [5:0] norm_cnt; reg norm_busy;
    wire norm_more = (C_re[42] == C_re[41]) && (C_im[42] == C_im[41]) && (norm_cnt != 6'd42);
    // the normalisation shift C + C shares the accumulators' adders (operand mux, C_im: C + ~cmb + 1 = C - cmb)
    wire        c_sh = (state == S_ANG);
    wire signed [42:0] c_re_sum = C_re + (c_sh ? C_re : {{6{cmb_re[36]}}, cmb_re});
    wire signed [42:0] c_im_sum = C_im + (c_sh ? C_im : ~{{6{cmb_im[36]}}, cmb_im}) + {42'd0, ~c_sh};
    kbnn_cordic_atan #(.W(18), .AW(16), .ITER(14), .ZW(20), .NEG1C(1)) u_atan (.clk(clk), .in_valid(at_go),
                                                           .x(C_re[42:25]), .y(C_im[42:25]),
                                                           .out_valid(at_v), .angle(at_ang), .mag(at_mag));
    wire sc_v; wire signed [15:0] rot_c, rot_s;
    reg  sc_go; reg [15:0] sc_ang;
    kbnn_sincos u_sc (.clk(clk), .in_valid(sc_go), .angle(sc_ang), .out_valid(sc_v), .cos_o(rot_c), .sin_o(rot_s));
    reg use_rot;
    reg signed [15:0] drift;                 // turns, Q16 (per symbol)
    assign drift_o = drift;
    reg signed [15:0] R_re [0:3];            // R^age, R[0] = 1
    reg signed [15:0] R_im [0:3];
    reg [1:0] rot_k; reg [1:0] rot_wait;
    reg signed [17:0] h0_re, h0_im;
    reg hist_active, hist_build;
    wire hist_done;
    wire [35:0] hist_data;
    wire [CAW-1:0] hist_feature_addr = r2_u[9:0] / 3;
    // For unsupported profiles preserve the conventional estimator exactly.
    always @(posedge clk) begin
        if (rst) hist_active <= 0;
        else if (start) hist_active <= HISTORY && history_enable && band == 8'hff && !rs && sym_l != 0;
    end
    generate if (HISTORY) begin : hist
        kbnn_pilot_history #(.NCOMB(NCOMB),.AW(CAW)) u_history (
            .clk(clk),.rst(rst || table_reset),.start_symbol(start),
            .enable(history_enable && band==8'hff && !rs),.symbol(sym_l),
            .prior_drift(drift),.raw_we(h_we),.raw_addr(h_waddr),.raw_data({c_ls_re,c_ls_im}),
            .pilot_update(c_v),.old_data(h_rdata),.build(hist_build),
            .ages(cage),.rot_re({R_re[3],R_re[2],R_re[1],R_re[0]}),
            .rot_im({R_im[3],R_im[2],R_im[1],R_im[0]}),
            .done(hist_done),.read_addr(h_raddr),.smooth_data(hist_data),
            .feature_addr(hist_feature_addr),.feature_data(history_features)
        );
    end else begin : no_hist
        assign hist_done=1'b1;
        assign hist_data=36'd0;
        assign history_features=139'd0;
    end endgenerate
    wire [35:0] data_h = hist_active ? hist_data : h_rdata;


    // ------------------------------------------------------------------ pass 2 pipeline
    reg d_v, d_pilot, d_comb, d_clamp; reg [15:0] d_u; reg [1:0] d_u3; reg [CAW-1:0] d_m;
    reg d2_v, d2_pilot, d2_comb, d2_clamp; reg [15:0] d2_u; reg [1:0] d2_u3; reg [CAW-1:0] d2_m;
    reg e_v, e_pilot; reg [15:0] e_u; reg [1:0] e_u3;
    reg e_comb, e_clamp, e_pnext; reg [CAW-1:0] e_m; reg [35:0] e_hn;
    reg e2_v, e2_pilot; reg [15:0] e2_u; reg [1:0] e2_u3;
    reg e2_comb, e2_clamp, e2_pnext; reg [35:0] e2_hn;
    reg signed [17:0] ha_re, ha_im, hb_re, hb_im;
    reg f_v, f_pilot; reg [15:0] f_u; reg [1:0] f_u3;
    reg fm_v, fm_pilot, fm_sel0; reg [15:0] fm_u; reg signed [17:0] fm_a_re, fm_a_im; reg signed [20:0] fm_t_re, fm_t_im;
    reg fq_v, fq_pilot, fq_sel0; reg [15:0] fq_u; reg signed [17:0] fq_a_re, fq_a_im; reg signed [36:0] fq_q_re, fq_q_im;
    reg g_v, g_pilot; reg [15:0] g_u; reg [31:0] g_y; reg signed [17:0] g_h_re, g_h_im;
    reg h_v, h_pilot; reg [15:0] h_u; reg [35:0] h_den; reg [17:0] h_mag18;
    reg signed [17:0] h_h_re, h_h_im;
    wire signed [35:0] magsum = g_h_re * g_h_re + g_h_im * g_h_im;
    wire rc_v; wire [24:0] rc_m; wire [5:0] rc_s;
    kbnn_recip u_rc (.clk(clk), .in_valid(h_v), .d(h_den), .out_valid(rc_v), .m(rc_m), .s(rc_s));
    // alignment with the 6-cycle reciprocal: numerator (top 25 bits), weight, u, pilot flag, H
    reg q_v [0:5]; reg q_pilot [0:5]; reg [15:0] q_u [0:5]; reg signed [24:0] q_nre [0:5]; reg signed [24:0] q_nim [0:5];
    reg [15:0] q_w [0:5]; reg signed [17:0] q_hre [0:5]; reg signed [17:0] q_him [0:5];
    reg [33:0] q_wp;                          // (|H|^2 >> 18) * w_scale, saturated to 16 bits one stage later
    integer qi;
    // output pipeline: r = product + rounding (DSP post-adder), r2 = variable shift to 16 bits + overflow, out = saturate
    reg r_v, r_pilot; reg [15:0] r_u, r_w; reg signed [43:0] r_pre, r_pim; reg [4:0] r_k; reg signed [17:0] r_hre, r_him;
    reg r2_v, r2_pilot; reg [15:0] r2_u, r2_w; reg signed [17:0] r2_hre, r2_him;
    reg [18:0] r2_re, r2_im; reg r2_ovf_re, r2_ovf_im, r2_sgn_re, r2_sgn_im; reg [1:0] r2_kf;
    // fine stage: t = coarse-shifted bits [19:1] of the product; result = t[16+kf:1+kf] (as x[16:1] >>> kf), overflow
    // when a bit of t[19:16+kf] differs from the sign (|value| >= 2^(15+kf+1) in coarse units)
    function signed [15:0] fine_sat; input [18:0] t; input [1:0] kf; input ovf_c, sgn;
        reg [18:0] ts; reg ovf; reg [15:0] lo;
        begin
            lo = t >> kf;
            ts = t ^ {19{sgn}};
            case (kf)
                2'd0: ovf = |ts[18:15];
                2'd1: ovf = |ts[18:16];
                2'd2: ovf = |ts[18:17];
                default: ovf = ts[18];
            endcase
            fine_sat = (ovf_c | ovf) ? (sgn ? -16'sd32768 : 16'sd32767) : $signed(lo);
        end
    endfunction
    // rounding constant 2^(27 - s) (0 when s > 27, as before) and shift 28 - s (clamped to 1 for s > 27: the
    // result then saturates; the golden does not define s > 27, which needs |H|^2 + sigma2 + 1 < 256)
    wire        rc_big = (rc_s > 6'd27);
    wire [4:0]  rc_k1  = 5'd27 - rc_s[4:0];                   // 28 - s - 1 for s <= 27
    wire signed [43:0] rc_rnd = rc_big ? 44'sd0 : (44'sd1 <<< rc_k1);
    // shift by k = r_k + 1 (1..28), split over the two output stages (bit-exact with a single 1..28 shift):
    //   r2:  coarse shift by 4*r_k[4:2] (0..24), 19 bits [19:1] kept, plus the overflow flag of everything above them
    //   out: fine shift by r_k[1:0] (0..3) of the kept bits, overflow of the 4 kept top bits above the result, saturate
    function [18:0] shr_c; input signed [43:0] x; input [2:0] kc;
        reg signed [43:0] t; begin t = x >>> {kc, 2'b00}; shr_c = t[19:1]; end
    endfunction
    function shr_ovf_c; input signed [43:0] x; input [2:0] kc;       // |x| >= 2^(4kc+20) (bits above the kept window)
        reg [43:0] xs, mask; integer bi;
        begin
            xs = x ^ {44{x[43]}};
            for (bi = 0; bi < 44; bi = bi + 1) mask[bi] = (bi >= {kc, 2'b00} + 20);
            shr_ovf_c = |(xs & mask);
        end
    endfunction
    wire [1:0] cls_next = d2_m[1:0] + 2'd1;                          // class of comb m + 1 (pass 2 rotation)
    wire [1:0] rot_age_k = cage[2*rot_k +: 2];                         // S_ROT: age of class rot_k
    // ---- shared complex multiplier A: g_y (s16 I/Q) * conj(g_h) (s18 I/Q), registered product (36 bit)
    //      pass 1: Y * conj(P)   pass 2: Y * conj(H); two pipeline stages, valid two cycles after the operands
    wire signed [15:0] ma_ar = $signed(g_y[31:16]);
    wire signed [15:0] ma_ai = $signed(g_y[15:0]);
    reg  signed [33:0] ma_p1, ma_p2, ma_p3, ma_p4;
    reg  signed [35:0] cma_re, cma_im;
    always @(posedge clk) begin
        ma_p1 <= ma_ar * g_h_re; ma_p2 <= ma_ai * g_h_im; ma_p3 <= ma_ai * g_h_re; ma_p4 <= ma_ar * g_h_im;
        cma_re <= ma_p1 + ma_p2;
        cma_im <= ma_p3 - ma_p4;
    end
    // ---- shared complex multiplier B: h_rdata (s18 I/Q) * conj(b) (s18 I/Q), registered product (37 bit)
    //      pass 1: HRAM * conj(LS) (the conjugate of the correlation term, so C_im accumulates -im)
    //      pass 2 / prep: HRAM * R (R fed conjugated)
    wire signed [17:0] mb_ar = $signed(h_rdata[35:18]);
    wire signed [17:0] mb_ai = $signed(h_rdata[17:0]);
    // operand selects from registered state flags (one cycle late; 2026-10-28, the state decode in front of the DSP B inputs missed
    // 100 MHz by 0.1-0.3 ns): no product of a cycle next to a state change is used (pass 1 uses B from stage c on, >= 4 cycles after
    // S_P1 is entered, and nothing in S_ANG; the rotation products are used from S_PREP1 and from the second S_P2 cycle on)
    reg st_p1q, st_p2q;
    always @(posedge clk) begin st_p1q <= (state == S_P1); st_p2q <= (state == S_P2); end
    wire [1:0] rot_cls = st_p2q ? cls_next : 2'd0;           // comb 0 is class 0
    wire signed [17:0] mb_br = st_p1q ? c_ls_re : $signed({{2{R_re[rot_cls][15]}}, R_re[rot_cls]});
    wire signed [17:0] mb_bi = st_p1q ? c_ls_im : -$signed({{2{R_im[rot_cls][15]}}, R_im[rot_cls]});
    reg  signed [35:0] mb_p1, mb_p2, mb_p3, mb_p4;
    reg  signed [36:0] cmb_re, cmb_im;
    always @(posedge clk) begin
        mb_p1 <= mb_ar * mb_br; mb_p2 <= mb_ai * mb_bi; mb_p3 <= mb_ai * mb_br; mb_p4 <= mb_ar * mb_bi;
        cmb_re <= mb_p1 + mb_p2;
        cmb_im <= mb_p3 - mb_p4;
    end
    // ---- noise estimator (header): squaring DSP accumulates |h_old|^2 + |ls|^2 of every pilot (operands: the old table entry
    //      h_rdata and c_ls are both valid in stage c, the multiplier B cycle; then the held h_old im, ls re, ls im)
    reg [2:0] nq_seq; reg signed [17:0] nq_a, nq_him; reg nq_av, nq_mv; reg signed [35:0] nq_m; reg signed [47:0] nq_acc;
    reg nq_clr;
    always @(posedge clk) begin
        if (c_v) begin nq_a <= mb_ar; nq_him <= mb_ai; end
        else nq_a <= nq_seq[0] ? nq_him : nq_seq[1] ? c_ls_re : c_ls_im;
        nq_seq <= c_v ? 3'b001 : {nq_seq[1:0], 1'b0};
        nq_av <= c_v | (|nq_seq);
        nq_m <= nq_a * nq_a;
        nq_mv <= nq_av;
        if (nq_clr) nq_acc <= 48'd0;
        else if (nq_mv) nq_acc <= nq_acc + nq_m;          // DSP48 MACC (AREG/BREG, MREG, PREG with RSTP/CEP)
    end
    // |C| = mag / K (K = 1.6467602 for 14 iterations, 1/K = 159188 / 2^18), in units of the normalised C[42:25]:
    // 2|C| >> 10 = (mag * KINV) >> (norm_cnt + 2), shifted serially in the background (pass 2 is >= 1200 clocks)
    localparam [17:0] KINV = 18'd159188;
    reg [18:0] nz_mag; reg [5:0] nz_n; reg [2:0] nz_ph; reg [36:0] nz_km, nz_sh; reg [5:0] nz_cnt; reg nz_pend;
    wire signed [34:0] nz_diff = $signed({3'd0, nq_acc[41:10]}) - $signed({1'b0, nz_sh[33:0]});
    always @(posedge clk) begin
        noise_valid <= 1'b0;
        nz_km <= nz_mag * KINV;
        nz_ph <= {nz_ph[1:0], 1'b0};
        if (rst) begin
            nz_pend <= 1'b0; nz_ph <= 3'd0; nz_cnt <= 6'd0; noise_acc <= 32'd0; sig_acc <= 32'd0;
        end else if (nz_ph[2]) begin
            nz_sh <= nz_km; nz_cnt <= nz_n + 6'd2;
        end else if (nz_cnt != 6'd0) begin
            nz_sh <= nz_sh >> 1; nz_cnt <= nz_cnt - 1'b1;
        end else if (nz_pend && !nz_ph[1] && !nz_ph[0]) begin
            nz_pend <= 1'b0; noise_valid <= 1'b1;
            if (nz_diff[34]) noise_acc <= 32'd0; else noise_acc <= nz_diff[31:0];
            sig_acc <= nq_acc[42:11];
        end
        if (!rst && state == S_ANG && use_rot && !norm_busy && at_v && !sync_s && nz_ok) begin
            nz_mag <= at_mag; nz_n <= norm_cnt; nz_ph <= 3'b001; nz_pend <= 1'b1;
        end
    end
    // pass-2 comb bookkeeping happens in stage e2 (the rotation product of the operands issued in d2 is valid there)
    wire signed [17:0] hb_new_re = e2_clamp ? ((e2_u == 16'd0) ? h0_re : hb_re) : e2_pnext ? $signed(e2_hn[35:18]) : rot_rnd(cmb_re);
    wire signed [17:0] hb_new_im = e2_clamp ? ((e2_u == 16'd0) ? h0_im : hb_im) : e2_pnext ? $signed(e2_hn[17:0])  : rot_rnd(cmb_im);

    always @(posedge clk) begin
        done <= 1'b0; rd_en <= 1'b0; g_load <= 1'b0; g_adv <= 1'b0; at_go <= 1'b0; sc_go <= 1'b0;
        h_we <= 1'b0; a_v <= 1'b0; d_v <= 1'b0; nq_clr <= 1'b0; hist_build <= 1'b0;
        if (rst) begin
            state <= S_IDLE; busy <= 1'b0; table_fill <= 3'd0; out_valid <= 1'b0; use_rot <= 1'b0; norm_busy <= 1'b0;
            drift <= 16'sd0; cpe_angle <= 16'sd0; sc_go <= 1'b0;
            R_re[0] <= 16'sd32767; R_im[0] <= 16'sd0; R_re[1] <= 16'sd32767; R_im[1] <= 16'sd0;
            R_re[2] <= 16'sd32767; R_im[2] <= 16'sd0; R_re[3] <= 16'sd32767; R_im[3] <= 16'sd0;
            a2_v <= 1'b0; d2_v <= 1'b0; b_v <= 1'b0; b2_v <= 1'b0; b3_v <= 1'b0; c_v <= 1'b0; c2_v <= 1'b0; c3_v <= 1'b0;
            e_v <= 1'b0; e2_v <= 1'b0; f_v <= 1'b0; fm_v <= 1'b0; fq_v <= 1'b0; g_v <= 1'b0; h_v <= 1'b0; r_v <= 1'b0; r2_v <= 1'b0;
            for (qi = 0; qi <= 5; qi = qi + 1) q_v[qi] <= 1'b0;
            h_raddr <= {CAW{1'b0}};
        end else begin
            if (table_reset) begin table_fill <= 3'd0; drift <= 16'sd0; end
            // g-stage operands of multiplier A: Y from the symbol RAM (read issued two cycles earlier) and P or H
            if (state == S_P1) begin
                if (a2_v) begin g_y <= rd_data; g_h_re <= p_re; g_h_im <= p_im; end
            end else begin
                g_y <= rd_data;
                g_h_re <= fq_sel0 ? fq_a_re : interp_rnd(fq_q_re);
                g_h_im <= fq_sel0 ? fq_a_im : interp_rnd(fq_q_im);
            end
            case (state)
            S_IDLE: begin
                out_valid <= 1'b0;
                h_raddr <= ext_raddr;                   // table read port for the BNN feature capture (idle only)
                if (start) begin
                    busy <= 1'b1; state <= S_P1; g_load <= 1'b1; ts_k1 <= 1'b0; ts_k2 <= 1'b0;
                    u <= 16'd0; u12 <= 4'd0; u3 <= 2'd0; um <= {CAW{1'b0}};
                    C_re <= 43'sd0; C_im <= 43'sd0; p1_done <= 1'b0; nq_clr <= 1'b1;
                end
            end
            S_P1: begin
                if (g_ready && !g_load && !p1_done) begin   // g_load: generator is being re-seeded this cycle
                    rd_en <= 1'b1; rd_k <= k_of(u); g_adv <= 1'b1;
                    a_v <= 1'b1; a_pilot <= sync_s ? kn_u : is_pilot_u; a_m <= um; a_u3 <= u3;
                    if (u == USED - 1) p1_done <= 1'b1;
                    u <= u + 1'b1;
                    u12 <= (u12 == 4'd11) ? 4'd0 : u12 + 1'b1;
                    u3 <= (u3 == 2'd2) ? 2'd0 : u3 + 1'b1;
                    if (u3 == 2'd2) um <= um + 1'b1;
                end
                a2_v <= a_v; a2_pilot <= a_pilot; a2_m <= a_m; a2_u3 <= a_u3;      // a2: rd_data valid, captured into g_y / g_h
                b_v <= a2_v; b_pilot <= a2_pilot; b_m <= a2_m; b_u3 <= a2_u3;      // b: multiplier A products
                b2_v <= b_v; b2_pilot <= b_pilot; b2_m <= b_m; b2_u3 <= b_u3; h_raddr <= b_m;   // b2: sums; old table entry read issued
                b3_v <= b2_v; b3_pilot <= b2_pilot; b3_m <= b2_m; b3_u3 <= b2_u3;  // b3: cma valid
                // the LS product Y*conj(P) (multiplier A, operands registered at a2) is cma_re/cma_im during b3
                c_v <= b3_v & b3_pilot & b3_inb & !sync_s;
                if (sync_s) begin
                    // TS estimate (header): window (LS[u-2], LS[u-1], LS[u]) at u = 3m + 1 -> comb m
                    if (b3_v) begin
                        ts_l2re <= ts_l1re; ts_l2im <= ts_l1im; ts_k2 <= ts_k1;
                        ts_l1re <= ts_lsre; ts_l1im <= ts_lsim; ts_k1 <= b3_pilot & b3_inb;
                        if (b3_u3 == 2'd1 && b3_inb && (ts_k2 || ts_k1 || b3_pilot)) begin
                            c_ls_re <= ts_est(ts_l2re, ts_l1re, ts_lsre, ts_k2, ts_k1, b3_pilot);
                            c_ls_im <= ts_est(ts_l2im, ts_l1im, ts_lsim, ts_k2, ts_k1, b3_pilot);
                            h_we <= 1'b1; h_waddr <= b3_m;
                        end
                    end
                end else if (b3_v && b3_pilot && b3_inb) begin
                    c_ls_re <= sat18(cma_re >>> 13); c_ls_im <= sat18(cma_im >>> 13);
                    h_we <= 1'b1; h_waddr <= b3_m;                  // written one cycle after the old entry was read
                end
                c2_v <= c_v; c3_v <= c2_v;              // HRAM*conj(LS) is cmb_re/cmb_im two cycles after c_v
                if (c3_v) begin
                    C_re <= c_re_sum;
                    C_im <= c_im_sum;
                end
                if (p1_done && !a_v && !a2_v && !b_v && !b2_v && !b3_v && !c_v && !c2_v && !c3_v) begin
                    state <= S_ANG;
                    use_rot <= (table_fill >= 3'd4) || sync_s;
                    norm_busy <= (table_fill >= 3'd4) && !sync_s; norm_cnt <= 6'd0;
                end
            end
            S_ANG: begin
                if (sync_s) begin
                    // training symbol: the whole table is fresh
                    table_fill <= 3'd4; done <= 1'b1; state <= S_IDLE; busy <= 1'b0;
                end else if (!use_rot) begin
                    state <= S_ROT; rot_k <= 2'd0; rot_wait <= 2'd0;
                end else if (norm_busy) begin
                    if (norm_more) begin C_re <= c_re_sum; C_im <= c_im_sum; norm_cnt <= norm_cnt + 1'b1; end
                    else begin norm_busy <= 1'b0; at_go <= 1'b1; end
                end else if (at_v) begin
                    cpe_angle <= at_ang;
                    // no drift update when the overwritten entries are younger than P (written by the sync TS)
                    if (upd_ok) drift <= drift + (($signed(at_ang >>> shp) - drift) >>> 2);
                    state <= S_ROT; rot_k <= 2'd0; rot_wait <= 2'd0;
                end
            end
            // R_c = sincos(age_c * drift) for the classes c = 0..3 (R_c = 1 for a pilot class), one lookup at a time
            S_ROT: begin
                if (rot_wait == 2'd0 && rot_age_k == 2'd0) begin
                    R_re[rot_k] <= 16'sd32767; R_im[rot_k] <= 16'sd0;
                    if (rot_k == 2'd3) begin state <= hist_active ? S_HISTORY : S_PREPX; h_raddr <= {CAW{1'b0}}; end
                    else rot_k <= rot_k + 1'b1;
                end else if (rot_wait == 2'd0) begin
                    sc_go <= 1'b1; sc_ang <= (rot_age_k[1] ? (drift <<< 1) : 16'sd0) + (rot_age_k[0] ? drift : 16'sd0); rot_wait <= 2'd1;
                end else if (sc_v) begin
                    R_re[rot_k] <= rot_c; R_im[rot_k] <= rot_s;
                    if (rot_k == 2'd3) begin state <= hist_active ? S_HISTORY : S_PREPX; h_raddr <= {CAW{1'b0}}; end
                    else begin rot_k <= rot_k + 1'b1; rot_wait <= 2'd0; end
                end
            end
            S_HISTORY: begin hist_build <= 1'b1; state <= S_HISTORY_WAIT; end
            S_HISTORY_WAIT: if (hist_done) begin h_raddr <= {CAW{1'b0}}; state <= S_PREPX; end
            S_PREPX: state <= S_PREP0;     // two-cycle table read of entry 0 (address set during S_ROT)
            S_PREP0: begin
                // h_rdata of entry 0 becomes valid in this cycle
                state <= S_PREP1;
            end
            S_PREP1: begin
                // multiplier B sees (hram[0], R^age(0)) now; its product is valid in S_PREP3
                state <= S_PREP2;
            end
            S_PREP2: state <= S_PREP3;
            S_PREP3: begin
                if (hist_active || pilot_of_m({CAW{1'b0}})) begin h0_re <= data_h[35:18]; h0_im <= data_h[17:0]; end
                else begin h0_re <= rot_rnd(cmb_re); h0_im <= rot_rnd(cmb_im); end
                state <= S_P2; u <= 16'd0; u12 <= 4'd0; u3 <= 2'd0; um <= {CAW{1'b0}}; p2_done <= 1'b0;
                h_raddr <= (NCOMB > 1) ? {{(CAW-1){1'b0}}, 1'b1} : {CAW{1'b0}};   // table read for the first RE (um_next of um = 0)
            end
            S_P2: begin
                if (!p2_done) begin
                    h_raddr <= um_n1_next;                          // read for the next RE (two-cycle table read)
                    d_v <= 1'b1; d_pilot <= is_pilot_u; d_u <= u; d_u3 <= u3; d_m <= um; d_comb <= (u3 == 2'd0); d_clamp <= clamp_next;
                    if (u == USED - 1) p2_done <= 1'b1;
                    u <= u + 1'b1;
                    u12 <= (u12 == 4'd11) ? 4'd0 : u12 + 1'b1;
                    u3 <= (u3 == 2'd2) ? 2'd0 : u3 + 1'b1;
                    if (u3 == 2'd2) um <= um + 1'b1;
                end
                d2_v <= d_v; d2_pilot <= d_pilot; d2_u <= d_u; d2_u3 <= d_u3; d2_m <= d_m; d2_comb <= d_comb; d2_clamp <= d_clamp;
                // d2: table entry m+1 valid; multiplier B computes hram[m+1] * R^age (product valid in e2)
                e_v <= d2_v; e_pilot <= d2_pilot; e_u <= d2_u; e_u3 <= d2_u3; e_m <= d2_m; e_comb <= d2_comb; e_clamp <= d2_clamp;
                e_pnext <= hist_active || pilot_of_m(d2_m + 1'b1); e_hn <= data_h;
                e2_v <= e_v; e2_pilot <= e_pilot; e2_u <= e_u; e2_u3 <= e_u3;
                e2_comb <= e_comb; e2_clamp <= e_clamp; e2_pnext <= e_pnext; e2_hn <= e_hn;
                // e2: comb bookkeeping (ha = this comb, hb = next comb)
                if (e2_v && e2_comb) begin
                    if (e2_u == 16'd0) begin ha_re <= h0_re; ha_im <= h0_im; end
                    else begin ha_re <= hb_re; ha_im <= hb_im; end
                    hb_re <= hb_new_re; hb_im <= hb_new_im;
                end
                f_v <= e2_v; f_pilot <= e2_pilot; f_u <= e2_u; f_u3 <= e2_u3;
                // f: ha/hb hold this RE's comb pair (updated at the end of its e2 stage); issue the symbol RAM read
                // now so that Y arrives in the g stage together with H
                rd_en <= f_v; rd_k <= k_of(f_u);
                fm_v <= f_v; fm_pilot <= f_pilot; fm_u <= f_u; fm_sel0 <= (f_u3 == 2'd0);
                fm_a_re <= ha_re; fm_a_im <= ha_im;
                fm_t_re <= interp_t(ha_re, hb_re, f_u3); fm_t_im <= interp_t(ha_im, hb_im, f_u3);
                fq_v <= fm_v; fq_pilot <= fm_pilot; fq_u <= fm_u; fq_sel0 <= fm_sel0; fq_a_re <= fm_a_re; fq_a_im <= fm_a_im;
                fq_q_re <= fm_t_re * 17'sd21845; fq_q_im <= fm_t_im * 17'sd21845;
                g_v <= fq_v; g_pilot <= fq_pilot; g_u <= fq_u;          // g_y / g_h registered above
                h_v <= g_v; h_pilot <= g_pilot; h_u <= g_u; h_h_re <= g_h_re; h_h_im <= g_h_im;
                h_mag18 <= magsum[35:18];
                h_den <= $unsigned(magsum) + {4'd0, sigma2} + 36'd1;   // keep the signed products out of the unsigned sum
                // Y * conj(H) from multiplier A (inputs g_y, g_h at the g stage) is valid during the q[0] stage
                q_v[0] <= h_v; q_pilot[0] <= h_pilot; q_u[0] <= h_u; q_hre[0] <= h_h_re; q_him[0] <= h_h_im;
                q_wp <= h_mag18 * w_scale;
                for (qi = 1; qi <= 5; qi = qi + 1) begin
                    q_v[qi] <= q_v[qi-1]; q_pilot[qi] <= q_pilot[qi-1]; q_u[qi] <= q_u[qi-1];
                    q_nre[qi] <= (qi == 1) ? $signed(cma_re[35:11]) : q_nre[qi-1]; q_nim[qi] <= (qi == 1) ? $signed(cma_im[35:11]) : q_nim[qi-1];
                    q_w[qi] <= (qi == 1) ? ((q_wp[33:24] != 10'd0) ? 16'hFFFF : q_wp[23:8]) : q_w[qi-1];
                    q_hre[qi] <= q_hre[qi-1]; q_him[qi] <= q_him[qi-1];
                end
                r_v <= rc_v; r_pilot <= q_pilot[5]; r_u <= q_u[5]; r_w <= q_w[5]; r_k <= rc_big ? 5'd0 : rc_k1;
                r_hre <= q_hre[5]; r_him <= q_him[5];
                r_pre <= q_nre[5] * $signed({1'b0, rc_m[24:7]}) + rc_rnd;     // 25 x 18 bits + rounding constant
                r_pim <= q_nim[5] * $signed({1'b0, rc_m[24:7]}) + rc_rnd;
                r2_v <= r_v; r2_pilot <= r_pilot; r2_u <= r_u; r2_w <= r_w; r2_hre <= r_hre; r2_him <= r_him;
                r2_re <= shr_c(r_pre, r_k[4:2]); r2_ovf_re <= shr_ovf_c(r_pre, r_k[4:2]); r2_sgn_re <= r_pre[43];
                r2_im <= shr_c(r_pim, r_k[4:2]); r2_ovf_im <= shr_ovf_c(r_pim, r_k[4:2]); r2_sgn_im <= r_pim[43];
                r2_kf <= r_k[1:0];
                out_valid <= r2_v;
                if (r2_v) begin
                    out_u <= r2_u; out_is_pilot <= r2_pilot;
                    out_re <= fine_sat(r2_re, r2_kf, r2_ovf_re, r2_sgn_re);
                    out_im <= fine_sat(r2_im, r2_kf, r2_ovf_im, r2_sgn_im);
                    out_w  <= r2_w;
                    out_h_re <= r2_hre; out_h_im <= r2_him;
                end
                if (p2_done && !d_v && !d2_v && !e_v && !e2_v && !f_v && !fm_v && !fq_v && !g_v && !h_v && !q_v[0] && !q_v[5] && !rc_v && !r_v && !r2_v) begin
                    done <= 1'b1;
                    if (table_fill < 3'd4) table_fill <= (table_fill + npm >= 3'd4) ? 3'd4 : table_fill + npm;
                    state <= S_IDLE; busy <= 1'b0;
                end
            end
            default: state <= S_IDLE;
            endcase
        end
    end
endmodule
