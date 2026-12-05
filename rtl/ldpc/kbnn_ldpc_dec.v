// kbnn_ldpc_dec (2026-10-26 area study, see rtl/ldpc/LDPC_AREA_STUDY.md). Default parameters reproduce the
// 2026-10-24 decoder bit for bit (same results, same iteration counts, same cycle schedule); the new parameters
// select cheaper variants, each mirrored by sim/golden/ldpc_dec_golden.py / sim/ldpc_eval/ldpc_fast_golden.py:
//   * WR     R magnitude bits (R RAM word = P x (1 + WR)), MCAP the |t| cap before the x0.75 so that the largest
//            R magnitude NMAX = cn(MCAP) fits WR bits (defaults 5 / 31 -> NMAX 23; WR=4: MCAP 21 -> 15; WR=3: 10 -> 7).
//   * CN_SMS 0 = min1/min2/idx (default); 1 = single minimum: every edge of the row receives min1 (no min2, no idx);
//            2 = single minimum + delta: the minimum edge receives min(min1 + SMS_DELTA, NMAX) (VSMS-style correction;
//            stored in the min2 register, so phase B is unchanged).
//   * ABS1C  1 = magnitude of a negative t is ~t (= |t| - 1) instead of -t: no increment chain per lane.
//   * CN_BETA 0 = normalised min-sum x0.75 (default); b > 0 = offset min-sum max(m - b, 0).
//   * SHO    window shifter stage order: 1 = most significant offset bits first (default, fewer LUTs: the lane count
//            each stage has to produce shrinks fastest), 0 = least significant first (2026-10-24 structure). Bit-exact.
// Bit-exact restructurings (no parameter): R is stored sign-magnitude {s, m[WR-1:0]} (the phase-B two's complement
// of R_new disappears; phase A computes t = Q - R_old as Q + (s ? m : -m), one adder with carry-in); a zero magnitude
// is stored with sign 0 so that the fixed-point compare (R_new != R_old) stays exact.
//
// kbnn_ldpc_dec (2026-10-24 opt pass, see rtl/ldpc/OPT_REPORT.md): same algorithm, same cycle schedule, bit-exact with
// sim/golden/ldpc_dec_golden.py (incl. iteration counts and the fixed-point stop). Changes vs the pipelined version:
//   * per-row check-node state is kept in S-deep *rotating* registers per lane (position 0 = the chunk that phase-A
//     stage 3 / phase-B stage 2 is working on) instead of chunk-indexed arrays: no chunk read muxes, no write decode.
//     Valid because phase A and phase B each visit the chunks strictly in order 0..S-1 for every edge and their
//     stage-3 / stage-2 cycles never coincide (B's first stage 2 is one cycle after A's last stage 3; A's first
//     stage 3 of the next layer is 4 cycles after B's last issue).
//   * the per-edge sign table (esign) is gone: the sign of t is already in the t buffer read by phase B.
//   * the x0.75 normalisation is applied to the magnitude in phase A, before the min1/min2 tracking (norm075 is
//     monotone non-decreasing, so min1/min2 of the normalised values are the normalised min1/min2, and idx can only
//     differ when norm(min1) == norm(min2), where every edge gets the same R anyway): phase B is one adder shorter.
//   * t = Q - R_old is exact in WQ+1 bits (|Q| <= 2^(WQ-1), |R| < 2^(WQ-1)): no saturation.
//   * R_new is applied as one add/subtract (t +/- |R|) instead of negate-then-add.
//   * the column rotation table `rot` is a small distributed RAM cleared while the LLRs are loaded (no reset loops).
// Previous history:
// (b) fixed-point early termination: phase B also reads R_old (the R RAM read port is idle in phase B) and
//     flags the iteration as "changed" when any R_new != R_old. If an iteration completes with no change the
//     decoder state (Q, R) is an exact fixed point -- all further iterations would reproduce it bit for bit --
//     so the decoder stops (output port `fixed_point`). `converged` keeps its meaning (syndrome satisfied).
//     This recovers the blocks that are correct after 1-3 iterations but never satisfy the syndrome because a
//     degree-1 parity bit has a saturated wrong channel LLR (|LLR| = 31 > max |R| = 23): with max_iter = 10 the
//     baseline spends 10 iterations on ~50% of the blocks between 0 and +4 dB Es/N0. Golden rule: nms_fp.
// (a) per-layer pipeline bubbles removed, results bit-exact with the baseline (same golden).
//   * A -> B: phase B issues GAPA cycles after the last phase-A issue (S = 1: 2, else 1), so that the first B stage 2 lands when
//     the row state written by the last A stage 3b is valid; the layer syndrome is sampled at that moment. (For S = 1 the last t
//     write would also race the last t read without the gap.)
//   * Phase A stage 3 is split (2026-10-28, afdd2): 3a registers t, its normalised magnitude and signs per lane, 3b updates the
//     row state and stores t. The former single stage (Q - R adder, |t|, x0.75, compare, select) was the critical path of the full
//     build at 85 % LUT (12 logic levels, 8 ns of routing). One more cycle per layer (P = 64: 451 -> 493 cycles/iteration), same
//     results.
//   * B -> A (next layer): no drain; a 3-entry history of the columns issued by phase B stalls phase A while
//     it wants to read a column whose write-back is still in flight (RAM write lands 4 cycles after issue).
//     With the BG2 edge order this never stalls at S = 2.
//   * The drain (S_WAITB) remains at the end of an iteration only (iteration counter, output read-out).
// Cycles/iteration before the stage-3 split: P = 32: 793 (A 394 + B 394 + 5 drain); P = 16: 1581; P = 64: 451 (now + 1 per layer).
// -------------------------------------------------------------------------------------------------------
// kbnn_ldpc_dec: layered normalised min-sum decoder for NR LDPC base graph 2, Z = 64.
//
// P lanes (16/32/64) process one Z-row block in S = Z/P chunks. Column posteriors Q_j live in a chunked
// RAM (two copies so that two chunks are readable per cycle); a block is read rotated by
// (shift - stored_rotation_j) through a two-chunk window and written back unrotated, with
// stored_rotation_j := shift, so no inverse rotation is needed. Per layer: phase A reads every edge
// (t = Q - R_old, per-row min1/min2/idx/sign), phase B writes R_new = sign*0.75*min, Q = t + R_new.
// Early termination when the hard decisions (sign of Q at read time) satisfy every row in an iteration.
// Edge ROM rtl/ldpc/kbnn_ldpc_bg2_z64_edges.hex: {last, j[5:0], shift[5:0]}, layer order, 197 entries.
// Bit-exact mirror: sim/golden/ldpc_dec_golden.py.
// Interface: in_valid loads 50 blocks (columns 2..51) x S chunks of P W-bit LLRs (chunk order), then
// `start` runs up to max_iter iterations; out_valid streams 10 blocks x S chunks of P hard bits.
// n_layers (2026-10-28, sampled at start): an iteration processes layers 0 .. n_layers-1 only. Layer r >= 4 of BG2 checks one
// degree-1 extension parity column 10 + r; when that column was not transmitted (rate matching: columns 2 .. 1 + e_blocks carry
// LLRs, the rest are loaded as 0) its t = Q - R_old is always exactly 0, so the layer's min1 is 0 and it sends R = 0 to every other
// column in every iteration: skipping it changes no info-bit decision. The rate matcher passes max(4, e_blocks - 8) (42 = the full
// graph, as before). At e_blocks 12 an iteration visits 36 of the 197 edges; the full schedule could not keep up with 58 blocks/frame
// (64-QAM e12: 33 % of the blocks decoded in a clean digital loopback). The early-stop flags (syndrome, fixed point) cover the
// processed layers only; a skipped layer's syndrome is always satisfiable by its free parity bit.
`timescale 1ns/1ps
module kbnn_ldpc_dec #(
    parameter integer Z = 64,
    parameter integer P = 64,
    parameter integer W = 6,
    parameter integer WQ = 8,
    parameter integer WR = 5,
    parameter integer MCAP = 31,
    parameter integer CN_BETA = 0,
    parameter integer CN_SMS = 0,
    parameter integer SMS_DELTA = 0,
    parameter integer ABS1C = 0,
    parameter integer SHO = 1,
    parameter integer NEDGE = 197,
    parameter integer NCOL = 52,
    parameter EDGE_FILE = "rtl/ldpc/kbnn_ldpc_bg2_z64_edges.hex"
) (
    input  wire             clk,
    input  wire             rst,
    input  wire             in_valid,
    input  wire [P*W-1:0]   in_llr,
    output reg              in_ready,
    input  wire             start,
    input  wire [4:0]       max_iter,
    input  wire [5:0]       n_layers,         // layers per iteration (4..42), sampled with start
    output reg              busy,
    output reg              done,
    output reg  [4:0]       iters,
    output reg              converged,
    output reg              fixed_point,      // stopped because an iteration changed no R (exact fixed point)
    output reg              out_valid,
    output reg  [P-1:0]     out_bits
);
    localparam integer S = Z / P;
    localparam integer SW = (S <= 1) ? 1 : $clog2(S);
    localparam integer QAW = $clog2(NCOL * S);
    localparam integer RAW = $clog2(NEDGE * S);
    localparam integer EAW = $clog2(NEDGE);
    localparam integer MAXDEG = 10;
    localparam integer DAW = 4;
    localparam integer WT = WQ + 1;                // t = Q - R_old, exact
    localparam integer WS = WT + 1;                // t +/- |R_new| before saturation
    localparam integer WRS = WR + 1;               // stored R: {sign, magnitude}
    localparam signed [WS-1:0] QMAX = (1 << (WQ - 1)) - 1;
    localparam signed [WS-1:0] QMIN = -(1 << (WQ - 1));
    localparam [WT-1:0] MCAPV = MCAP;

    // check-node magnitude mapping (x0.75 or offset), applied in phase A
    function [WT-1:0] cnf; input [WT-1:0] m; reg [WT:0] t2;
        begin
            if (CN_BETA == 0) begin t2 = {1'b0, m} + {2'b00, m[WT-1:1]}; cnf = t2[WT:1]; end
            else cnf = (m > CN_BETA) ? m - CN_BETA : {WT{1'b0}};
        end
    endfunction
    localparam [WT-1:0] NMAXW = cnf(MCAPV);
    localparam [WR-1:0] NMAX = NMAXW[WR-1:0];      // largest R magnitude (23 by default)
    initial if (NMAXW >= (1 << WR)) begin $display("kbnn_ldpc_dec: cn(MCAP) = %0d does not fit WR = %0d bits", NMAXW, WR); $finish; end

    // ------------------------------------------------------------------ declarations
    reg [12:0] edges [0:NEDGE-1];
    initial $readmemh(EDGE_FILE, edges);
    reg [P*WQ-1:0]  qram_a [0:NCOL*S-1];
    reg [P*WQ-1:0]  qram_b [0:NCOL*S-1];
    reg [P*WRS-1:0] rram   [0:NEDGE*S-1];
    reg [5:0]       rot    [0:NCOL-1];             // stored rotation per column; cleared while loading (distributed RAM)
    (* ram_style = "block" *) reg [P*WT-1:0] tbuf [0:MAXDEG*S-1];
    // per-row check-node state, lane-major, S-deep rotating registers: [lane][0] is the chunk being processed
    // (phase A stage 3 and phase B stage 2 both rotate by one position per valid cycle, see header)
    reg [WR-1:0] min1 [0:P-1][0:S-1];              // normalised magnitudes (0..NMAX)
    reg [WR-1:0] min2 [0:P-1][0:S-1];              // second minimum (CN_SMS 0) or min1 + delta (CN_SMS 2); unused for CN_SMS 1
    reg [3:0]    idx1 [0:P-1][0:S-1];              // unused for CN_SMS 1
    reg          sprod [0:P-1][0:S-1];
    reg          rowpar [0:P-1][0:S-1];

    localparam [2:0] S_LOAD = 3'd0, S_IDLE = 3'd1, S_A = 3'd2, S_WAITA = 3'd3, S_B = 3'd4, S_WAITB = 3'd5, S_OUT = 3'd6, S_FLUSH = 3'd7;
    reg [2:0] state;
    reg [QAW-1:0] ld_addr;
    reg [EAW-1:0] e_ptr, e_layer0;
    reg [DAW-1:0] e_in_layer;
    reg [SW-1:0]  chunk;
    reg [4:0]     iter_cnt;
    reg           first_iter, iter_unsat, layer_unsat, iter_changed;
    reg  [5:0]    lay_cnt, lay_last;           // layer within the iteration / last layer processed (n_layers - 1)
    reg [P*WRS-1:0] b2_rold;                 // R_old through the phase-B pipeline
    reg [P-1:0]     chg_lane; reg chg_v;     // fixed-point check: per-lane R_new != R_old, reduced one cycle later
    reg [5:0]     out_col; reg [SW-1:0] out_chunk;
    localparam integer GAPA = (S == 1) ? 2 : 1;   // A->B wait cycles (header: stage 3b, t write/read race at S = 1)
    reg           gap_cnt;
    // phase-B column history (issue cycles m-1, m-2, m-3): phase A must not read a column issued < 4 cycles ago
    reg [5:0] bh_j0, bh_j1, bh_j2; reg bh_v0, bh_v1, bh_v2; reg b_issue;
    wire a_hazard = (bh_v0 && bh_j0 == edge_j) || (bh_v1 && bh_j1 == edge_j) || (bh_v2 && bh_j2 == edge_j);

    wire [12:0] edge_w = edges[e_ptr];
    wire        edge_last = edge_w[12];
    wire [5:0]  edge_j  = edge_w[11:6];
    wire [5:0]  edge_s  = edge_w[5:0];
    wire [5:0]  rel_s   = edge_s - rot[edge_j];

    // RAM ports (the two Q copies stay simple-dual-port: one write port, one read port each -> 72-bit wide RAMB36;
    // loading through the read ports would make them true-dual-port, 36 bits per port, and double the BRAM count)
    reg [QAW-1:0] qa_addr, qb_addr; reg [RAW-1:0] r_raddr;
    reg [P*WQ-1:0] qa_rd, qb_rd; reg [P*WRS-1:0] r_rd;
    reg [DAW+SW-1:0] t_raddr; reg [P*WT-1:0] t_rd;
    reg           q_we; reg [QAW-1:0] q_waddr; reg [P*WQ-1:0] q_wdata;
    reg           r_we; reg [RAW-1:0] r_waddr; reg [P*WRS-1:0] r_wdata;
    reg           t_we; reg [DAW+SW-1:0] t_waddr; reg [P*WT-1:0] t_wdata;
    always @(posedge clk) begin
        if (q_we) begin qram_a[q_waddr] <= q_wdata; qram_b[q_waddr] <= q_wdata; end
        qa_rd <= qram_a[qa_addr];
        qb_rd <= qram_b[qb_addr];
        if (r_we) rram[r_waddr] <= r_wdata;
        r_rd <= rram[r_raddr];
        if (t_we) tbuf[t_waddr] <= t_wdata;
        t_rd <= tbuf[t_raddr];
    end

    // phase A pipeline registers
    reg        a1_v; reg [SW-1:0] a1_chunk; reg [DAW-1:0] a1_e; reg [5:0] a1_off;
    reg        a1b_v; reg [SW-1:0] a1b_chunk; reg [DAW-1:0] a1b_e; reg [5:0] a1b_off;
    reg        a2_v; reg [SW-1:0] a2_chunk; reg [DAW-1:0] a2_e; reg [P*WQ-1:0] a2_q; reg [P*WRS-1:0] a2_r;
    // stage 3a -> 3b: per-lane normalised magnitude, min1 + delta, signs of t and Q, and t itself
    reg        a3_v; reg [SW-1:0] a3_chunk; reg [DAW-1:0] a3_e; reg [P*WT-1:0] a3_tw;
    reg [WR-1:0] a3_m [0:P-1]; reg [WR-1:0] a3_md [0:P-1]; reg a3_sg [0:P-1]; reg a3_qs [0:P-1];
    // phase B pipeline registers
    reg        b1_v; reg [SW-1:0] b1_chunk; reg [DAW-1:0] b1_e; reg [RAW-1:0] b1_raddr; reg [QAW-1:0] b1_qaddr;
    reg        b1b_v; reg [SW-1:0] b1b_chunk; reg [DAW-1:0] b1b_e; reg [RAW-1:0] b1b_raddr; reg [QAW-1:0] b1b_qaddr;
    reg [P*WT-1:0] b2_t;
    // b2_e selects min1/min2 per lane (fan-out P lanes): let synthesis replicate it
    reg        b2_v; reg [SW-1:0] b2_chunk; (* max_fanout = 12 *) reg [DAW-1:0] b2_e; reg [RAW-1:0] b2_raddr; reg [QAW-1:0] b2_qaddr;
    // output pipeline
    reg        o1_v, o1b_v, o2_v, o2_last;
    reg        o1_last, o1b_last;

    // rotation window: lanes [off +: P] of {qb_rd, qa_rd}, as a barrel shifter of WQ-bit lanes built from 4:1 stages
    // (offset bits taken two at a time: one LUT6 per bit and stage, ceil(log2(P)/2) levels; a flat (off+l) index
    // would synthesise to P wide P:1 muxes, and 2:1 stages are not reliably paired into LUT6s).
    // SHO = 1: the stage for the most significant offset bits comes first. Only the lowest P output lanes of the
    // last stage are used, so stage k only has to produce P + (max remaining shift) lanes: with the large shifts
    // first the lane counts are P+7, P+1, P (P = 32) instead of P+28, P+16, P (2026-10-24 order).
    localparam integer LP = (P <= 16) ? 4 : (P <= 32) ? 5 : 6;
    localparam integer NST = (LP + 1) / 2;
    wire [2*P*WQ-1:0] win = {qb_rd, qa_rd};
    wire [2*P*WQ-1:0] rot_stage [0:NST] /*verilator split_var*/;   // per-element scheduling in Verilator (no false comb. loop)
    assign rot_stage[0] = win;
    genvar gs;
    generate for (gs = 0; gs < NST; gs = gs + 1) begin : g_rot
        localparam integer HI  = (SHO != 0) ? (LP - 1 - 2 * gs) : (2 * gs + 1);      // offset bits [HI:LO] of this stage
        localparam integer LO  = (SHO != 0) ? ((HI >= 1) ? HI - 1 : 0) : (2 * gs);
        localparam integer TWO = (SHO != 0) ? ((HI == 0) ? 1 : 0) : ((2 * gs + 1 >= LP) ? 1 : 0);   // 2:1 stage
        localparam integer L   = (1 << LO) * WQ;   // bits per unit shift of this stage (lane 0 = LSB lanes)
        if (TWO == 0) begin : g4
            assign rot_stage[gs+1] = (a1b_off[HI:LO] == 2'd0) ? rot_stage[gs] :
                                     (a1b_off[HI:LO] == 2'd1) ? (rot_stage[gs] >> L) :
                                     (a1b_off[HI:LO] == 2'd2) ? (rot_stage[gs] >> (2 * L)) : (rot_stage[gs] >> (3 * L));
        end else begin : g2
            assign rot_stage[gs+1] = a1b_off[LO] ? (rot_stage[gs] >> L) : rot_stage[gs];
        end
    end endgenerate
    wire [P*WQ-1:0] qrot = rot_stage[NST][P*WQ-1:0];
    integer l, i, c;

    // ------------------------------------------------------------------ helpers
    // check-node magnitude of t: cn(min(|t|, MCAP)); |t| < 2^(WT-1) so the WT-bit negate never overflows.
    // ABS1C: ~t instead of -t for negative t (|t| - 1): the magnitude becomes a plain function of the data bits.
    function [WR-1:0] nmag; input [WT-1:0] t;
        reg [WT-1:0] a, m, n;
        begin
            a = t[WT-1] ? ((ABS1C != 0) ? ~t : -t) : t;
            m = (a > MCAPV) ? MCAPV : a;
            n = cnf(m);
            nmag = n[WR-1:0];
        end
    endfunction
    function [WR-1:0] addsat; input [WR-1:0] m;    // min(m + SMS_DELTA, NMAX)
        reg [WR:0] s;
        begin s = {1'b0, m} + SMS_DELTA; addsat = (s > {1'b0, NMAX}) ? NMAX : s[WR-1:0]; end
    endfunction
    function [WQ-1:0] satq; input signed [WS-1:0] v;
        begin if (v > QMAX) satq = QMAX[WQ-1:0]; else if (v < QMIN) satq = QMIN[WQ-1:0]; else satq = v[WQ-1:0]; end
    endfunction
    function [SW-1:0] ca_of; input [SW-1:0] c; input [5:0] r;
        reg [6:0] a; begin a = (c * P + r) % Z; ca_of = a / P; end
    endfunction
    function [SW-1:0] cb_of; input [SW-1:0] c; input [5:0] r;
        reg [6:0] a; begin a = (c * P + r) % Z; cb_of = ((a / P) + 1 >= S) ? 0 : (a / P) + 1; end
    endfunction
    function [5:0] off_of; input [SW-1:0] c; input [5:0] r;
        reg [6:0] a; begin a = (c * P + r) % Z; off_of = a % P; end
    endfunction
    function [P*WQ-1:0] sx; input [P*W-1:0] x;
        integer k; begin for (k = 0; k < P; k = k + 1) sx[k*WQ +: WQ] = {{(WQ-W){x[k*W + W - 1]}}, x[k*W +: W]}; end
    endfunction

    // scratch (blocking temporaries)
    reg [WT-1:0] t_l; reg [WR-1:0] m_l, md_l, rm_l; reg sg_l, qs_l, neg_l, rns_l; reg [WS-1:0] sum_l;
    reg [WR-1:0] n_min1, n_min2; reg [3:0] n_idx; reg n_sprod, n_rowpar;
    reg [P*WT-1:0]  tw;
    reg [P*WQ-1:0]  qn;
    reg [P*WRS-1:0] rn;

    always @(posedge clk) begin
        done <= 1'b0; out_valid <= 1'b0;
        a1_v <= 1'b0; b1_v <= 1'b0; o1_v <= 1'b0; b_issue <= 1'b0;
        q_we <= 1'b0; r_we <= 1'b0; t_we <= 1'b0;
        if (rst) begin
            state <= S_LOAD; in_ready <= 1'b1; busy <= 1'b0; ld_addr <= 0; a2_v <= 1'b0; a3_v <= 1'b0; b2_v <= 1'b0; o2_v <= 1'b0;
            a1b_v <= 1'b0; b1b_v <= 1'b0; o1b_v <= 1'b0; bh_v0 <= 1'b0; bh_v1 <= 1'b0; bh_v2 <= 1'b0; b_issue <= 1'b0;
            converged <= 1'b0; iters <= 5'd0; fixed_point <= 1'b0;
        end else begin
            // ======== phase-B column history
            bh_v2 <= bh_v1; bh_j2 <= bh_j1; bh_v1 <= bh_v0; bh_j1 <= bh_j0; bh_v0 <= b_issue; bh_j0 <= b1_qaddr / S;
            // ======== layer syndrome: row parities are final when the first phase-B stage 2 of the layer fires
            if (b2_v && b2_e == 0 && b2_chunk == 0) begin
                layer_unsat = 1'b0;
                for (i = 0; i < P; i = i + 1) for (l = 0; l < S; l = l + 1) if (rowpar[i][l]) layer_unsat = 1'b1;
                if (layer_unsat) iter_unsat <= 1'b1;
            end
            // ======== phase A stage 1b: RAM outputs become valid (two cycles after issue)
            a1b_v <= a1_v; a1b_chunk <= a1_chunk; a1b_e <= a1_e; a1b_off <= a1_off;
            // ======== phase A stage 2: window applied, R_old fetched
            a2_v <= a1b_v; a2_chunk <= a1b_chunk; a2_e <= a1b_e; a2_q <= qrot;
            a2_r <= first_iter ? {P*WRS{1'b0}} : r_rd;
            // ======== phase A stage 3a: t = Q - R_old, its normalised magnitude and the signs, registered per lane
            a3_v <= a2_v; a3_chunk <= a2_chunk; a3_e <= a2_e;
            for (l = 0; l < P; l = l + 1) begin
                // t = Q - R_old with R_old = {s, m} sign-magnitude: Q + m if s, Q - m = Q + ~m + 1 otherwise
                rns_l = ~a2_r[l*WRS + WR]; rm_l = a2_r[l*WRS +: WR];
                t_l = {{(WT-WQ){a2_q[l*WQ + WQ - 1]}}, a2_q[l*WQ +: WQ]} + ({WT{rns_l}} ^ {{(WT-WR){1'b0}}, rm_l}) + {{(WT-1){1'b0}}, rns_l};
                m_l = nmag(t_l);
                a3_m[l] <= m_l; a3_md[l] <= addsat(m_l); a3_sg[l] <= t_l[WT-1]; a3_qs[l] <= a2_q[l*WQ + WQ - 1];
                tw[l*WT +: WT] = t_l;
            end
            a3_tw <= tw;
            // ======== phase A stage 3b: row state, syndrome parity, t store (position 0 of the rotating state)
            // ======== phase B stage 2 reads position 0 as well; both rotate the state by one chunk per valid cycle
            for (l = 0; l < P; l = l + 1) begin
                m_l = a3_m[l]; md_l = a3_md[l]; sg_l = a3_sg[l]; qs_l = a3_qs[l];
                n_min1 = min1[l][0]; n_min2 = min2[l][0]; n_idx = idx1[l][0]; n_sprod = sprod[l][0]; n_rowpar = rowpar[l][0];
                if (a3_v) begin
                    if (a3_e == 0) begin
                        n_min1 = m_l; n_min2 = (CN_SMS == 2) ? md_l : NMAX; n_idx = 4'd0; n_sprod = sg_l; n_rowpar = qs_l;
                    end else begin
                        if (m_l < min1[l][0]) begin n_min2 = (CN_SMS == 2) ? md_l : min1[l][0]; n_min1 = m_l; n_idx = a3_e; end
                        else if (CN_SMS == 0 && m_l < min2[l][0]) n_min2 = m_l;
                        n_sprod = sprod[l][0] ^ sg_l; n_rowpar = rowpar[l][0] ^ qs_l;
                    end
                end
                if (a3_v || b2_v) begin
                    for (c = 0; c < S - 1; c = c + 1) begin
                        min1[l][c] <= min1[l][c+1]; sprod[l][c] <= sprod[l][c+1]; rowpar[l][c] <= rowpar[l][c+1];
                        if (CN_SMS != 1) begin min2[l][c] <= min2[l][c+1]; idx1[l][c] <= idx1[l][c+1]; end
                    end
                    min1[l][S-1] <= n_min1; sprod[l][S-1] <= n_sprod; rowpar[l][S-1] <= n_rowpar;
                    if (CN_SMS != 1) begin min2[l][S-1] <= n_min2; idx1[l][S-1] <= n_idx; end
                end
            end
            if (a3_v) begin t_we <= 1'b1; t_waddr <= a3_e * S + a3_chunk; t_wdata <= a3_tw; end
            // ======== phase B stage 1b/2: t valid two cycles after issue -> R_new, Q_new
            b1b_v <= b1_v; b1b_chunk <= b1_chunk; b1b_e <= b1_e; b1b_raddr <= b1_raddr; b1b_qaddr <= b1_qaddr;
            b2_v <= b1b_v; b2_chunk <= b1b_chunk; b2_e <= b1b_e; b2_raddr <= b1b_raddr; b2_qaddr <= b1b_qaddr;
            b2_t <= t_rd;                         // t valid exactly in the b1b cycle
            b2_rold <= first_iter ? {P*WRS{1'b0}} : r_rd;   // R_old valid in the b1b cycle as well (issued with b1)
            if (b2_v) begin
                for (l = 0; l < P; l = l + 1) begin
                    t_l = b2_t[l*WT +: WT];
                    if (CN_SMS == 1) m_l = min1[l][0];
                    else m_l = (idx1[l][0] == b2_e) ? min2[l][0] : min1[l][0];   // already normalised
                    neg_l = sprod[l][0] ^ t_l[WT-1];                             // sign of R_new: product of the other signs
                    sum_l = {t_l[WT-1], t_l} + ({WS{neg_l}} ^ {{(WS-WR){1'b0}}, m_l}) + {{(WS-1){1'b0}}, neg_l};   // t +/- |R_new|
                    rn[l*WRS +: WRS] = {neg_l & (|m_l), m_l};                   // sign-magnitude, canonical zero
                    qn[l*WQ +: WQ] = satq(sum_l);
                end
                r_we <= 1'b1; r_waddr <= b2_raddr; r_wdata <= rn;
                q_we <= 1'b1; q_waddr <= b2_qaddr; q_wdata <= qn;
            end
            // fixed-point check, one cycle after stage 2 (the iteration-end drain waits for q_we, which lands in the same cycle)
            chg_v <= b2_v;
            for (l = 0; l < P; l = l + 1) chg_lane[l] <= (rn[l*WRS +: WRS] != b2_rold[l*WRS +: WRS]);
            if (chg_v && (|chg_lane)) iter_changed <= 1'b1;
            // ======== output pipeline: o1 (RAM read issued) -> o2 (window) -> out
            o1b_v <= o1_v; o1b_last <= o1_last;
            o2_v <= o1b_v; o2_last <= o1b_last;
            if (o1b_v) begin
                out_valid <= 1'b1;
                for (l = 0; l < P; l = l + 1) out_bits[l] <= qrot[l*WQ + WQ - 1];
                if (o1b_last) begin done <= 1'b1; busy <= 1'b0; end
            end

            case (state)
            S_LOAD: begin
                in_ready <= 1'b1;
                rot[ld_addr / S] <= 6'd0;                       // every column is swept while loading
                if (ld_addr < 2*S) begin   // columns 0,1 (punctured) start at zero
                    q_we <= 1'b1; q_waddr <= ld_addr; q_wdata <= {P*WQ{1'b0}};
                    ld_addr <= ld_addr + 1'b1;
                    in_ready <= 1'b0;
                end else if (in_valid && in_ready) begin
                    q_we <= 1'b1; q_waddr <= ld_addr; q_wdata <= sx(in_llr);
                    if (ld_addr == NCOL*S - 1) begin ld_addr <= 0; in_ready <= 1'b0; state <= S_IDLE; end
                    else ld_addr <= ld_addr + 1'b1;
                end
            end
            S_IDLE: begin
                if (start) begin
                    lay_cnt <= 6'd0; lay_last <= (n_layers < 6'd4) ? 6'd3 : (n_layers > 6'd42) ? 6'd41 : n_layers - 6'd1;
                    busy <= 1'b1; iter_cnt <= 5'd0; first_iter <= 1'b1; iter_unsat <= 1'b0; iter_changed <= 1'b0; fixed_point <= 1'b0;
                    e_ptr <= 0; e_layer0 <= 0; e_in_layer <= 0; chunk <= 0; state <= S_A;
                end
            end
            S_A: if (!a_hazard) begin   // stall while the column's previous-layer write-back is in flight
                qa_addr <= edge_j * S + ca_of(chunk, rel_s);
                qb_addr <= edge_j * S + cb_of(chunk, rel_s);
                a1_off  <= off_of(chunk, rel_s);
                r_raddr <= e_ptr * S + chunk;
                a1_v <= 1'b1; a1_chunk <= chunk; a1_e <= e_in_layer;
                if (chunk == S - 1) begin
                    chunk <= 0;
                    if (edge_last) begin
                        e_ptr <= e_layer0; e_in_layer <= 0; gap_cnt <= 1'b0;
                        state <= S_WAITA;
                    end else begin e_ptr <= e_ptr + 1'b1; e_in_layer <= e_in_layer + 1'b1; end
                end else chunk <= chunk + 1'b1;
            end
            S_WAITA: begin   // GAPA bubbles (1 or 2)
                if (gap_cnt == GAPA - 1) state <= S_B;
                else gap_cnt <= gap_cnt + 1'b1;
            end
            S_B: begin
                t_raddr <= e_in_layer * S + chunk;
                b1_v <= 1'b1; b1_chunk <= chunk; b1_e <= e_in_layer; b_issue <= 1'b1;
                b1_raddr <= e_ptr * S + chunk; b1_qaddr <= edge_j * S + chunk;
                r_raddr <= e_ptr * S + chunk;         // R_old for the fixed-point check
                if (chunk == S - 1) begin
                    chunk <= 0;
                    rot[edge_j] <= edge_s;
                    if (edge_last) begin
                        if (e_ptr == NEDGE - 1 || lay_cnt == lay_last) state <= S_WAITB;     // iteration end: drain, then decide
                        else begin e_ptr <= e_ptr + 1'b1; e_layer0 <= e_ptr + 1'b1; e_in_layer <= 0; state <= S_A; lay_cnt <= lay_cnt + 1'b1; end
                    end else begin e_ptr <= e_ptr + 1'b1; e_in_layer <= e_in_layer + 1'b1; end
                end else chunk <= chunk + 1'b1;
            end
            S_WAITB: begin
                if (!b1_v && !b1b_v && !b2_v && !q_we) begin
                    iter_cnt <= iter_cnt + 1'b1; first_iter <= 1'b0;
                    if (!iter_unsat || !iter_changed || (iter_cnt + 1 >= max_iter)) begin
                        state <= S_OUT; converged <= ~iter_unsat; fixed_point <= ~iter_changed; iters <= iter_cnt + 1'b1;
                        out_col <= 6'd0; out_chunk <= 0;
                    end else begin
                        e_ptr <= 0; e_layer0 <= 0; e_in_layer <= 0; chunk <= 0; iter_unsat <= 1'b0; iter_changed <= 1'b0; state <= S_A; lay_cnt <= 6'd0;
                    end
                end
            end
            S_OUT: begin
                qa_addr <= out_col * S + ca_of(out_chunk, 6'd0 - rot[out_col]);
                qb_addr <= out_col * S + cb_of(out_chunk, 6'd0 - rot[out_col]);
                a1_off  <= off_of(out_chunk, 6'd0 - rot[out_col]);
                o1_v <= 1'b1; o1_last <= (out_col == 9) && (out_chunk == S - 1);
                if (out_chunk == S - 1) begin
                    out_chunk <= 0;
                    if (out_col == 9) state <= S_FLUSH;
                    out_col <= out_col + 1'b1;
                end else out_chunk <= out_chunk + 1'b1;
            end
            S_FLUSH: begin
                if (!o1_v && !o1b_v && !o2_v) state <= S_LOAD;
            end
            default: state <= S_LOAD;
            endcase
        end
    end
endmodule
