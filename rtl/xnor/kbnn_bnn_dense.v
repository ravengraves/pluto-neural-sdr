// kbnn_bnn_dense: small dense-only XNOR BNN engine (inference, fully folded networks).
//
// Semantics (bit-exact with kerasbnn.c / sim/golden/bnn_golden.py xnor_dot):
//   dense layer, neuron n over IN_BITS inputs a (bit i = input i), weight bits w_n:
//       dot_n = IN_BITS - 2 * popcount((a ^ w_n) & mask),   mask = the IN_BITS valid input bits
//   hidden layer : bit_n = (dot_n >= T[n])         T[n] signed 16 bit, written to a bit row (bit n = neuron n)
//   output layer : AUX[DST + n] = dot_n            signed 16 bit (|dot| <= IN_BITS <= 32767)
//   thermometer  : F features x_f (signed 16 bit) -> F*L bits, bit f*L + k = (x_f >= TH[f][k]), k = 0..L-1.
//                  The C runtime rule active = clamp(floor((x-min)/(max-min)*(L+1)), 0, L), bit k = (k < active)
//                  is reproduced for integer x with TH[f][k] = ceil(min + (k+1)*(max-min)/(L+1)); any monotone table works.
// One VW-bit XNOR/popcount per clock (chunk c of neuron n), one thermometer feature (L parallel compares) per clock.
//
// Memories
//   WRAM  WDEPTH x VW bits, true dual port block RAM (VW=256, 1024 rows: 7 RAMB36 + 1 RAMB18 in Vivado 2025.2).
//         Holds everything VW-wide: weight rows, thermometer threshold rows and the activation bit rows
//         ("bit buffers": the program names the source/destination rows, ping-pong is a host convention).
//         port A: engine weight/TH reads, bus commit writes.  port B: engine activation reads, engine row writes.
//   AUX   XDEPTH x 16 bit, true dual port block RAM (1Kx18 = 1 RAMB18): program, input features, neuron thresholds,
//         output values. port A: engine (program fetch, feature/threshold reads, output writes); port B: bus + stream.
// Data layouts
//   dense neuron n, chunk c (c = 0..ceil(IN_BITS/VW)-1): WRAM[W_BASE + n*n_chunks + c], bit j = input c*VW + j.
//     Bits >= IN_BITS of the last chunk are masked (MASK_EN=1, mask precomputed once per layer) so they may hold anything.
//   activation chunk c: WRAM[SRC + c]. A hidden/thermo layer writes its bits to rows DST, DST+1, ...; the last row is
//     zero padded. Neuron/feature thresholds of feature f: WRAM[W_BASE + f] bits [16k +: 16] = TH[f][k] (L*16 <= VW).
//   AUX[A_BASE + n] = T[n] (hidden), AUX[A_BASE + f] = x_f (thermo; normally A_BASE = IN_OFF), AUX[DST + n] = output n.
//   Program: entry e (0..15) = AUX[8e + k], k = 0..7:
//     k0 FLAGS  b0 THERMO (thermometer encode), b1 OUT (raw output layer), b2 LAST (stop after this entry)
//     k1 N_IN   dense: IN_BITS (1 .. VW*255);  thermo: F (features)
//     k2 N_OUT  dense: neurons (1 .. 65535);   thermo: ignored (writes F*L bits)
//     k3 W_BASE WRAM row of neuron 0 chunk 0 / of TH row of feature 0
//     k4 A_BASE AUX address of T[0] (hidden) or of x_0 (thermo); unused for OUT
//     k5 SRC    WRAM row of activation chunk 0 (dense)
//     k6 DST    WRAM row of the first output bit row (hidden/thermo) or AUX address of output 0 (OUT)
//     k7 reserved
// Memory map (16-bit word addresses, 32-bit data; reads return 4 clocks after bus_re with bus_rvalid)
//   0x0000 CTRL   w: bit0 start, bits[7:4] first program entry (runs entries until one with LAST)
//                 r: STATUS bit0 busy, bit1 done (sticky, cleared by start), bits[7:4] entry being fetched/run
//   0x0001 CYCLES r: clocks from start to done of the last run
//   0x1000+a      AUX[a] (16 bit; reads sign-extended). Convention: 0x1000.. program (entry e at 0x1000+8e),
//                 0x1000+IN_OFF+f input feature f (also written by in_valid/in_feat_idx/in_value; stream has priority,
//                 do not use the bus on AUX while streaming), thresholds and outputs anywhere above (program bases)
//   0x4000+k      weight/row staging word k (bits [32k +: 32]), k < VW/32
//   0x4800        write: commit staging -> WRAM[wdata]           (only while idle)
//   0x8000+(r<<log2(VW/32))+k   read: word k of WRAM row r (weights, TH rows, bit buffers; only while idle)
// Cycle counts: start -> first issue 11 (VW=256) / 22 (VW=512) clocks (descriptor fetch + 32 mask bits per clock).
//   Per entry: issues (dense N_OUT*n_chunks, thermo F; dense loses one clock per completed bit row) + drain 11
//   + pad (only if the bit count is not a multiple of VW: <= L-1 + VW/L) + 2. The fetch of the next entry runs during
//   the drain (not after an OUT entry), so entry-to-entry overhead is ~14 clocks at VW=256 (fetch-bound ~23 at VW=512).
//   Modem-shaped network (48 x L=8 -> 384 -> 256 -> 256 -> 16): 917 clocks at VW=256 (832 dot products),
//   733 at VW=512 (576).
// Submodules: kbnn_dense_dot (xor/mask, kbnn_popcnt_pipe, accumulator, threshold/raw stage), kbnn_thermo_enc.
// Pipeline (edges after the issue edge E0 that registers the RAM addresses): E1 RAM read, E2 output registers,
//   E3 masked xor / thermometer compares, E4-E6 popcount, E7 accumulate, E8 bit / raw value, E9 row push / AUX write,
//   E10 bit row write (WRAM port B).
`timescale 1ns/1ps
module kbnn_bnn_dense #(
    parameter integer VW      = 256,     // dot width (multiple of 32, power of two, >= 64)
    parameter integer L       = 8,       // thermometer levels per feature (power of two, L*16 <= VW, L <= 16)
    parameter integer WDEPTH  = 1024,    // WRAM rows
    parameter integer XDEPTH  = 1024,    // AUX words
    parameter integer IN_OFF  = 128,     // AUX address of stream feature 0
    parameter integer NFEAT   = 128,     // stream feature index range
    parameter integer MASK_EN = 1        // 0: no last-chunk mask (host must zero-pad weight rows beyond IN_BITS)
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        bus_we,
    input  wire        bus_re,
    input  wire [15:0] bus_addr,
    input  wire [31:0] bus_wdata,
    output reg  [31:0] bus_rdata,
    output reg         bus_rvalid,
    input  wire                      in_valid,
    input  wire [$clog2(NFEAT)-1:0]  in_feat_idx,
    input  wire [15:0]               in_value,
    output wire        busy,
    output reg         done_pulse
);
    localparam integer WAW = $clog2(WDEPTH);
    localparam integer XAW = $clog2(XDEPTH);
    localparam integer LVW = $clog2(VW);
    localparam integer NW  = VW / 32;
    localparam integer WB  = $clog2(NW);
    localparam integer G   = L;                 // bit-row group: rows are assembled G bits at a time
    localparam integer NG  = VW / G;
    localparam integer GCW = $clog2(NG) + 1;
    localparam integer MCW = $clog2(G) + 1;
    localparam integer PCW = LVW + 1;           // popcount width
    localparam integer FETCH_END = (4 + NW > 9) ? 4 + NW : 9;

    // ------------------------------------------------------------------ WRAM (true dual port)
    (* ram_style = "block" *) reg [VW-1:0] wmem [0:WDEPTH-1];
    reg            pa_we, pb_we;
    reg [WAW-1:0]  pa_addr, pb_addr;
    reg [VW-1:0]   pa_q, pb_q;
    reg [VW-1:0]   stage;          // bus staging row (port A write data)
    reg [VW-1:0]   osr;            // output row assembly (port B write data)
    always @(posedge clk) begin
        if (pa_we) wmem[pa_addr] <= stage;
        pa_q <= wmem[pa_addr];
    end
    always @(posedge clk) begin
        if (pb_we) wmem[pb_addr] <= osr;
        pb_q <= wmem[pb_addr];
    end
    reg [VW-1:0] wr, ar;           // plain output registers
    always @(posedge clk) begin
        wr <= pa_q;
        ar <= pb_q;
    end

    // ------------------------------------------------------------------ AUX (true dual port)
    (* ram_style = "block" *) reg [15:0] xmem [0:XDEPTH-1];
    reg            xa_we, xb_we;
    reg [XAW-1:0]  xa_addr, xb_addr;
    wire [15:0]    xa_wd;
    reg [15:0]     xb_wd, xa_q, xb_q, xr, xbr;
    always @(posedge clk) begin
        if (xa_we) xmem[xa_addr] <= xa_wd;
        xa_q <= xmem[xa_addr];
    end
    always @(posedge clk) begin
        if (xb_we) xmem[xb_addr] <= xb_wd;
        xb_q <= xmem[xb_addr];
    end
    always @(posedge clk) begin
        xr  <= xa_q;
        xbr <= xb_q;
    end

    // ------------------------------------------------------------------ bus decode
    wire sel_ctrl   = (bus_addr[15:12] == 4'h0);
    wire sel_aux    = (bus_addr[15:12] == 4'h1);
    wire sel_stage  = (bus_addr[15:8] == 8'h40);
    wire sel_commit = (bus_addr == 16'h4800);
    wire sel_row    = bus_addr[15];
    wire stage_we_any = bus_we & sel_stage;
    wire [WB-1:0] stage_idx = bus_addr[WB-1:0];

    // ------------------------------------------------------------------ state
    localparam [2:0] S_IDLE = 3'd0, S_FETCH = 3'd1, S_ISSUE = 3'd2, S_DRAIN = 3'd3, S_PAD = 3'd4, S_DONE = 3'd5;
    reg [2:0]  state;
    assign busy = (state != S_IDLE);
    wire idle = (state == S_IDLE);
    reg [4:0]  fc;                 // fetch counter
    reg [3:0]  dc;                 // drain counter
    reg        fetching, fetched;  // descriptor fetch runs in parallel with the drain of the previous entry
    reg [3:0]  pc;
    reg        done_st;
    reg [31:0] cycles;

    // descriptor
    reg            d_thermo, d_out, d_last;
    reg [15:0]     d_nin, d_nout, d_dst;
    reg [WAW-1:0]  d_wb, d_src;
    reg [XAW-1:0]  d_ab;
    reg [7:0]      nc_m1;
    reg [15:0]     nout_m1;
    // next descriptor (written by the fetch)
    reg            nx_thermo, nx_out, nx_last;
    reg [15:0]     nx_nin, nx_nout, nx_dst;
    reg [WAW-1:0]  nx_wb, nx_src;
    reg [XAW-1:0]  nx_ab;
    wire [16:0]    nin_round = {1'b0, nx_nin} + (VW - 1);
    wire [7:0]     n_chunks = nin_round[LVW +: 8];

    // issue counters
    reg [7:0]      c;
    wire [31:0]    c16 = {24'd0, c};
    reg [15:0]     n;
    reg [WAW-1:0]  wcnt;
    reg [WAW-1:0]  rcnt;           // bit rows written in this layer
    reg [XAW-1:0]  ocnt;           // outputs written in this layer

    // last-chunk mask, filled 32 bits per clock during the fetch
    reg [VW-1:0]   mreg;
    wire [LVW-1:0] rem = nx_nin[LVW-1:0];
    wire [WB:0]    fill_j = fc - 5'd5;
    wire [31:0]    rem_part = (32'd1 << rem[4:0]) - 32'd1;
    wire [31:0]    piece = (rem == 0 || fill_j[WB-1:0] < (rem >> 5)) ? 32'hFFFF_FFFF :
                           (fill_j[WB-1:0] == (rem >> 5)) ? rem_part : 32'd0;

    // pipeline: v0 = addresses registered, v1 = RAM q, v2 = output regs, v3 = xor/compare, v6 = popcount, v7 = acc
    reg [7:0]      pv, pf, pl;
    wire [L-1:0]   tbits;
    reg            tb_v;
    wire           hb;
    reg            hb_v;

    // row assembly
    reg [G-1:0]    mini;
    reg [MCW-1:0]  mcnt;
    reg [GCW-1:0]  gcnt;
    wire pad_st    = (state == S_PAD);
    wire push_bit  = hb_v | (pad_st & (mcnt != 0));
    wire bitval    = hb_v & hb;
    wire grp_th    = tb_v;
    wire grp_pad   = pad_st & (mcnt == 0) & (gcnt != 0);
    wire grp_push  = grp_th | (push_bit & (mcnt == G - 1)) | grp_pad;
    wire [G-1:0] osr_in = grp_th ? tbits : {bitval, mini[G-1:1]};
    wire grp_done  = grp_push & (gcnt == NG - 1);
    wire stall     = grp_done & ~d_thermo;      // port B taken by the row write
    wire issue     = (state == S_ISSUE) & ~stall;

    // bus read pipeline
    reg        rv1, rv2, rv3;
    reg [1:0]  rsel1, rsel2, rsel3;
    reg [WB-1:0] rw1, rw2, rw3;

    // ------------------------------------------------------------------ datapath blocks
    kbnn_dense_dot #(.VW(VW), .MASK_EN(MASK_EN)) u_dot (
        .clk(clk), .a(ar), .w(wr), .mask(mreg), .mlast(pl[2]), .acc_en(pv[6]), .acc_first(pf[6]),
        .t_in(xr), .nin(d_nin), .hb(hb), .oval(xa_wd));
    kbnn_thermo_enc #(.L(L)) u_thermo (.clk(clk), .x(xr), .th(wr[16*L-1:0]), .bits(tbits));

    always @(posedge clk) begin
        if (stage_we_any) stage[stage_idx*32 +: 32] <= bus_wdata;
        if (grp_push) osr <= {osr_in, osr[VW-1:G]};
        if (fetching && fc >= 5'd5 && fc < 5 + NW) mreg <= {piece, mreg[VW-1:32]};
    end
    always @(posedge clk) begin
        if (rst) begin
            state <= S_IDLE; pv <= 8'd0; pf <= 8'd0; pl <= 8'd0; tb_v <= 1'b0; hb_v <= 1'b0;
            pa_we <= 1'b0; pb_we <= 1'b0; xa_we <= 1'b0; done_pulse <= 1'b0; done_st <= 1'b0;
            mcnt <= 0; gcnt <= 0; mini <= 0; cycles <= 32'd0; pc <= 4'd0; fc <= 5'd0; dc <= 4'd0;
            fetching <= 1'b0; fetched <= 1'b0;
        end else begin
            done_pulse <= 1'b0;
            pa_we <= 1'b0;
            xa_we <= 1'b0;
            // ---------------- pipeline flags
            pv <= {pv[6:0], issue};
            pf <= {pf[6:0], c == 8'd0};
            pl <= {pl[6:0], c == nc_m1};
            tb_v <= pv[2] & d_thermo;
            hb_v <= pv[7] & pl[7] & ~d_out & ~d_thermo;
            // ---------------- output layer write (AUX port A)
            if (pv[7] & pl[7] & d_out & ~d_thermo) begin
                xa_we <= 1'b1;
                xa_addr <= d_dst[XAW-1:0] + ocnt;
                ocnt <= ocnt + 1'b1;
            end
            // ---------------- row assembly
            if (push_bit) begin
                if (mcnt == G - 1) begin mini <= {G{1'b0}}; mcnt <= 0; end
                else begin mini <= {bitval, mini[G-1:1]}; mcnt <= mcnt + 1'b1; end
            end
            if (grp_push) gcnt <= grp_done ? {GCW{1'b0}} : gcnt + 1'b1;
            pb_we <= grp_done;
            if (grp_done) begin
                pb_addr <= d_dst[WAW-1:0] + rcnt;
                rcnt <= rcnt + 1'b1;
            end
            // ---------------- issue
            if (issue) begin
                pa_addr <= wcnt;
                wcnt <= wcnt + 1'b1;
                if (!d_thermo) pb_addr <= d_src + c16[WAW-1:0];
                if (!d_out) xa_addr <= d_ab + n[XAW-1:0];
                if (c == nc_m1) begin
                    c <= 8'd0;
                    n <= n + 1'b1;
                    if (n == nout_m1) begin
                        state <= S_DRAIN; dc <= 4'd0;
                        if (!d_last && !d_out) begin fetching <= 1'b1; fc <= 5'd0; pc <= pc + 1'b1; end
                    end
                end else c <= c + 1'b1;
            end
            // ---------------- descriptor fetch (AUX port A; never overlaps issue or output-layer writes)
            if (fetching) begin
                fc <= fc + 1'b1;
                if (fc < 5'd7) xa_addr <= {{(XAW-7){1'b0}}, pc, fc[2:0]};
                case (fc)
                5'd3: {nx_last, nx_out, nx_thermo} <= xr[2:0];
                5'd4: nx_nin <= xr;
                5'd5: nx_nout <= xr;
                5'd6: nx_wb <= xr[WAW-1:0];
                5'd7: nx_ab <= xr[XAW-1:0];
                5'd8: nx_src <= xr[WAW-1:0];
                5'd9: nx_dst <= xr;
                default: ;
                endcase
                if (fc == FETCH_END) begin fetching <= 1'b0; fetched <= 1'b1; end
            end
            // ---------------- sequencer
            if (state != S_IDLE) cycles <= cycles + 1'b1;
            case (state)
            S_IDLE: begin
                if (bus_we && bus_addr == 16'h0000 && bus_wdata[0]) begin
                    pc <= bus_wdata[7:4]; fc <= 5'd0; fetching <= 1'b1; fetched <= 1'b0;
                    cycles <= 32'd0; done_st <= 1'b0; state <= S_FETCH;
                end
                if (bus_we && sel_commit) begin pa_we <= 1'b1; pa_addr <= bus_wdata[WAW-1:0]; end
                if (bus_re && sel_row) pb_addr <= bus_addr[WB +: WAW];
            end
            S_FETCH: begin                                  // wait for the fetch, then load the descriptor
                if (fetched) begin
                    fetched <= 1'b0;
                    {d_last, d_out, d_thermo} <= {nx_last, nx_out, nx_thermo};
                    d_nin <= nx_nin; d_nout <= nx_nout; d_wb <= nx_wb; d_ab <= nx_ab; d_src <= nx_src; d_dst <= nx_dst;
                    nc_m1 <= nx_thermo ? 8'd0 : n_chunks - 8'd1;
                    nout_m1 <= (nx_thermo ? nx_nin : nx_nout) - 16'd1;
                    c <= 8'd0; n <= 16'd0; wcnt <= nx_wb; rcnt <= {WAW{1'b0}}; ocnt <= {XAW{1'b0}};
                    state <= S_ISSUE;
                end
            end
            S_ISSUE: ;
            S_DRAIN: begin
                dc <= dc + 1'b1;
                if (dc == 4'd10) state <= S_PAD;
            end
            S_PAD: begin
                if (mcnt == 0 && gcnt == 0 && !pb_we) begin
                    if (d_last) state <= S_DONE;
                    else begin
                        if (d_out) begin pc <= pc + 1'b1; fc <= 5'd0; fetching <= 1'b1; end
                        state <= S_FETCH;
                    end
                end
            end
            S_DONE: begin
                done_pulse <= 1'b1; done_st <= 1'b1; state <= S_IDLE;
            end
            default: state <= S_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------ AUX port B: stream + bus
    always @(posedge clk) begin
        if (rst) xb_we <= 1'b0;
        else begin
            xb_we <= 1'b0;
            if (in_valid) begin
                xb_we <= 1'b1;
                xb_addr <= IN_OFF + in_feat_idx;
                xb_wd <= in_value;
            end else if ((bus_we | bus_re) & sel_aux) begin
                xb_we <= bus_we;
                xb_addr <= bus_addr[XAW-1:0];
                xb_wd <= bus_wdata[15:0];
            end
        end
    end

    // ------------------------------------------------------------------ bus reads (3 clocks)
    always @(posedge clk) begin
        if (rst) begin
            rv1 <= 1'b0; rv2 <= 1'b0; rv3 <= 1'b0; bus_rvalid <= 1'b0; bus_rdata <= 32'd0;
        end else begin
            rv1 <= bus_re;
            rsel1 <= sel_row ? 2'd3 : sel_aux ? 2'd2 : {1'b0, bus_addr[0]};
            rw1 <= bus_addr[WB-1:0];
            rv2 <= rv1; rsel2 <= rsel1; rw2 <= rw1;
            rv3 <= rv2; rsel3 <= rsel2; rw3 <= rw2;
            bus_rvalid <= rv3;
            if (rv3) begin
                case (rsel3)
                2'd0: bus_rdata <= {24'd0, pc, 2'b00, done_st, busy};
                2'd1: bus_rdata <= cycles;
                2'd2: bus_rdata <= {{16{xbr[15]}}, xbr};
                default: bus_rdata <= ar[rw3*32 +: 32];
                endcase
            end
        end
    end
endmodule
