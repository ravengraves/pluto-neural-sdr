// kbnn_tx_top: complete OFDM transmitter: bytes -> framer (CRC, LDPC, rate matching) -> grid builder
// (sync symbol, pilots, QAM) -> grid RAM -> [shared IFFT, processing clock] -> reorder/CP -> s16 I/Q at
// one sample per clock. Frame = NSYM_FRAME symbols; symbol 0 is the sync symbol; the framer restarts a
// code block at the first data RE of every frame (frame_sync when symbol 1 is built).
// Two clock domains: `clk` (sample clock: framer, grid builder, CP streamer) and `pclk` (processing clock:
// grid RAM read port towards kbnn_fft_shared, IFFT output into the CP buffers).
// TDD (docs/TDD.md section 3): `tx_run` gates the CP streamer only. The builder runs ahead until the three CP buffers and the two
// grid buffers are full, so a frame waits complete at the streamer's head; kbnn_tdd_ctl raises tx_run at the slot start (when
// `tx_ready`) and drops it after exactly 14 symbols, so every frame leaves on the sample of its slot start. tx_run = 1 is the
// continuous transmitter.
`timescale 1ns/1ps
module kbnn_tx_top #(
    parameter integer LOGN = 10,
    parameter integer CP = 72,
    parameter integer USED = 624,
    parameter integer NSYM_FRAME = 14,
    parameter integer W = 18,                 // FFT word width
    parameter integer OUT_SHIFT = 2,          // = FFT IN_SHIFT: drop the fractional bits again
    parameter PROG_FILE = "rtl/ldpc/kbnn_ldpc_bg2_z64_prog.hex"
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               enable,
    input  wire               tx_run,          // CP streamer enable (TDD slot gating, see the header)
    output wire               tx_ready,        // the streamer's head buffer holds a symbol (a frame start can be released)
    input  wire [103:0]       re_mask,         // per-RE resource mask (kbnn_re_mask layout); all-ones = every data RE used
    input  wire [7:0]         band,            // active subcarrier groups (kbnn_tx_grid; 8'hFF = full width)
    input  wire               rs,              // RS density 0 comb4, 1 comb2 (kbnn_tx_grid, docs/TDD.md section 2)
    input  wire               bootstrap, boot_ue,
    input wire [7:0] source,
    input wire align_cells,
    input  wire [31:0]        boot_profile,
    input  wire               tx_adv,          // DAC sample request (one output sample per tx_adv cycle)
    input  wire [1:0]         mod,
    input  wire [5:0]         e_blocks,
    input  wire [1:0]         rep_l2,          // repetition R = 1 << rep_l2 (kbnn_tx_framer)
    input  wire               byte_valid,
    input  wire [7:0]         byte_data,
    output wire               byte_ready,
    output wire               tx_valid,
    output wire               tx_sym_start,
    output wire signed [15:0] tx_re,
    output wire signed [15:0] tx_im,
    output wire               tx_underrun,
    output wire [31:0]        blocks_sent,
    output wire [31:0]        idle_blocks,
    output reg  [31:0]        symbols_built,
    // processing clock domain: shared FFT client (kbnn_fft_shared TX port)
    input  wire               pclk,
    input  wire               prst,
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
    // ---------------------------------------------------------------- framer
    reg  frame_sync; wire [5:0] frame_sequence;
    wire word_req, word_valid, block_start; wire [63:0] word_data; wire [7:0] ring_bits;
    wire payload_valid, payload_ready;
    wire [7:0] payload_data;
    kbnn_cell_align u_align(.clk(clk), .rst(rst), .enable(align_cells), .addressed(|source),
        .in_valid(byte_valid), .in_data(byte_data), .in_ready(byte_ready),
        .out_valid(payload_valid), .out_data(payload_data), .out_ready(payload_ready));
    kbnn_tx_framer #(.PROG_FILE(PROG_FILE)) u_fr (.clk(clk), .rst(rst), .enable(enable), .frame_sync(frame_sync), .bootstrap(bootstrap), .next_sequence(frame_sequence), .ring_bits(ring_bits), .e_blocks(e_blocks), .rep_l2(rep_l2),
        .byte_valid(payload_valid), .byte_data(payload_data), .byte_ready(payload_ready),
        .word_req(word_req), .word_valid(word_valid), .word_data(word_data), .block_start(block_start),
        .blocks_sent(blocks_sent), .idle_blocks(idle_blocks));
    // ---------------------------------------------------------------- grid builder
    reg  sym_go, frame_sym0; reg [3:0] sym_l;
    wire g_busy, sym_done, grid_we, grid_done, init_busy, init_sel; wire [LOGN-1:0] grid_k; wire signed [15:0] grid_re, grid_im;
    kbnn_tx_grid #(.LOGN(LOGN), .USED(USED)) u_grid (.clk(clk), .rst(rst), .sym_go(sym_go), .frame_sym0(frame_sym0), .flush_bits(frame_sync), .sym_l(sym_l),
        .bootstrap(bootstrap), .boot_source(source), .boot_body({5'b10110,boot_ue,frame_sequence[5:2],boot_profile,frame_sequence[1:0]}),
        .slot(8'd0), .mod(mod), .re_mask(re_mask), .band(band), .rs(rs), .busy(g_busy), .sym_done(sym_done), .word_req(word_req), .word_valid(word_valid), .word_data(word_data),
        .grid_we(grid_we), .grid_k(grid_k), .grid_re(grid_re), .grid_im(grid_im), .grid_done(grid_done), .ring_bits(ring_bits), .init_busy(init_busy), .init_sel(init_sel));

    // ---------------------------------------------------------------- grid RAM: 2 symbols, written on clk, read on pclk
    (* ram_style = "block" *) reg [31:0] grid [0:2*N-1];
    reg  wsel, started;
    wire grid_wsel = init_busy ? init_sel : wsel;
    always @(posedge clk) if (grid_we) grid[{grid_wsel, grid_k}] <= {grid_re, grid_im};
    reg  rsel;                                       // pclk: buffer being/next copied to the FFT
    always @(posedge pclk) if (fft_rd_en) fft_rd_data <= grid[{rsel, fft_rd_addr}];
    // buffer flags: gtog (clk) flips when a symbol is complete; ctog (pclk) flips when it has been copied
    reg [1:0] gtog, ctog, ctog_s1, ctog_s2, gtog_s1, gtog_s2;
    always @(posedge clk)  begin ctog_s1 <= ctog; ctog_s2 <= ctog_s1; end
    always @(posedge pclk) begin gtog_s1 <= gtog; gtog_s2 <= gtog_s1; end
    wire [1:0] ready_p = gtog_s2 ^ ctog;             // pclk view: symbol waiting in buffer
    wire [1:0] pending_c = gtog ^ ctog_s2;           // clk view: buffer not yet copied
    wire grid_can_write = ~pending_c[wsel];

    // ---------------------------------------------------------------- CP inserter (write pclk, read clk)
    wire buf_free; wire [1:0] cp_free;
    kbnn_cp_insert #(.LOGN(LOGN), .CP(CP), .WINT(W), .OUT_SHIFT(OUT_SHIFT)) u_cp (
        .wclk(pclk), .wrst(prst), .in_valid(fft_out_valid), .in_sof(fft_out_sof), .in_idx(fft_out_idx), .in_re(fft_out_re), .in_im(fft_out_im),
        .buf_free(buf_free), .free_cnt(cp_free), .head_ready(tx_ready),
        .clk(clk), .rst(rst), .enable(enable && started && tx_run), .adv(tx_adv), .out_valid(tx_valid), .out_sym_start(tx_sym_start), .out_re(tx_re), .out_im(tx_im),
        .underrun(tx_underrun));

    // ---------------------------------------------------------------- FFT client (pclk)
    // request a transform while a symbol waits and the CP inserter will have a buffer for it:
    // inflight = frames copied into the FFT whose output has not started arriving yet
    reg [1:0] inflight;
    assign fft_req = ready_p[rsel] && (cp_free > inflight);
    always @(posedge pclk) begin
        if (prst) begin rsel <= 1'b0; ctog <= 2'b00; inflight <= 2'd0; end
        else begin
            if (fft_ack) begin ctog[rsel] <= ~ctog[rsel]; rsel <= ~rsel; end
            case ({fft_ack, fft_out_valid && fft_out_sof})
                2'b10: inflight <= inflight + 1'b1;
                2'b01: inflight <= inflight - 1'b1;
                default: ;
            endcase
        end
    end

    // ---------------------------------------------------------------- scheduler (clk)
    reg [7:0] sym; reg [1:0] filled;
    assign dbg = {sym, 2'b00, inflight, cp_free, ready_p, pending_c, gtog, ctog, filled, g_busy, grid_done, init_busy, started, wsel, rsel, fft_req, tx_valid};
    always @(posedge clk) begin
        sym_go <= 1'b0; frame_sync <= 1'b0;
        if (rst) begin sym <= 8'd0; wsel <= 1'b0; started <= 1'b0; symbols_built <= 0; filled <= 2'd0; gtog <= 2'b00; end
        else if (enable && !init_busy) begin
            if (!g_busy && !sym_go && grid_can_write && !grid_done) begin
                sym_go <= 1'b1; frame_sym0 <= (sym == 8'd0); sym_l <= sym[3:0] % 14;
                if (sym == 8'd1) frame_sync <= 1'b1;
            end
            if (grid_done) begin
                gtog[wsel] <= ~gtog[wsel]; wsel <= ~wsel; symbols_built <= symbols_built + 1'b1;
                sym <= (sym == NSYM_FRAME - 1) ? 8'd0 : sym + 1'b1;
                if (filled != 2'd2) filled <= filled + 1'b1;
                if (filled == 2'd1) started <= 1'b1;      // start streaming once two symbols are ready
            end
        end
    end
endmodule

// The DMA stream can resume mid-cell after acquiring a profile or flushing a
// prefetch word. Each UDP cell must start at the first byte of one 78-byte
// LDPC payload so that switching RF senders never splices two cells together.
// Search for a header, replay it under backpressure, then pass 74 bytes. A
// stalled input stays stalled. Raw DMA is a combinational bypass.
module kbnn_cell_align (
    input wire clk, rst, enable, addressed,
    input wire in_valid, input wire [7:0] in_data, output wire in_ready,
    output wire out_valid, output wire [7:0] out_data, input wire out_ready
);
    localparam SEEK=2'd0, PREFIX=2'd1, BODY=2'd2;
    reg [1:0] state, index;
    reg [6:0] remaining;
    reg [7:0] magic;
    always @* case (index)
        0: magic="K";
        1: magic="U";
        2: magic="D";
        default: magic=addressed ? "2" : "1";
    endcase
    wire aligned = enable === 1'b1;
    assign in_ready = !aligned ? out_ready : state==SEEK || (state==BODY && out_ready);
    assign out_valid = !aligned ? in_valid : state==PREFIX || (state==BODY && in_valid);
    assign out_data = aligned && state==PREFIX ? magic : in_data;
    always @(posedge clk) begin
        if (rst || !aligned) begin state<=SEEK; index<=0; remaining<=0; end
        else case (state)
            SEEK: if (in_valid) begin
                if (in_data==magic) begin
                    index<=index+1'b1;
                    if (index==3) state<=PREFIX;
                end else index<=in_data=="K" ? 1 : 0;
            end
            PREFIX: if (out_ready) begin
                index<=index+1'b1;
                if (index==3) begin state<=BODY; remaining<=74; end
            end
            BODY: if (in_valid && out_ready) begin
                remaining<=remaining-1'b1;
                if (remaining==1) state<=SEEK;
            end
            default: state<=SEEK;
        endcase
    end
endmodule
