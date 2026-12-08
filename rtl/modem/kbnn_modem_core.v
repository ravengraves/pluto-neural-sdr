// kbnn_modem_core: full-duplex OFDM modem core = kbnn_tx_top + kbnn_rx_top + the shared FFT, without the
// AXI register file (kbnn_modem_top wraps it). Sample domain `clk` (AD9361 interface clock, one sample per
// `tx_adv`/`in_valid`), processing domain `pclk` (100 MHz: FFT, equaliser, decoder).
`timescale 1ns/1ps
module kbnn_modem_core #(
    parameter integer LOGN = 10,
    parameter integer CP = 72,
    parameter integer USED = 624,
    parameter integer NSYM_FRAME = 14,
    parameter integer LDPC_P = 32,
    parameter TW_DIR = "rtl/fft/twiddles/",

    parameter PROG_FILE = "rtl/ldpc/kbnn_ldpc_bg2_z64_prog.hex",
    parameter EDGE_FILE = "rtl/ldpc/kbnn_ldpc_bg2_z64_edges.hex",
    parameter TANH_FILE = "rtl/xnor/kbnn_tanh_q64.hex"
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               pclk,
    input  wire               prst,
    // configuration (static while enabled)
    input  wire               bootstrap, boot_ue, rx_bootstrap, rx_boot_ue, boot_lost, boot_tx_reset_p,
    input wire [7:0] tx_address,
    input wire align_cells,
    input wire listen_peers,
    output wire [7:0] frame_source,
    input  wire [31:0]        tx_profile,
    input wire [31:0] expected_profile,
    output wire [4:0] neural_status,
    output wire [31:0]        peer_profile,
    output wire [23:0]        peer_status,
    input  wire               tx_enable,
    input  wire               tx_run,           // TDD frame release (kbnn_tdd_ctl; 1 = continuous)
    output wire               tx_ready,
    input  wire               rx_mute,          // TDD: detector off (own TX, slots not received)
    output wire [31:0]        rx_since_start,
    output wire               rx_locked,
    output wire               rx_frame_start,
    input  wire               rx_fw_start,      // TDD burst tracking (kbnn_tdd_ctl <-> kbnn_rx_top)
    input  wire               rx_trk,
    input  wire [4:0]         rx_peer,
    output wire               rx_tr_v,
    output wire signed [11:0] rx_tr_err,
    input  wire               rx_enable,
    input  wire [1:0]         mod,              // TX MCS
    input  wire [5:0]         e_blocks,
    input  wire [4:0]         max_iter,         // RX MCS (own register RX_MCS)
    input  wire [1:0]         rx_mod,
    input  wire [5:0]         rx_e_blocks,
    input  wire [1:0]         tx_rep,           // repetition log2 R per direction (TX: sample domain; RX: re-registered in kbnn_rx_top)
    input  wire [1:0]         rx_rep,
    input  wire [103:0]       tx_mask,          // per-RE resource masks (kbnn_re_mask layout, 1 = used), quasi-static
    input  wire [103:0]       rx_mask,
    input  wire [7:0]         tx_band,          // active subcarrier groups (8'hFF = full width): TX in the sample domain,
    input  wire [7:0]         rx_band,          //   RX in the processing domain (pclk); the same value (TDD: one band)
    input  wire               tx_rs,            // RS density 0 comb4, 1 comb2 (docs/TDD.md section 2), sample domain
    input  wire               rx_rs,            //   the same, processing domain

    input  wire [31:0]        sigma2,
    input  wire [15:0]        w_scale,
    input  wire [23:0]        sync_cfg,
    input  wire [31:0]        sync_ctl,
    output wire [31:0]        sync_stat,
    // BNN symbol correction (processing domain; docs/BNN_DEC_INTERFACE.md)
    input  wire               eng_rst,
    input  wire [31:0]        bnn_ctrl,
    input  wire               bnn_we,
    input  wire               bnn_re,
    input  wire [15:0]        bnn_addr,
    input  wire [31:0]        bnn_wdata,
    output wire [31:0]        bnn_rdata,
    output wire               bnn_rvalid,
    output wire [31:0]        bnn_status,
    // TX payload bytes -> DAC samples
    input  wire               byte_valid,
    input  wire [7:0]         byte_data,
    output wire               byte_ready,
    input  wire               tx_adv,
    output wire               tx_valid,
    output wire               tx_sym_start,
    output wire signed [15:0] tx_re,
    output wire signed [15:0] tx_im,
    output wire               tx_underrun,
    // ADC samples -> decoded 32-bit words
    input  wire               in_valid,
    input  wire signed [15:0] in_re,
    input  wire signed [15:0] in_im,
    input  wire               word_rd,
    output wire [31:0]        word_data,
    output wire               word_empty,
    // status
    output wire [31:0]        blocks_sent,
    output wire [31:0]        idle_blocks,
    output wire [31:0]        symbols_built,
    output wire [31:0]        blocks_ok,
    output wire [31:0]        blocks_bad,
    output wire [31:0]        blocks_idle,
    output wire [31:0]        frames_synced,
    output wire [31:0]        rx_overruns,
    output wire signed [31:0] cfo_inc,
    output wire signed [15:0] cpe_angle,
    output wire [31:0]        rx_noise,          // pclk: equaliser noise estimate (RX_NOISE / RX_SIG registers)
    output wire [31:0]        rx_sig,
    output wire               fifo_overflow,
    output wire               fft_busy,
    output wire [31:0]        dbg_tx,
    output wire [31:0]        dbg_rx,
    output wire [31:0]        dbg_fft
);
    localparam integer W = 18;
    wire t_req, t_ack, t_rd_en, t_ov, t_osof; wire [LOGN-1:0] t_rd_addr, t_oidx; wire [31:0] t_rd_data; wire signed [W-1:0] t_ore, t_oim;
    wire r_req, r_ack, r_rd_en, r_ov, r_osof; wire [LOGN-1:0] r_rd_addr, r_oidx; wire [31:0] r_rd_data; wire signed [W-1:0] r_ore, r_oim;

    kbnn_tx_top #(.LOGN(LOGN), .CP(CP), .USED(USED), .NSYM_FRAME(NSYM_FRAME), .W(W), .PROG_FILE(PROG_FILE)) u_tx (
        .clk(clk), .rst(rst | ~tx_enable), .enable(tx_enable), .tx_run(tx_run), .tx_ready(tx_ready), .tx_adv(tx_adv), .mod(mod), .re_mask(tx_mask), .band(tx_band),
        .bootstrap(bootstrap), .boot_ue(boot_ue), .boot_profile(tx_profile), .source(tx_address), .align_cells(align_cells),
        .rs(tx_rs), .e_blocks(e_blocks), .rep_l2(tx_rep),
        .byte_valid(byte_valid), .byte_data(byte_data), .byte_ready(byte_ready),
        .tx_valid(tx_valid), .tx_sym_start(tx_sym_start), .tx_re(tx_re), .tx_im(tx_im), .tx_underrun(tx_underrun),
        .blocks_sent(blocks_sent), .idle_blocks(idle_blocks), .symbols_built(symbols_built),
        .pclk(pclk), .prst(prst || (boot_tx_reset_p === 1'b1)), .fft_req(t_req), .fft_ack(t_ack), .fft_rd_en(t_rd_en), .fft_rd_addr(t_rd_addr), .fft_rd_data(t_rd_data),
        .fft_out_valid(t_ov), .fft_out_sof(t_osof), .fft_out_idx(t_oidx), .fft_out_re(t_ore), .fft_out_im(t_oim), .dbg(dbg_tx));

    kbnn_rx_top #(.LOGN(LOGN), .CP(CP), .USED(USED), .NSYM_FRAME(NSYM_FRAME), .LDPC_P(LDPC_P), .W(W), .EDGE_FILE(EDGE_FILE), .TANH_FILE(TANH_FILE)) u_rx (
        .clk(clk), .rst(rst | ~rx_enable), .in_valid(in_valid), .in_re(in_re), .in_im(in_im), .enable(rx_enable),
        .bootstrap(rx_bootstrap), .boot_local_ue(rx_boot_ue), .boot_lost(boot_lost), .boot_profile(peer_profile), .listen_peers(listen_peers), .frame_source(frame_source), .boot_status(peer_status), .expected_profile(expected_profile), .neural_status(neural_status),
        .pclk(pclk), .prst(prst), .mod(rx_mod), .re_mask(rx_mask), .band(rx_band), .rs(rx_rs), .mute(rx_mute),
        .eng_rst(eng_rst), .bnn_ctrl(bnn_ctrl), .bnn_we(bnn_we), .bnn_re(bnn_re), .bnn_addr(bnn_addr), .bnn_wdata(bnn_wdata),
        .bnn_rdata(bnn_rdata), .bnn_rvalid(bnn_rvalid), .bnn_status(bnn_status), .e_blocks(rx_e_blocks), .rep_l2(rx_rep), .max_iter(max_iter), .sigma2(sigma2), .w_scale(w_scale), .sync_cfg(sync_cfg), .sync_ctl(sync_ctl), .sync_stat(sync_stat),
        .word_rd(word_rd), .word_data(word_data), .word_empty(word_empty),
        .blocks_ok(blocks_ok), .blocks_bad(blocks_bad), .blocks_idle(blocks_idle), .frames_synced(frames_synced), .rx_since_start(rx_since_start), .rx_locked(rx_locked), .rx_frame_start(rx_frame_start),
        .fw_start(rx_fw_start), .trk(rx_trk), .peer(rx_peer), .tr_v(rx_tr_v), .tr_err(rx_tr_err),
        .cfo_inc(cfo_inc), .cpe_angle(cpe_angle), .noise_acc(rx_noise), .sig_acc(rx_sig), .fifo_overflow(fifo_overflow), .rx_overruns(rx_overruns),
        .fft_req(r_req), .fft_ack(r_ack), .fft_rd_en(r_rd_en), .fft_rd_addr(r_rd_addr), .fft_rd_data(r_rd_data),
        .fft_out_valid(r_ov), .fft_out_sof(r_osof), .fft_out_idx(r_oidx), .fft_out_re(r_ore), .fft_out_im(r_oim), .dbg(dbg_rx));

    kbnn_fft_shared #(.LOGN(LOGN), .W(W), .TW_DIR(TW_DIR)) u_fft (.clk(pclk), .rst(prst),
        .tx_req(t_req), .tx_ack(t_ack), .tx_rd_en(t_rd_en), .tx_rd_addr(t_rd_addr), .tx_rd_data(t_rd_data),
        .tx_out_valid(t_ov), .tx_out_sof(t_osof), .tx_out_idx(t_oidx), .tx_out_re(t_ore), .tx_out_im(t_oim),
        .rx_req(r_req), .rx_ack(r_ack), .rx_rd_en(r_rd_en), .rx_rd_addr(r_rd_addr), .rx_rd_data(r_rd_data),
        .rx_out_valid(r_ov), .rx_out_sof(r_osof), .rx_out_idx(r_oidx), .rx_out_re(r_ore), .rx_out_im(r_oim), .busy(fft_busy), .dbg(dbg_fft));
endmodule
