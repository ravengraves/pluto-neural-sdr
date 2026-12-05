// kbnn_modem_top: modem block between the ADI DMA pack/unpack cores and axi_ad9361.
//   mode 0  passthrough (stock behaviour without the FIR filters)
//   mode 1  OFDM modem: TX DMA words = payload bytes -> kbnn_modem_core (TX) -> DAC; ADC -> core (RX) ->
//           decoded bytes -> RX DMA words                           (MODEM_FULL = 1 builds only)
//   mode 2  OFDM TX + raw ADC samples to the RX DMA (recording for training data)
//   mode 3  test pattern: TX square wave, RX sample-counter ramp
// Control: AXI4-Lite at 0x43C0_0000 (stock device tree's mwipcore window) on sys_cpu_clk (100 MHz, also
// the receiver's processing clock); the data path runs on the AD9361 l_clk.
//
// Register map (32-bit words)
//   0 ID 0x4B424E4E    1 VERSION      2 MODE        3 TONE_INC (square period log2 [3:0])  4 TONE_AMP
//   32 SLOT_RX (wo, below); 33 AGC_CFG (wo), 34 AGC_STAT (ro) (v0x0007_4000, docs/TDD.md section 3.6); 35..39 unused, read 0
//   33 AGC_CFG: [0] enable (TDD roles; 0: every gain entry and the chip-index copy follow the seed), [7:1] seed index (the gain the host
//      set before enabling), [14:8] index maximum (the chip's), [20:15] target L (1.5 dB units, L = 4 log2(RX_LEVEL) - 40), [27:21] the
//      ceiling of the no-frame ramp
//   34 AGC_STAT: [31:20] CTRL_IN pulses (wrap); last update: [19:13] new index, [12:8] entry (nr: slot), [7] fast attack; [6:0] the chip
//      index now
//   49 SYNC_CTL: the detector is the host preset adaptive-hys as constants (kbnn_rx_top: gate 1, two-sample open, adaptive plateau end with
//      the default DTHR, K = 3, one missed frame tolerated, no re-sync hysteresis; the other syncfix modes are gone, v0x0007_2000):
//     [27:20] rs_thr in samples (0 = 24): a detection within rs_thr of the free-running frame grid confirms it, a larger deviation re-syncs
//     [31:28] detector threshold in a tracked slot (x 8 / 256, 0 = SYNC_THR)
//     [15]    grid_en (forced on with a TDD role; role 0: as written): a frame the CP remover free-runs into without an accept / confirm
//             for it (the silence between bursts) is not equalised
//   50 SYNC_STAT (read-only, sample domain) {lock timeouts[7:0], 0[7:0], confirmed frames + tracking measurements[15:0]}. RX_FRAMES (19) = re-syncs
//   TDD (v0x0007_0000, docs/TDD.md; replaces asymmetric FDD v0x0006): all boards on one carrier and one band, any board nr or ue.
//   Superframe = P slots, slot 0 = the nr's two frames back to back + GS guard symbols, slots 1..P-1 = one frame + GS guard symbols;
//   frames released sample-accurately at their slot start (kbnn_tdd_ctl), the TX chain powered only in its own slots (ENSM pins).
//   45 TDD_TXMASK: own transmit slots (bit s; slot 0 = nr only)     46 TDD_RXMASK: received slots (0 = all slots not in TDD_TXMASK)
//   51 TDD_CFG: [1:0] role 0 continuous (no slots, TX / RX always: single link, loopback, captures), 1 nr, 2 ue; [6:2] P - 1; [9:7] GS
//      (0 = 1); [18] per-slot RX scaling (nr: digital shift and squelch per UL slot from the SLOT_RX table, register 32); [31:20] TA (ue
//      timing advance, s12 samples). Fixed since v0x0007_2000 (the bits [17:13] are ignored): ENSM pin mode 1 (FDD-independent: ENABLE =
//      RX chain, off during the own TX window; TXNRX = own TX window), burst tracking (docs/TDD.md 3.4: a peer's known bursts are started
//      at their expected sample, detector pulses only measure timing / CFO; SYNC_CTL[31:28] = tracking threshold), per-peer CFO.
//      With a role the receiver gets SYNC_CTL[15] = 1 and its input is zeroed during the own TX window + RXTAIL and outside the receive
//      slots (detector muted 1000 samples longer).
//   52 TDD_STAT (ro): {[31] referenced (ue) / running (nr), [30:28] superframes since the last good reference, [27:16] ignored
//      candidates (ue) / skipped own slots (nr), [15:0] references (ue) / superframes (nr)}
//   53 RX_MCS: [31] = 1: the receiver uses {[1:0] mod, [13:8] e_blocks, [20:16] max_iter, [25:24] repetition} from here instead of register 11 (MCS),
//      which then sets the transmitter only (DL and UL have their own MCS); 0 = register 11 for both
//   54 BAND_CFG: [7:0] band = active subcarrier groups for TX and RX (contiguous, 0 = all 8); [8] RS density (0 comb4, 1 comb2; the sync
//      symbol is always the sync TS, docs/TDD.md section 2; [11:9] ignored); [31:16] TX gain Q4.12 applied to the DAC samples with
//      saturation (0 = automatic: sqrt(8 / n) for n band groups).
//   55 TDD_TIME: [7:0] LEAD (TXNRX before the first frame sample), [15:8] TAIL (after the last), [31:24] RXTAIL x 4 (receiver blanking
//      after the TX window), samples
//   56 TDD_ULOFF (ro, nr): {[31] valid, [20:16] slot, [15:0] offset s16} of the last received frame start against its slot start
//   5 ADC_VALID_CNT    6 DAC_VALID_CNT 7 SCRATCH    8 STATUS {dac_dunf_seen, adc_dovf_seen}   13 W_SCALE[15:0] | RX_SHIFT[18:16] | SYNC_SQUELCH_EXP[24:19]   4 TONE_AMP[15:0] | SYNC_THR_Q8[23:16] | SYNC_MARGIN[31:24] (0 = RTL defaults 128 / 8)   3 TONE_INC[3:0] ([31:8] unused)
//   9 RX_SAMPLES       10 TX_SAMPLES  11 MCS {mod[1:0], e_blocks[13:8], max_iter[20:16], [25:24] log2 R repetition (v0x0007_0400, 3 = 2)}
//   12 SIGMA2 (Q4.26)  13 W_SCALE (Q8.8)  14 TX_BLOCKS_SENT  15 TX_IDLE_BLOCKS  16 RX_BLOCKS_OK
//   17 RX_BLOCKS_BAD   18 RX_BLOCKS_IDLE 19 RX_FRAMES_SYNCED 20 RX_CFO_INC 21 RX_CPE_ANGLE 22 TX_SYMBOLS
//   23 RX_OVERRUNS (symbols dropped: FFT late)  24 TX_UNDERRUNS (symbols replaced by zeros: IFFT late)
//   debug (read-only): 25 DBG_TX {sym[7:0],2'b0,inflight,cp_free,ready_p,pending_c,gtog,ctog,filled,g_busy,grid_done,
//   init_busy,started,wsel,rsel,fft_req,tx_valid}  26 DBG_RX {cur_sym[7:0],inflight,sr_filled,rx_ready_p,rx_waiting_c,
//   rwb,rrb,pending,ce_busy,locked,start_pending,cp_active,fft_req,cp_sof_cnt[7:0]}  27 DBG_FFT {tx_acks[11:0],
//   rx_acks[11:0],side,last,copying,hold,ld_ready,busy,tx_req,rx_req}  28 DBG_BYTES {bytes_accepted[15:0],words_pulled[15:0]}
//   29 RX_LEVEL (sum |I|+|Q| over the 13 symbols after the last detected frame start, always)  30 DBG_RXWORD last decoded word written to the RX DMA
//   31 DBG_MISC {last 16 clk of adc_valid_i0, byte_ready, byte_valid, tx_word_v, upack_rd_en, 12'b0}
//   BNN symbol correction (v0x0004_0000, docs/BNN_DEC_INTERFACE.md section 5; change BNN_CTRL only in MODE 0):
//   40 BNN_CTRL {[0] enable (0 = soft reset of the wrapper), [1] zero delta, [2] soft demapper, [11:8] modulation code (0..2 single-modulation
//   image, 0xF = multi-head image serving mod 0..2; v0x0005_0000 feature spec v3, docs section 8), [16] feature mode}
//   41 BNN_ADDR engine bus word address (auto-increment
//   after each BNN_DATA write / read request; 0x4007 wraps to 0x4000)   42 BNN_DATA w: engine write at BNN_ADDR, r: last read
//   result   43 BNN_OP w: [31] = 1 commit the staging row to WRAM row [15:0], [31] = 0 read request at BNN_ADDR
//   44 BNN_STATUS {overruns[7:0], symbols[7:0], 1'b0, decoder_mod[1:0], decoder_ready, 1'b0, group[2:0], state[3:0], 2'b0, active, engine busy}
//   Equaliser noise estimate (read-only, processing clock = AXI clock, updated once per data symbol 5..13 of a received frame,
//   held otherwise, 0 in MODE 0; kbnn_chan_eq header): 47 RX_NOISE = (sum over the symbol's 52 pilots of
//   |ls - e^(j theta) h_old|^2) >> 10 (LS estimate against the comb-table entry it replaces, best common rotation; Q2.13 H,
//   so Q26 units)   48 RX_SIG = (sum |ls|^2 + |h_old|^2) >> 11.  Host: sigma2 (register 12, Q4.26 of |H|^2) =
//   RX_NOISE * 1024 / (2 * 52) (two noisy looks per pilot); W_SCALE[15:0] = 2 A^2 c / (sigma2 / 2^26) with A^2 = 1/2, 1/10,
//   1/42 (QPSK/16/64-QAM) and c ~ 4 LLR LSB per nat (the weight scales the 6-bit LLRs; 256 / sigma2 saturates them); mean
//   pilot |H|^2 = RX_SIG * 2048 / 104 - sigma2, SNR = |H|^2 / sigma2 (host/pluto_modem_test.py calibrate_sigma2, --auto-sigma2)
`timescale 1ns/1ps
module kbnn_modem_top #(
    parameter [31:0] VERSION = 32'h0007_FE1F,     // full builds read VERSION | 0x100 (MODEM_FULL flag); 0x0010 compiled neural demapper, 0x0001 phase-scrambled repetition, 0x0002 median CFO / applied-CFO readback, 0x0004 bounded tracking updates, 0x0008 DMA underflow-aware payload;
                                                  // minor bits = features: 0x0200 burst tracking,
                                                  // 0x0400 repetition, 0x0800 per-slot RX scaling (SLOT_RX), 0x1000 TX chain off when idle,
                                                  // 0x2000 fixed paths (sync TS, comb4 / comb2, tracking, ENSM mode 1; docs/TDD.md section 11),
                                                  // 0x4000 AGC (CTRL_IN pulses, registers 33..35), 0x8000 full-width gain-dependent squelch
    parameter integer MODEM_FULL = 0,
    parameter integer LOGN = 10,
    parameter integer CP = 72,
    parameter integer USED = 624,
    parameter integer NSYM_FRAME = 140,
    parameter integer LDPC_P = 32,
    parameter integer DEBUG = 1,           // 0: registers 25-31 read 0 and their logic is pruned (~0.3 k LUT, Z7010 fit)
    parameter TW_DIR = "",
    parameter PROG_FILE = "kbnn_ldpc_bg2_z64_prog.hex",
    parameter EDGE_FILE = "kbnn_ldpc_bg2_z64_edges.hex",
    parameter TANH_FILE = "kbnn_tanh_q64.hex"
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        adc_valid_i0, adc_valid_q0, adc_valid_i1, adc_valid_q1,
    input  wire        adc_enable_i0, adc_enable_q0, adc_enable_i1, adc_enable_q1,
    input  wire [15:0] adc_data_i0, adc_data_q0, adc_data_i1, adc_data_q1,
    output wire        adc_dovf,
    output reg         cpack_fifo_wr_en,
    output reg         cpack_enable_0, cpack_enable_1, cpack_enable_2, cpack_enable_3,
    output reg  [15:0] cpack_fifo_wr_data_0, cpack_fifo_wr_data_1, cpack_fifo_wr_data_2, cpack_fifo_wr_data_3,
    input  wire        cpack_fifo_wr_overflow,
    output reg         upack_fifo_rd_en,
    output reg         upack_enable_0, upack_enable_1, upack_enable_2, upack_enable_3,
    input  wire [15:0] upack_fifo_rd_data_0, upack_fifo_rd_data_1, upack_fifo_rd_data_2, upack_fifo_rd_data_3,
    input  wire        upack_fifo_rd_underflow,
    input  wire        dac_valid_i0, dac_valid_q0, dac_valid_i1, dac_valid_q1,
    input  wire        dac_enable_i0, dac_enable_q0, dac_enable_i1, dac_enable_q1,
    output reg  [15:0] dac_data_i0, dac_data_q0, dac_data_i1, dac_data_q1,
    output wire        dac_dunf,
    output wire        ensm_enable,       // AD9363 ENABLE / TXNRX (axi_ad9361 up_enable / up_txnrx), kbnn_tdd_ctl
    output wire        ensm_txnrx,
    output wire [3:0]  ctrl_in,           // AD9363 CTRL_IN[3:0] (system_top gpio_ctl): MGC gain pulses, kbnn_agc
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 s_axi_aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi, ASSOCIATED_RESET s_axi_aresetn" *)
    input  wire        s_axi_aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 s_axi_aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        s_axi_aresetn,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWVALID" *) input  wire        s_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWADDR" *)  input  wire [15:0] s_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWPROT" *)  input  wire [2:0]  s_axi_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWREADY" *) output wire        s_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WVALID" *)  input  wire        s_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WDATA" *)   input  wire [31:0] s_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WSTRB" *)   input  wire [3:0]  s_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WREADY" *)  output wire        s_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi BVALID" *)  output wire        s_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi BRESP" *)   output wire [1:0]  s_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi BREADY" *)  input  wire        s_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARVALID" *) input  wire        s_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARADDR" *)  input  wire [15:0] s_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARPROT" *)  input  wire [2:0]  s_axi_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARREADY" *) output wire        s_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RVALID" *)  output wire        s_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RDATA" *)   output wire [31:0] s_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RRESP" *)   output wire [1:0]  s_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RREADY" *)  input  wire        s_axi_rready
);
    localparam integer NREG = 57;                       // 0..31 control/status, 32 SLOT_RX, 33..35 AGC, 40..44 BNN, 45..46 TDD slot masks, 47..48 noise, 49..50 sync options/status, 51..52 TDD config / status, 53 RX MCS, 54 band / pilot pattern, 55 TDD timing, 56 uplink offset
    wire [NREG*32-1:0] wr_regs;
    wire [NREG-1:0]    wr_strobe;
    reg  [NREG*32-1:0] rd_regs;
    kbnn_axi_lite_regs #(.NREG(NREG), .AW(6), .RB_MASK(57'h0ea69000000389c)) u_regs (   // RB_MASK: registers that read back their written value (none of the rd_regs overrides below; recompute if the map changes)
        .s_axi_aclk(s_axi_aclk), .s_axi_aresetn(s_axi_aresetn),
        .s_axi_awvalid(s_axi_awvalid), .s_axi_awaddr(s_axi_awaddr), .s_axi_awprot(s_axi_awprot), .s_axi_awready(s_axi_awready),
        .s_axi_wvalid(s_axi_wvalid), .s_axi_wdata(s_axi_wdata), .s_axi_wstrb(s_axi_wstrb), .s_axi_wready(s_axi_wready),
        .s_axi_bvalid(s_axi_bvalid), .s_axi_bresp(s_axi_bresp), .s_axi_bready(s_axi_bready),
        .s_axi_arvalid(s_axi_arvalid), .s_axi_araddr(s_axi_araddr), .s_axi_arprot(s_axi_arprot), .s_axi_arready(s_axi_arready),
        .s_axi_rvalid(s_axi_rvalid), .s_axi_rdata(s_axi_rdata), .s_axi_rresp(s_axi_rresp), .s_axi_rready(s_axi_rready),
        .wr_regs(wr_regs), .wr_strobe(wr_strobe), .rd_regs(rd_regs));

    // control registers (AXI domain) -> data-path domain: quasi-static, double-registered
    wire [1:0]  r_mode_a = wr_regs[2*32 +: 2];
    wire [31:0] r_tone_inc_a = wr_regs[3*32 +: 32];
    wire [15:0] r_tone_amp_a = wr_regs[4*32 +: 16];
    wire [23:0] r_sync_cfg_a = {2'd0, wr_regs[13*32 + 19 +: 6], wr_regs[4*32 + 16 +: 16]};   // {squelch exp (W_SCALE[24:19]), sync margin, sync threshold Q8}; 0 = RTL defaults/off
    wire [31:0] r_sync_ctl_a = wr_regs[49*32 +: 32];                // SYNC_CTL, see the register map
    wire [31:0] r_mcs_a = wr_regs[11*32 +: 32];
    wire [31:0] r_rxmcs_a = wr_regs[53*32 +: 32];
    reg  [1:0]  mode_s1, mode;
    reg  [31:0] tone_inc_s1, tone_inc;
    reg  [15:0] tone_amp_s1, tone_amp;
    reg  [23:0] sync_cfg_s1, sync_cfg;
    reg  [31:0] sync_ctl_s1, sync_ctl;
    reg  [31:0] mcs_s1, mcs, rxmcs_s1, rxmcs;
    always @(posedge clk) begin
        mode_s1 <= r_mode_a; mode <= mode_s1;
        tone_inc_s1 <= r_tone_inc_a; tone_inc <= tone_inc_s1;
        tone_amp_s1 <= r_tone_amp_a; tone_amp <= tone_amp_s1;
        sync_cfg_s1 <= r_sync_cfg_a; sync_cfg <= sync_cfg_s1;
        sync_ctl_s1 <= r_sync_ctl_a; sync_ctl <= sync_ctl_s1;
        mcs_s1 <= r_mcs_a; mcs <= mcs_s1;
        rxmcs_s1 <= r_rxmcs_a; rxmcs <= rxmcs_s1;
    end
    // BNN engine bus access (AXI clock = processing clock): BNN_ADDR auto-increments, BNN_DATA writes, BNN_OP commits / reads
    reg  [15:0] eng_addr, eng_waddr; reg eng_we, eng_re; reg [31:0] eng_wdata, eng_rdata;
    wire [31:0] bnn_rdata, bnn_status; wire bnn_rvalid;
    wire [15:0] eng_addr_inc = (eng_addr == 16'h4007) ? 16'h4000 : eng_addr + 16'd1;
    always @(posedge s_axi_aclk) begin
        eng_we <= 1'b0; eng_re <= 1'b0;
        if (!s_axi_aresetn) begin eng_addr <= 16'd0; eng_rdata <= 32'd0; end
        else begin
            if (wr_strobe[41]) eng_addr <= wr_regs[41*32 +: 16];
            else if (wr_strobe[42]) begin eng_we <= 1'b1; eng_waddr <= eng_addr; eng_wdata <= wr_regs[42*32 +: 32]; eng_addr <= eng_addr_inc; end
            else if (wr_strobe[43]) begin
                if (wr_regs[43*32 + 31]) begin eng_we <= 1'b1; eng_waddr <= 16'h4800; eng_wdata <= {16'd0, wr_regs[43*32 +: 16]}; end
                else begin eng_re <= 1'b1; eng_waddr <= eng_addr; eng_addr <= eng_addr_inc; end
            end
            if (bnn_rvalid) eng_rdata <= bnn_rdata;
        end
    end
    wire [1:0] mcs_mod = mcs[1:0];
    wire [5:0] mcs_e   = mcs[13:8];
    wire [4:0] mcs_it  = mcs[20:16];
    wire [31:0] mcs_rx = rxmcs[31] ? rxmcs : mcs;           // RX_MCS (53) [31] = 1: the receiver's own MCS (DL / UL)
    wire       modem_on = (mode == 2'd1) || (mode == 2'd2);
    wire       prst = ~s_axi_aresetn;

    // counters (data-path domain)
    reg [31:0] adc_valid_cnt, dac_valid_cnt, rx_samples, tx_samples;
    reg dunf_seen, dovf_seen;
    always @(posedge clk) begin
        if (rst) begin
            adc_valid_cnt <= 0; dac_valid_cnt <= 0; rx_samples <= 0; tx_samples <= 0; dunf_seen <= 1'b0; dovf_seen <= 1'b0;
        end else begin
            if (adc_valid_i0) adc_valid_cnt <= adc_valid_cnt + 1'b1;
            if (dac_valid_i0) dac_valid_cnt <= dac_valid_cnt + 1'b1;
            if (cpack_fifo_wr_en) rx_samples <= rx_samples + 1'b1;
            if (dac_valid_i0) tx_samples <= tx_samples + 1'b1;
            if (upack_fifo_rd_underflow) dunf_seen <= 1'b1;
            if (cpack_fifo_wr_overflow) dovf_seen <= 1'b1;
        end
    end

    // test pattern
    reg [15:0] sq_cnt;
    reg signed [15:0] tone_re, tone_im;
    always @(posedge clk) begin
        if (rst) sq_cnt <= 16'd0;
        else if (dac_valid_i0) sq_cnt <= sq_cnt + 1'b1;
        tone_re <= sq_cnt[tone_inc[3:0]] ? -$signed(tone_amp) : $signed(tone_amp);
        tone_im <= 16'sd0;
    end

    // ------------------------------------------------------------------ OFDM modem (optional)
    wire        tx_valid, tx_sym_start, tx_underrun; wire signed [15:0] tx_re, tx_im;
    wire [31:0] blocks_sent, idle_blocks, symbols_built, blocks_ok, blocks_bad, blocks_idle, frames_synced;
    wire signed [31:0] cfo_inc; wire signed [15:0] cpe_angle; wire [31:0] rx_noise, rx_sig;
    always @(posedge clk) if (rst || !modem_on) tx_underruns <= 0; else if (tx_underrun) tx_underruns <= tx_underruns + 1'b1;
    wire        byte_ready, word_empty; wire [31:0] word_data;
    wire        byte_valid; wire [7:0] byte_data; reg [1:0] tx_bcnt; reg [31:0] tx_word; reg tx_word_v;
    wire [31:0] dbg_tx, dbg_rx, dbg_fft;
    // ---------------- TDD (docs/TDD.md; registers 45 TDD_TXMASK, 46 TDD_RXMASK, 51 TDD_CFG, 52 TDD_STAT, 54 BAND_CFG, 55 TDD_TIME,
    // 56 TDD_ULOFF: see the header). Quasi-static (false path from wr_regs to the _s1 stage, constr xdc); no SRL: Vivado would merge _s1
    // into an SRL and the false path would no longer match (seen as -2.4 ns on wr_regs -> *_reg_srl2 before the attribute)
    localparam integer SYM_SAMPLES = (1 << LOGN) + CP;
    wire [31:0] rx_since_start; wire rx_locked, rx_frame_start; wire [31:0] sync_stat;
    (* shreg_extract = "no" *) reg [31:0] txm_s1, txm, rxm_s1, rxm, tcfg_s1, tcfg, ttim_s1, ttim, bcfg_s1, bcfg;
    always @(posedge clk) begin
        txm_s1 <= wr_regs[45*32 +: 32]; txm <= txm_s1;
        rxm_s1 <= wr_regs[46*32 +: 32]; rxm <= rxm_s1;
        tcfg_s1 <= wr_regs[51*32 +: 32]; tcfg <= tcfg_s1;
        ttim_s1 <= wr_regs[55*32 +: 32]; ttim <= ttim_s1;
        bcfg_s1 <= wr_regs[54*32 +: 32]; bcfg <= bcfg_s1;
    end
    wire [1:0] role = tcfg[1:0];                                      // 0 continuous, 1 nr, 2 ue
    wire       tdd_on = (role != 2'd0);
    // SYNC_CTL to the receiver: with a TDD role every frame is a burst: [15] grid_en on (ghost suppression); role 0 passes SYNC_CTL unchanged
    wire [31:0] sync_ctl_rx = tdd_on ? {sync_ctl[31:16], 1'b1, sync_ctl[14:0]} : sync_ctl;
    // band (TX and RX: one carrier, one band) and pilot pattern: TX side from the synchronised copy, RX side in the processing clock
    // = AXI clock (direct)
    function [7:0] band_of; input [7:0] b; begin band_of = (b != 8'd0) ? b : 8'hFF; end endfunction
    reg [7:0] tx_band, rx_band; reg rx_rs;
    always @(posedge clk) tx_band <= band_of(bcfg[7:0]);
    always @(posedge s_axi_aclk) begin rx_band <= band_of(wr_regs[54*32 +: 8]); rx_rs <= wr_regs[54*32 + 8]; end
    // TX gain (narrow band: the same total power on 1/n of the subcarriers): BAND_CFG[31:16] Q4.12, 0 = automatic sqrt(8 / n_groups)
    reg [3:0] tb_n; integer ti;
    always @(*) begin tb_n = 4'd0; for (ti = 0; ti < 8; ti = ti + 1) tb_n = tb_n + tx_band[ti]; end
    reg [15:0] tx_gain;
    always @(posedge clk)
        tx_gain <= (bcfg[31:16] != 16'd0) ? bcfg[31:16] :
                   (tb_n == 4'd1) ? 16'd11585 : (tb_n == 4'd2) ? 16'd8192 : (tb_n == 4'd3) ? 16'd6689 : (tb_n == 4'd4) ? 16'd5793 :
                   (tb_n == 4'd5) ? 16'd5181 : (tb_n == 4'd6) ? 16'd4730 : (tb_n == 4'd7) ? 16'd4379 : 16'd4096;
    wire txg_on = (tx_gain != 16'd4096);
    function signed [15:0] gain_sat;
        input signed [15:0] x; input [15:0] g;
        reg signed [33:0] y;
        begin
            y = ($signed({{18{x[15]}}, x}) * $signed({18'd0, g}) + 34'sd2048) >>> 12;
            gain_sat = (y > 34'sd32767) ? 16'sd32767 : (y < -34'sd32768) ? -16'sd32768 : y[15:0];
        end
    endfunction
    wire signed [15:0] txg_re = gain_sat(tx_re, tx_gain), txg_im = gain_sat(tx_im, tx_gain);
    // slot timing, frame release, ENSM pins, receive gating (kbnn_tdd_ctl); the receiver runs in MODE 1 and 2 (2: raw ADC to the DMA
    // while the slot logic keeps its reference, for TDD captures)
    wire tx_run, tx_ready, rx_blank, det_mute; wire [31:0] tdd_stat, ul_off;
    wire fw_start, rx_trk, tr_v; wire [4:0] rx_peer; wire signed [11:0] tr_err;
    wire agc_tick, agc_cur_rx, agc_nxt_rx, agc_free; wire [4:0] agc_cur_peer, agc_nxt_peer, agc_ev_peer;
    kbnn_tdd_ctl #(.SYM(SYM_SAMPLES), .NSYM_FRAME(14), .LAT(1)) u_tdd (
        .clk(clk), .rst(rst), .enable(modem_on), .role(role), .p_m1(tcfg[6:2]), .gs(tcfg[9:7]), .txmask(txm), .rxmask(rxm),
        .ta(tcfg[31:20]), .lead(ttim[7:0]), .tail(ttim[15:8]), .rxtail(ttim[31:24]), .idle_tx(mode == 2'd3),
        .adv(dac_valid_i0), .rx_tick(adc_valid_i0), .rx_ev(rx_frame_start), .rx_since_start(rx_since_start),
        .tx_ready(tx_ready), .tr_v(tr_v), .tr_err(tr_err), .tx_run(tx_run), .ensm_enable(ensm_enable), .ensm_txnrx(ensm_txnrx),
        .rx_blank(rx_blank), .det_mute(det_mute), .fw_start(fw_start), .trk(rx_trk), .peer(rx_peer), .stat(tdd_stat), .ul_off(ul_off),
        .agc_tick(agc_tick), .agc_cur_rx(agc_cur_rx), .agc_nxt_rx(agc_nxt_rx), .agc_cur_peer(agc_cur_peer), .agc_nxt_peer(agc_nxt_peer),
        .agc_ev_peer(agc_ev_peer), .agc_free(agc_free));
    reg [3:0] trq; always @(posedge clk) trq <= {trq[2:0], tx_run};   // DAC zeros once the streamer has paused (the last sample is out)
    // RX level meter (register 29 RX_LEVEL: sum of |I| + |Q| of the raw samples over the 13 symbols after each received frame start;
    // mean |I|+|Q| per sample = RX_LEVEL / 14248, 0 until the first frame) and the AGC (register 33 AGC_CFG, docs/TDD.md section 3.6):
    // kbnn_agc steps the AD9363 gain index through CTRL_IN in the guard before each received slot
    (* shreg_extract = "no" *) reg [27:0] acfg_s1, acfg;
    always @(posedge clk) begin acfg_s1 <= wr_regs[33*32 +: 28]; acfg <= acfg_s1; end
    wire [25:0] rx_level; wire [31:0] agc_stat; wire agc_blank;
    // noise-referenced squelch: with the AGC on, the detector squelch exponent (W_SCALE[24:19] / SLOT_RX) rises by one (3 dB) per 3 gain
    // indices the chip runs above the seed, so the receiver's own noise never passes it however high a slot's gain goes (on air an empty
    // slot's noise was detected at index 63 and the loop then regulated noise); detection depends on the SNR against the host's margin
    wire [6:0] agc_up = (acfg[0] && agc_stat[6:0] > acfg[7:1]) ? agc_stat[6:0] - acfg[7:1] : 7'd0;
    // Preserve the product before shifting: a 7-bit expression truncates
    // 63*21 to 43 and incorrectly yields 0 instead of 20 squelch steps.
    wire [13:0] agc_sq_product = agc_up * 7'd21;
    reg  [4:0] agc_sq; always @(posedge clk) agc_sq <= agc_sq_product[10:6];
    kbnn_agc #(.LEVEL_SAMPLES(13 * SYM_SAMPLES)) u_agc (
        .clk(clk), .rst(rst), .adc_v(adc_valid_i0), .adc_i(adc_data_i0), .adc_q(adc_data_q0), .rx_level(rx_level),
        .enable(acfg[0] && modem_on && tdd_on), .seed(acfg[7:1]), .idx_max(acfg[14:8]), .ramp_max(acfg[27:21]), .target(acfg[20:15]),
        .ev(rx_frame_start || fw_start), .ev_trk(fw_start), .tr_v(tr_v), .ev_peer(agc_ev_peer), .adv(dac_valid_i0),
        .tick(agc_tick), .cur_rx(agc_cur_rx), .cur_peer(agc_cur_peer), .nxt_rx(agc_nxt_rx), .nxt_peer(agc_nxt_peer), .go_free(agc_free),
        .ctrl_in(ctrl_in), .blank(agc_blank), .stat(agc_stat));
    reg         word_rd;
    wire [31:0] rx_overruns; wire fft_busy;
    reg  [31:0] tx_underruns;
    // RX digital gain: the 12-bit ADC data (sign-extended, |x| <= 2047) is far below the level the RX fixed point was sized
    // for (the equaliser weight is (|H|^2 >> 18) * w_scale: zero at low level, which decodes every block as the all-zero codeword).
    // Register 13 bits [18:16] = left shift 0..7 with saturation to s16; the host picks it from a passthrough RMS measurement.
    // quasi-static control from the AXI clock: two-flop re-registration in the sample clock (false path in kbnn_modem_constr.xdc)
    reg [2:0] rx_shift_s1, rx_shift; always @(posedge clk) begin rx_shift_s1 <= wr_regs[13*32 + 16 +: 3]; rx_shift <= rx_shift_s1; end
    function signed [15:0] sat_shl;
        input signed [15:0] x; input [2:0] k;
        reg signed [23:0] y;
        begin
            y = $signed({{8{x[15]}}, x}) <<< k;
            sat_shl = (y > 24'sd32767) ? 16'sd32767 : (y < -24'sd32768) ? -16'sd32768 : y[15:0];
        end
    endfunction
    // per-slot RX scaling (nr with several ues, TDD_CFG[18], docs/TDD.md section 3.5): ues at very different levels share the analog
    // gain; register 32 SLOT_RX writes {[20:16] slot, [10:8] digital shift, [5:0] squelch exponent} into a 32-entry table read with
    // the current slot (quasi-static, written in MODE 0 or between runs; AXI-clock LUTRAM read in the sample clock, false path)
    (* ram_style = "distributed" *) reg [8:0] slot_rx_tab [0:31];
    always @(posedge s_axi_aclk) if (wr_strobe[32]) slot_rx_tab[wr_regs[32*32 + 16 +: 5]] <= {wr_regs[32*32 + 8 +: 3], wr_regs[32*32 +: 6]};
    wire       srx_on = tcfg[18] && (role == 2'd1);
    wire [8:0] srx = slot_rx_tab[rx_peer];
    wire [2:0] rx_shift_eff = srx_on ? srx[8:6] : rx_shift;
    wire [5:0]  sq_base = srx_on ? srx[5:0] : sync_cfg[21:16];
    wire [6:0]  sq_sum = {1'b0, sq_base} + {2'b00, agc_sq};
    wire [23:0] sync_cfg_rx = {2'd0, (sq_base == 6'd0) ? 6'd0 : sq_sum[6] ? 6'h3F : sq_sum[5:0], sync_cfg[15:0]};
    reg rxg_v; reg signed [15:0] rxg_re, rxg_im;
    always @(posedge clk) begin
        rxg_v <= adc_valid_i0 & ~rst;
        rxg_re <= (rx_blank || agc_blank) ? 16'sd0 : sat_shl(adc_data_i0, rx_shift_eff);                 // TDD gating, AGC gain steps
        rxg_im <= (rx_blank || agc_blank) ? 16'sd0 : sat_shl(adc_data_q0, rx_shift_eff);
    end
    generate if (MODEM_FULL) begin : g_modem
        kbnn_modem_core #(.LOGN(LOGN), .CP(CP), .USED(USED), .NSYM_FRAME(NSYM_FRAME), .LDPC_P(LDPC_P), .TW_DIR(TW_DIR),
                          .PROG_FILE(PROG_FILE), .EDGE_FILE(EDGE_FILE), .TANH_FILE(TANH_FILE)) u_core (
            .clk(clk), .rst(rst), .pclk(s_axi_aclk), .prst(prst | !(r_mode_a == 2'd1 || r_mode_a == 2'd2)),
            .tx_enable(modem_on), .tx_run(tx_run), .tx_ready(tx_ready), .rx_mute(det_mute), .rx_since_start(rx_since_start), .rx_locked(rx_locked), .rx_frame_start(rx_frame_start),
            .rx_fw_start(fw_start), .rx_trk(rx_trk), .rx_peer(rx_peer), .rx_tr_v(tr_v), .rx_tr_err(tr_err),
            .rx_enable(modem_on), .mod(mcs_mod), .e_blocks(mcs_e), .max_iter(mcs_rx[20:16]), .rx_mod(mcs_rx[1:0]), .rx_e_blocks(mcs_rx[13:8]),
            .tx_rep(mcs[25:24] == 2'd3 ? 2'd2 : mcs[25:24]), .rx_rep(mcs_rx[25:24] == 2'd3 ? 2'd2 : mcs_rx[25:24]), .tx_mask({104{1'b1}}), .rx_mask({104{1'b1}}),
            .tx_band(tx_band), .rx_band(rx_band), .tx_rs(bcfg[8]), .rx_rs(rx_rs),
            .sigma2(wr_regs[12*32 +: 32]), .w_scale(wr_regs[13*32 +: 16]), .sync_cfg(sync_cfg_rx), .sync_ctl(sync_ctl_rx), .sync_stat(sync_stat),
            .eng_rst(prst), .bnn_ctrl(wr_regs[40*32 +: 32]), .bnn_we(eng_we), .bnn_re(eng_re), .bnn_addr(eng_waddr), .bnn_wdata(eng_wdata),
            .bnn_rdata(bnn_rdata), .bnn_rvalid(bnn_rvalid), .bnn_status(bnn_status),
            .byte_valid(byte_valid), .byte_data(byte_data), .byte_ready(byte_ready), .tx_adv(dac_valid_i0),
            .tx_valid(tx_valid), .tx_sym_start(tx_sym_start), .tx_re(tx_re), .tx_im(tx_im), .tx_underrun(tx_underrun),
            .in_valid(rxg_v), .in_re(rxg_re), .in_im(rxg_im),
            .word_rd(word_rd), .word_data(word_data), .word_empty(word_empty),
            .blocks_sent(blocks_sent), .idle_blocks(idle_blocks), .symbols_built(symbols_built),
            .blocks_ok(blocks_ok), .blocks_bad(blocks_bad), .blocks_idle(blocks_idle), .frames_synced(frames_synced), .rx_overruns(rx_overruns),
            .cfo_inc(cfo_inc), .cpe_angle(cpe_angle), .rx_noise(rx_noise), .rx_sig(rx_sig), .fifo_overflow(), .fft_busy(fft_busy), .dbg_tx(dbg_tx), .dbg_rx(dbg_rx), .dbg_fft(dbg_fft));
    end else begin : g_nomodem
        assign dbg_tx = 0; assign dbg_rx = 0; assign dbg_fft = 0; assign rx_since_start = 0; assign rx_locked = 1'b0; assign rx_frame_start = 1'b0; assign tx_ready = 1'b0;
        assign tr_v = 1'b0; assign tr_err = 12'sd0;
        assign tx_valid = 1'b0; assign tx_sym_start = 1'b0; assign tx_re = 16'sd0; assign tx_im = 16'sd0; assign tx_underrun = 1'b0;
        assign blocks_sent = 0; assign idle_blocks = 0; assign symbols_built = 0; assign blocks_ok = 0; assign blocks_bad = 0;
        assign blocks_idle = 0; assign frames_synced = 0; assign cfo_inc = 0; assign cpe_angle = 0; assign rx_noise = 0; assign rx_sig = 0; assign byte_ready = 1'b1;
        assign word_empty = 1'b1; assign word_data = 32'd0; assign rx_overruns = 0; assign fft_busy = 1'b0;
        assign bnn_rdata = 32'd0; assign bnn_rvalid = 1'b0; assign bnn_status = 32'd0;
    end endgenerate
    // TX payload: one 32-bit DMA word = 4 bytes, fed to the framer byte by byte (same-cycle valid/ready). One word is prefetched
    // (tx_nxt) while the current one is consumed, so the framer can take a byte every clock (before 2026-10-28 a word was fetched only
    // after the previous one was used up: 4 bytes per 7 clocks, ~140 of the ~410 sample clocks a code block took on the board).
    assign byte_valid = tx_word_v;
    assign byte_data  = tx_word[tx_bcnt*8 +: 8];
    reg [15:0] dbg_bytes, dbg_words;
    reg [31:0] tx_nxt; reg tx_nxt_v;
    wire tx_last_byte = byte_valid && byte_ready && (tx_bcnt == 2'd3);
    wire [31:0] tx_fifo_word = {upack_fifo_rd_data_1, upack_fifo_rd_data_0};
    // util_upack2 returns data and underflow together. An empty DMA read is
    // not a zero payload word: leave the byte stream stalled until real data.
    wire tx_fifo_valid = upack_fifo_rd_en_q && !upack_fifo_rd_underflow;
    always @(posedge clk) begin
        if (rst || !modem_on) begin tx_bcnt <= 2'd0; tx_word_v <= 1'b0; tx_nxt_v <= 1'b0; dbg_bytes <= 0; dbg_words <= 0; end
        else begin
            if (byte_valid && byte_ready) begin
                if (tx_bcnt == 2'd3) tx_word_v <= 1'b0;
                tx_bcnt <= tx_bcnt + 1'b1;
                dbg_bytes <= dbg_bytes + 1'b1;
            end
            if (tx_fifo_valid) dbg_words <= dbg_words + 1'b1;
            // at most one read is in flight and it is issued only while tx_nxt is empty, so an arriving word always has a place
            if (!tx_word_v || tx_last_byte) begin
                if (tx_nxt_v) begin
                    tx_word <= tx_nxt; tx_word_v <= 1'b1; tx_bcnt <= 2'd0;
                    tx_nxt_v <= tx_fifo_valid; if (tx_fifo_valid) tx_nxt <= tx_fifo_word;
                end else if (tx_fifo_valid) begin tx_word <= tx_fifo_word; tx_word_v <= 1'b1; tx_bcnt <= 2'd0; end
            end else if (tx_fifo_valid) begin tx_nxt <= tx_fifo_word; tx_nxt_v <= 1'b1; end
        end
    end
    reg [15:0] av_pat; always @(posedge clk) av_pat <= {av_pat[14:0], adc_valid_i0};   // debug: last 16 clk of adc_valid
    reg tx_seen;                                 // the modem has produced its first DAC sample since enable
    always @(posedge clk) if (rst || !modem_on) tx_seen <= 1'b0; else if (tx_valid) tx_seen <= 1'b1;
    reg upack_fifo_rd_en_q;                      // data arrives the cycle after the read enable
    always @(posedge clk) upack_fifo_rd_en_q <= upack_fifo_rd_en && modem_on;

    // ------------------------------------------------------------------ RX path
    always @(posedge clk) begin
        cpack_enable_0 <= adc_enable_i0; cpack_enable_1 <= adc_enable_q0;
        cpack_enable_2 <= adc_enable_i1; cpack_enable_3 <= adc_enable_q1;
        cpack_fifo_wr_data_2 <= adc_data_i1; cpack_fifo_wr_data_3 <= adc_data_q1;
        word_rd <= 1'b0;
        case (mode)
            2'd3: begin
                cpack_fifo_wr_en <= adc_valid_i0;
                cpack_fifo_wr_data_0 <= rx_samples[15:0]; cpack_fifo_wr_data_1 <= rx_samples[31:16];
            end
            2'd1: begin
                // decoded bytes: pop one word per sample slot when available
                word_rd <= adc_valid_i0 && !word_empty && !word_rd;
                cpack_fifo_wr_en <= word_rd_q;
                cpack_fifo_wr_data_0 <= word_data[15:0]; cpack_fifo_wr_data_1 <= word_data[31:16];
            end
            default: begin
                cpack_fifo_wr_en <= adc_valid_i0;
                cpack_fifo_wr_data_0 <= adc_data_i0; cpack_fifo_wr_data_1 <= adc_data_q0;
            end
        endcase
    end
    reg word_rd_q; always @(posedge clk) word_rd_q <= word_rd;
    reg [31:0] last_rx_word; always @(posedge clk) if (word_rd_q) last_rx_word <= word_data;
    assign adc_dovf = cpack_fifo_wr_overflow;

    // ------------------------------------------------------------------ TX path
    always @(posedge clk) begin
        upack_enable_0 <= dac_enable_i0; upack_enable_1 <= dac_enable_q0;
        upack_enable_2 <= dac_enable_i1; upack_enable_3 <= dac_enable_q1;
        dac_data_i1 <= upack_fifo_rd_data_2; dac_data_q1 <= upack_fifo_rd_data_3;
        case (mode)
            2'd3: begin upack_fifo_rd_en <= dac_valid_i0 | dac_valid_i1; dac_data_i0 <= tone_re; dac_data_q0 <= tone_im; end
            2'd1, 2'd2: begin
                // pull a payload word while the prefetch slot is free (one read in flight at a time)
                upack_fifo_rd_en <= !tx_nxt_v && !upack_fifo_rd_en && !upack_fifo_rd_en_q;
                // zero until the modem's first sample: a held constant is a perfect Schmidl-Cox match and
                // makes the receiver false-sync on it
                if (tx_valid) begin dac_data_i0 <= txg_on ? txg_re : tx_re; dac_data_q0 <= txg_on ? txg_im : tx_im; end
                else if (!tx_seen || (tdd_on && trq == 4'd0)) begin dac_data_i0 <= 16'd0; dac_data_q0 <= 16'd0; end   // TDD: zeros between frames
            end
            default: begin upack_fifo_rd_en <= dac_valid_i0 | dac_valid_i1; dac_data_i0 <= upack_fifo_rd_data_0; dac_data_q0 <= upack_fifo_rd_data_1; end
        endcase
    end
    assign dac_dunf = upack_fifo_rd_underflow;

    // ------------------------------------------------------------------ read-back
    always @(*) begin
        rd_regs = wr_regs;
        rd_regs[0*32 +: 32] = 32'h4B42_4E4E;
        rd_regs[1*32 +: 32] = VERSION | (MODEM_FULL ? 32'h0000_0100 : 32'h0);
        rd_regs[5*32 +: 32] = adc_valid_cnt;
        rd_regs[6*32 +: 32] = dac_valid_cnt;
        rd_regs[8*32 +: 32] = {30'd0, dunf_seen, dovf_seen};
        rd_regs[9*32 +: 32] = rx_samples;
        rd_regs[10*32 +: 32] = tx_samples;
        rd_regs[14*32 +: 32] = blocks_sent;
        rd_regs[15*32 +: 32] = idle_blocks;
        rd_regs[16*32 +: 32] = blocks_ok;
        rd_regs[17*32 +: 32] = blocks_bad;
        rd_regs[18*32 +: 32] = blocks_idle;
        rd_regs[19*32 +: 32] = frames_synced;
        rd_regs[20*32 +: 32] = cfo_inc;
        rd_regs[21*32 +: 32] = {{16{cpe_angle[15]}}, cpe_angle};
        rd_regs[22*32 +: 32] = symbols_built;
        rd_regs[23*32 +: 32] = rx_overruns;
        rd_regs[24*32 +: 32] = tx_underruns;
        rd_regs[25*32 +: 32] = DEBUG ? dbg_tx : 32'd0;
        rd_regs[26*32 +: 32] = DEBUG ? dbg_rx : 32'd0;
        rd_regs[27*32 +: 32] = DEBUG ? dbg_fft : 32'd0;
        rd_regs[28*32 +: 32] = DEBUG ? {dbg_bytes, dbg_words} : 32'd0;
        rd_regs[29*32 +: 32] = {6'd0, rx_level};                        // RX_LEVEL: sum |I|+|Q| over the last received frame
        rd_regs[30*32 +: 32] = DEBUG ? last_rx_word : 32'd0;            // last decoded word written to the RX DMA (cpack)
        rd_regs[31*32 +: 32] = DEBUG ? {av_pat, byte_ready, byte_valid, tx_word_v, upack_fifo_rd_en, 12'd0} : 32'd0;
        rd_regs[32*32 +: 32] = 32'd0;                                   // SLOT_RX: write-only table port
        rd_regs[33*32 +: 32] = 32'd0;                                   // AGC_CFG: write-only
        rd_regs[34*32 +: 32] = agc_stat;                                // AGC_STAT (sample domain, snapshot)
        rd_regs[35*32 +: 5*32] = {5*32{1'b0}};                         // 35..39 unused
        rd_regs[41*32 +: 32] = {16'd0, eng_addr};                       // BNN_ADDR: current (auto-incremented) address
        rd_regs[42*32 +: 32] = eng_rdata;                               // BNN_DATA: result of the last read request
        rd_regs[44*32 +: 32] = bnn_status;
        rd_regs[47*32 +: 32] = rx_noise;                                // RX_NOISE (pclk = s_axi_aclk, like RX_CPE: no synchroniser)
        rd_regs[48*32 +: 32] = rx_sig;                                  // RX_SIG
        rd_regs[50*32 +: 32] = sync_stat;                               // SYNC_STAT (sample domain, read directly like RX_FRAMES)
        rd_regs[52*32 +: 32] = tdd_stat;                                // TDD_STAT (sample domain)
        rd_regs[56*32 +: 32] = ul_off;                                  // TDD_ULOFF (sample domain)
    end
endmodule
