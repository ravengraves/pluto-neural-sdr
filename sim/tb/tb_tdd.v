`timescale 1ns/1ps
// TDD system test (docs/TDD.md): one nr (instance 0) and two ues (1, 2) of kbnn_modem_top (MODEM_FULL=1) on ONE carrier, Pluto-like
// clocks / cadence as in tb_modem_top. The air: every instance's ADC receives the sum of the other instances' DACs, each path with its
// own delay (reciprocal), attenuation and CFO (per-transmitter oscillator offset minus the receiver's), plus its own DAC through a
// strong self-coupling path, plus a little noise. A DAC reaches the air only while its TX path is on (TXNRX high) -- the AD9363
// FDD-independent pin control.
// Register setup through each instance's AXI-Lite as host/pluto_link_test.py writes it (MCS / RX_MCS per direction, sync, SIGMA2,
// BAND_CFG with the pilot pattern, TDD_TXMASK / RXMASK, TDD_TIME, TDD_CFG last, MODE 1: ues first).
// Checks
//   (1) every ue frame starts at its slot start on the nr's grid + 2 x path delay (TA 0) within ALIGN_TOL samples, the nr's slot 0
//       carries 28 symbols, every other burst 14 (+-8 samples); nothing transmitted outside the instance's TX window;
//   (2) no receiver sees two transmitters at once; the ues are referenced (TDD_STAT) after the first superframes;
//   (3) the nr decodes both ues, every ue decodes the nr and not the other ue (RX mask = slot 0; tdd_check.py attributes the byte
//       streams), RX_OK increasing, no TX underrun.
// AGC = 1 (docs/TDD.md section 3.6): every receiver has an AD9363 gain stage driven by its CTRL_IN pins (index +-AGC_PSTEP per rising
// CTRL_IN0 / CTRL_IN1 edge, clamped to 0..76, gain 10^((index - 50) / 20) applied AGC_DLY samples later) in front of a 12-bit ADC
// (clipped) and the board's digital shift 4; noise is input-referred. The ue1 -> nr path drops by 30 dB at T_DN_US and comes back at
// T_UP_US. Checks: (4) the nr keeps decoding in every phase from SETTLE_US after a step on, (5) no ue loses its reference.
`ifndef TDD_PFX
`define TDD_PFX "sim/build/tdd"
`endif
module tb_tdd;
    parameter integer LDPC_P = 16;
    parameter integer FRAME_PROFILE = 0, PROFILE_REP = 0; // log2(repetitions) advertised by NR
    parameter integer RICH_MODELS = 0; // preload the resident RBD1 programs before MODE 1
    parameter integer LIVE_ROLES = 0; // relinquish/reassign a slot and exchange the NR/UE roles in MODE 1
    parameter integer MULTICAST = 0; // addressed receivers can hear both foreign slots
    parameter integer LIVE_SWITCH = 0; // change the NR profile and UE band permission in MODE 1
    parameter integer ADC_PAUSE_TX = 0;  // AD9363 pin mode stops ADC valid during TX
    parameter integer DMOD = 1, DEBLK = 20;  // downlink MCS (nr TX, ues' RX_MCS)
    parameter integer UMOD = 0, UEBLK = 14;  // uplink MCS (ues' TX, nr's RX_MCS)
    parameter integer NBYTES = 78 * 60;
    parameter integer RUN_US = 40000;
    parameter integer MODE0_US = 400;
    parameter integer DECIM = 4;
    parameter real    CLK_HALF = 16.276;      // 30.72 MHz
    parameter integer PSLOTS = 4, GS = 1;
    parameter [31:0]  M0 = 32'h1, M1 = 32'h6, M2 = 32'h8;    // TX slot masks (nr: slot 0)
    parameter integer EN2 = 1;
    parameter [7:0]   BAND = 8'hFF;
    parameter integer RS = 0;                 // RS density 0 comb4, 1 comb2
    parameter integer TA1 = 0, TA2 = 0;
    parameter integer SYNC_THR = 48, SYNC_MARGIN = FRAME_PROFILE ? 61 : 69;
    parameter [31:0]  SYNC_CTL = 32'h0209200D;   // rs_thr 32 (the detector options are constants; TDD forces [15] on)
    parameter integer D01 = 333, D02 = 211, D12 = 157;       // reciprocal path delays (samples)
    parameter integer S01 = 1, S02 = 2, S12 = 1;             // attenuation (>> shift)
    parameter integer SSELF = 0;                             // own TX -> own RX (>> shift): stronger than every peer
    parameter real    C0 = 0.0, C1 = 0.12, C2 = -0.20;       // oscillator offsets (subcarriers)
    parameter integer NOISE = 6;
    parameter integer NOISE2 = 0, T2_US = 0;  // from T2_US on the noise amplitude is NOISE2 (0 = off): acquire at high SNR, then track at low SNR
    parameter integer TRK_THR = 0;            // SYNC_CTL[31:28] tracking threshold (x 8 / 256, 0 = SYNC_THR)
    parameter integer AGC = 0, AGC_PSTEP = 2, AGC_DLY = 60, AGC_SEED = 40;
    parameter integer T_DN_US = 0, T_UP_US = 0, SETTLE_US = 20000;   // ue1 -> nr path -30 dB from T_DN_US to T_UP_US (0 = no step)
    parameter integer AGC_DBG = 0;            // print every AGC update
    parameter integer AGC_SQ = 0;             // detector squelch exponent (W_SCALE[24:19], 0 = off); AGC: raised with the gain above the seed
    parameter integer ALIGN_TOL = 64;        // the ue's slot reference is its detected frame start, which the sync margin places ~35-45 samples
                                             // inside the CP (TA / the host's --ta-loop can absorb it); one symbol of guard is 1096 samples
    localparam integer SYM = 1096;
    localparam real    TWO_PI = 6.283185307179586;

    reg clk = 0; always #(CLK_HALF) clk = ~clk;
    reg pclk = 0; always #5 pclk = ~pclk;
    reg rst = 1, aresetn = 0;
    reg [3:0] dcnt = 0; always @(posedge clk) dcnt <= (dcnt == DECIM - 1) ? 4'd0 : dcnt + 1'b1;
    wire svalid = (dcnt == 0);
    integer ns = 0; always @(posedge clk) if (svalid) ns = ns + 1;

    reg  [2:0]  awvalid = 0, wvalid = 0, arvalid = 0;
    reg  [15:0] awaddr = 0, araddr = 0; reg [31:0] wdata = 0;
    wire [2:0]  awready, wready, bvalid, arready, rvalid;
    wire [95:0] rdata;
    wire [47:0] dac_i, dac_q;
    wire [2:0]  txon;                          // the instance's TX path is powered (TXNRX)
    wire [2:0]  tddm;                          // the instance runs MODE 1 with a TDD role
    reg  signed [15:0] adc_i [0:2], adc_q [0:2];
    wire [2:0]  up_rd_en, cp_we; wire [95:0] cp_d;
    reg  [15:0] up_d0 [0:2], up_d1 [0:2];
    wire [47:0] adc_if = {adc_i[2], adc_i[1], adc_i[0]}, adc_qf = {adc_q[2], adc_q[1], adc_q[0]};
    wire [47:0] up_d0f = {up_d0[2], up_d0[1], up_d0[0]}, up_d1f = {up_d1[2], up_d1[1], up_d1[0]};
    reg  [7:0]  vbytes [0:2][0:NBYTES-1];
    integer     wi [0:2];

    // air: on-air samples (DAC gated by the ENSM TX state), history of 1024 samples
    reg signed [15:0] hi [0:2][0:1023], hq [0:2][0:1023]; reg [9:0] hw = 0;
    integer k, m; initial for (k = 0; k < 3; k = k + 1) for (m = 0; m < 1024; m = m + 1) begin hi[k][m] = 0; hq[k][m] = 0; end
    real ph [0:2][0:2];
    integer overlap [0:2], off_window = 0;
    function integer clip16(input integer v); clip16 = (v > 32767) ? 32767 : (v < -32768) ? -32768 : v; endfunction
    function integer dly(input integer a, input integer b);
        dly = (a == b) ? 1 : ((a + b == 1) ? D01 : (a + b == 2) ? D02 : D12);
    endfunction
    function integer sh(input integer a, input integer b);
        sh = (a == b) ? SSELF : ((a + b == 1) ? S01 : (a + b == 2) ? S02 : S12);
    endfunction
    function real cfo(input integer g); cfo = (g == 0) ? C0 : (g == 1) ? C1 : C2; endfunction
    // AGC: AD9363 gain index per receiver from its CTRL_IN pins, applied AGC_DLY samples later
    wire [11:0] ctl_all;
    integer chip [0:2]; integer gh [0:2][0:63]; reg [11:0] ctl_q = 0; integer lost = 0;
    initial for (k = 0; k < 3; k = k + 1) begin chip[k] = AGC_SEED; for (m = 0; m < 64; m = m + 1) gh[k][m] = AGC_SEED; end
    always @(posedge clk) if (svalid) begin : chipm
        integer r, d;
        for (r = 0; r < 3; r = r + 1) begin
            if (ctl_all[4*r] && !ctl_q[4*r]) chip[r] = (chip[r] + AGC_PSTEP > 76) ? 76 : chip[r] + AGC_PSTEP;
            if (ctl_all[4*r+1] && !ctl_q[4*r+1]) chip[r] = (chip[r] < AGC_PSTEP) ? 0 : chip[r] - AGC_PSTEP;
            for (d = 63; d > 0; d = d - 1) gh[r][d] = gh[r][d - 1];
            gh[r][0] = chip[r];
        end
        ctl_q <= ctl_all;
    end
    function integer clip12(input integer v); clip12 = (v > 2047) ? 2047 : (v < -2048) ? -2048 : v; endfunction
    wire        step_dn = (T_DN_US != 0) && (ns > T_DN_US * 768 / 100) && (T_UP_US == 0 || ns <= T_UP_US * 768 / 100);
    integer nz = NOISE; always @(posedge clk) nz <= (NOISE2 != 0 && ns > T2_US * 768 / 100) ? NOISE2 : NOISE;   // 7.68 samples per us (clocked: with NOISE2 = 0 an @* block has no sensitivity and never runs)
    always @(posedge clk) if (svalid) begin : air
        integer g, r, act;
        real xr, xq, c, s, yr, yq, ga;
        reg signed [15:0] ui, uq;
        for (g = 0; g < 3; g = g + 1) begin
            hi[g][hw] <= txon[g] ? $signed(dac_i[16*g +: 16]) : 16'sd0; hq[g][hw] <= txon[g] ? $signed(dac_q[16*g +: 16]) : 16'sd0;
            if (!txon[g] && (dac_i[16*g +: 16] != 0 || dac_q[16*g +: 16] != 0) && tddm[g]) off_window = off_window + 1;
        end
        for (r = 0; r < 3; r = r + 1) begin
            yr = 0.0; yq = 0.0; act = 0;
            for (g = 0; g < 3; g = g + 1) if (g != 1 || 1) begin
                ui = hi[g][(hw - dly(g, r)) & 10'h3ff]; uq = hq[g][(hw - dly(g, r)) & 10'h3ff];
                if (g != r && (ui != 0 || uq != 0)) act = act + 1;
                xr = ui >>> sh(g, r); xq = uq >>> sh(g, r);
                if (AGC && step_dn && g == 1 && r == 0) begin xr = xr * 0.0316; xq = xq * 0.0316; end
                c = $cos(ph[g][r]); s = $sin(ph[g][r]);
                yr = yr + xr * c - xq * s; yq = yq + xr * s + xq * c;
                ph[g][r] = ph[g][r] + TWO_PI * (cfo(g) - cfo(r)) / 1024.0;
                if (ph[g][r] > TWO_PI) ph[g][r] = ph[g][r] - TWO_PI; if (ph[g][r] < -TWO_PI) ph[g][r] = ph[g][r] + TWO_PI;
            end
            if (act > 1) overlap[r] = overlap[r] + 1;
            if (AGC) begin
                ga = $pow(10.0, (gh[r][AGC_DLY] - 50) / 20.0);
                adc_i[r] <= clip12($rtoi((yr + ($random % (nz + 1))) * ga));
                adc_q[r] <= clip12($rtoi((yq + ($random % (nz + 1))) * ga));
            end else begin
                adc_i[r] <= clip16($rtoi(yr + (yr >= 0 ? 0.5 : -0.5)) + ($random % (nz + 1)));
                adc_q[r] <= clip16($rtoi(yq + (yq >= 0 ? 0.5 : -0.5)) + ($random % (nz + 1)));
            end
        end
        hw <= hw + 1'b1;
    end

    // bursts on air (start = first non-zero on-air sample after >= 300 zeros), slot alignment on the nr's grid
    integer bstart [0:2], nburst [0:2], blen_bad [0:2], last_nz [0:2], nr_sf0 = -1, align_bad = 0, align_ok = 0, amin = 1 << 30, amax = -(1 << 30);
    integer air_nr=0, transfer_live=0, gained_bursts=0, expected_burst[0:2];
    wire [14:0] observed_txslot;
    localparam integer L0 = 28 + GS, L = 14 + GS, SF = L0 + (PSLOTS - 1) * L;
    integer fd_rx [0:2];
    localparam [31:0] START_PROFILE = ((PSLOTS-1)<<27) | (GS<<24) | {8'b0,BAND,16'b0}
                                   | (RS<<15) | (PROFILE_REP<<13) | (6<<8) | (DEBLK<<2) | DMOD;
    localparam [31:0] CHANGE_PROFILE = ((PSLOTS-1)<<27) | (GS<<24) | (32'h18<<16)
                                    | (1<<15) | (1<<13) | (8<<8) | (24<<2) | 1;
    integer ue_air_samples = 0, denied_air_start, denied_sample_start, denied_bursts_start;
    reg [7:0] denied_rejections;
    always @(posedge clk) if (LIVE_SWITCH && svalid && txon[1] && (dac_i[31:16]!=0 || dac_q[31:16]!=0))
        ue_air_samples = ue_air_samples+1;
    initial for (k = 0; k < 3; k = k + 1) begin
        bstart[k] = -1000000; nburst[k] = 0; blen_bad[k] = 0; last_nz[k] = -1000000; overlap[k] = 0; wi[k] = MULTICAST ? 1+7*k : 0; up_d0[k] = 0; up_d1[k] = 0;
        adc_i[k] = 0; adc_q[k] = 0; for (m = 0; m < 3; m = m + 1) ph[k][m] = 0.0;
        ph_ok[k] = 0; ph_t0[k] = -1; ph_n[k] = 0;
    end
    always @(posedge clk) if (svalid) begin : bursts
        integer g, len, j, ta;
        for (g = 0; g < 3; g = g + 1) begin
            if (hi[g][(hw - 1) & 10'h3ff] != 0 || hq[g][(hw - 1) & 10'h3ff] != 0) begin
                if (ns - last_nz[g] > 300) begin
                    if (nburst[g] > 0) begin
                        len = last_nz[g] - bstart[g] + 1;
                        if (len < expected_burst[g] - 8 || len > expected_burst[g] + 8) begin
                            blen_bad[g] = blen_bad[g] + 1; $display("  ERROR inst %0d burst %0d: %0d samples", g, nburst[g], len);
                        end
                    end
                    bstart[g] = ns; nburst[g] = nburst[g] + 1;
                    if (g == air_nr && nr_sf0 < 0) nr_sf0 = ns;
                    expected_burst[g] = (g==air_nr && (!LIVE_ROLES || (ns-nr_sf0) % (SF*SYM)==0) ? 28 : 14)*SYM;
                    if (transfer_live && observed_txslot[5*g +: 5]==2) begin
                        if (g!=air_nr) $fatal(1,"retired UE transmitted in slot 2");
                        gained_bursts=gained_bursts+1;
                    end
                    if (g != air_nr && nr_sf0 >= 0) begin
                        // arrival at the nr relative to the nearest slot start of the nr's grid
                        ta = (g == 1) ? TA1 : TA2;
                        j = (ns + dly(g, air_nr) - nr_sf0) % (SF * SYM);
                        if (j >= L0 * SYM) begin j = (j - L0 * SYM) % (L * SYM); if (j > L * SYM / 2) j = j - L * SYM; end
                        else if (j > L0 * SYM / 2) j = j - L0 * SYM;
                        j = j - (2 * dly(g, air_nr) - ta);
                        if (j < amin) amin = j; if (j > amax) amax = j;
                        if (j < -ALIGN_TOL || j > ALIGN_TOL) begin align_bad = align_bad + 1; $display("  ERROR ue%0d burst at t=%0d: %0d samples off its slot (after 2 D - TA)", g, ns, j); end
                        else align_ok = align_ok + 1;
                    end
                end
                last_nz[g] = ns;
            end
        end
    end

    integer rich_count[0:2];
    genvar gi;
    generate for (gi = 0; gi < 3; gi = gi + 1) begin : g_inst
        wire [15:0] di1, dq1, cd2, cd3; wire dunf, dovf; wire [3:0] cen, uen; wire [1:0] bresp, rresp;
        wire [15:0] dout_i, dout_q; wire en_p, txnrx_p; wire [3:0] ctl_p;
        assign ctl_all[4*gi +: 4] = ctl_p;
        assign observed_txslot[5*gi +: 5]=dut.u_tdd.cur_slot;
        assign dac_i[16*gi +: 16] = dout_i; assign dac_q[16*gi +: 16] = dout_q;
        assign txon[gi] = txnrx_p;
        assign tddm[gi] = (dut.mode == 2'd1) && dut.tdd_on;
        wire adc_tick = svalid && (!ADC_PAUSE_TX || en_p);
        kbnn_modem_top #(.MODEM_FULL(1), .LDPC_P(LDPC_P), .NSYM_FRAME(14), .TW_DIR("rtl/fft/twiddles/"),
                         .PROG_FILE("rtl/ldpc/kbnn_ldpc_bg2_z64_prog.hex"), .EDGE_FILE("rtl/ldpc/kbnn_ldpc_bg2_z64_edges.hex"),
                         .TANH_FILE("rtl/xnor/kbnn_tanh_q64.hex")) dut (
            .clk(clk), .rst(rst),
            .adc_valid_i0(adc_tick), .adc_valid_q0(adc_tick), .adc_valid_i1(adc_tick), .adc_valid_q1(adc_tick),
            .adc_enable_i0(1'b1), .adc_enable_q0(1'b1), .adc_enable_i1(1'b0), .adc_enable_q1(1'b0),
            .adc_data_i0(adc_if[16*gi +: 16]), .adc_data_q0(adc_qf[16*gi +: 16]), .adc_data_i1(16'd0), .adc_data_q1(16'd0), .adc_dovf(dovf),
            .cpack_fifo_wr_en(cp_we[gi]), .cpack_enable_0(cen[0]), .cpack_enable_1(cen[1]), .cpack_enable_2(cen[2]), .cpack_enable_3(cen[3]),
            .cpack_fifo_wr_data_0(cp_d[32*gi +: 16]), .cpack_fifo_wr_data_1(cp_d[32*gi + 16 +: 16]), .cpack_fifo_wr_data_2(cd2), .cpack_fifo_wr_data_3(cd3), .cpack_fifo_wr_overflow(1'b0),
            .upack_fifo_rd_en(up_rd_en[gi]), .upack_enable_0(uen[0]), .upack_enable_1(uen[1]), .upack_enable_2(uen[2]), .upack_enable_3(uen[3]),
            .upack_fifo_rd_data_0(up_d0f[16*gi +: 16]), .upack_fifo_rd_data_1(up_d1f[16*gi +: 16]), .upack_fifo_rd_data_2(16'd0), .upack_fifo_rd_data_3(16'd0), .upack_fifo_rd_underflow(1'b0),
            .dac_valid_i0(svalid), .dac_valid_q0(svalid), .dac_valid_i1(svalid), .dac_valid_q1(svalid),
            .dac_enable_i0(1'b1), .dac_enable_q0(1'b1), .dac_enable_i1(1'b0), .dac_enable_q1(1'b0),
            .dac_data_i0(dout_i), .dac_data_q0(dout_q), .dac_data_i1(di1), .dac_data_q1(dq1), .dac_dunf(dunf),
            .ensm_enable(en_p), .ensm_txnrx(txnrx_p), .ctrl_in(ctl_p),
            .s_axi_aclk(pclk), .s_axi_aresetn(aresetn),
            .s_axi_awvalid(awvalid[gi]), .s_axi_awaddr(awaddr), .s_axi_awprot(3'd0), .s_axi_awready(awready[gi]),
            .s_axi_wvalid(wvalid[gi]), .s_axi_wdata(wdata), .s_axi_wstrb(4'hf), .s_axi_wready(wready[gi]),
            .s_axi_bvalid(bvalid[gi]), .s_axi_bresp(bresp), .s_axi_bready(1'b1),
            .s_axi_arvalid(arvalid[gi]), .s_axi_araddr(araddr), .s_axi_arprot(3'd0), .s_axi_arready(arready[gi]),
            .s_axi_rvalid(rvalid[gi]), .s_axi_rdata(rdata[32*gi +: 32]), .s_axi_rresp(rresp), .s_axi_rready(1'b1));
        always @(posedge clk) if (up_rd_en[gi]) begin
            if (dut.mode == 2'd1) begin
                up_d0[gi] <= {vbytes[gi][(4*wi[gi]+1) % NBYTES], vbytes[gi][(4*wi[gi]) % NBYTES]};
                up_d1[gi] <= {vbytes[gi][(4*wi[gi]+3) % NBYTES], vbytes[gi][(4*wi[gi]+2) % NBYTES]};
                wi[gi] <= (wi[gi] + 1) % (NBYTES / 4);
            end else begin up_d0[gi] <= 16'd0; up_d1[gi] <= 16'd0; end
        end
        always @(posedge clk) if (cp_we[gi] && dut.mode == 2'd1) $fwrite(fd_rx[gi], "%h\n", cp_d[32*gi +: 32]);
        initial rich_count[gi]=0;
        always @(posedge pclk) if(RICH_MODELS && aresetn) begin
            if(dut.g_modem.u_core.u_rx.rich_v)rich_count[gi]<=rich_count[gi]+1;
            if(dut.g_modem.u_core.u_rx.rich_overflow)$fatal(1,"rich FIFO overflow radio %0d",gi);
        end
        reg ref_q = 0;
        always @(posedge clk) begin
            ref_q <= dut.u_tdd.run;
            if (gi != 0 && dut.u_tdd.run != ref_q) $display("  t=%0d ue%0d %s", ns, gi, dut.u_tdd.run ? "referenced" : "lost the reference");
            if (gi != 0 && ref_q && !dut.u_tdd.run && dut.mode == 2'd1) lost = lost + 1;
            if (AGC_DBG && dut.u_agc.ev) $display("  agc inst %0d ev t=%0d trk %0d peer %0d", gi, ns, dut.u_agc.ev_trk, dut.u_agc.ev_peer);
            if (AGC_DBG && dut.u_agc.m_done) $display("  agc inst %0d done t=%0d val %0d clip %0d level %0d", gi, ns, dut.u_agc.m_val, dut.u_agc.m_clip, dut.u_agc.rx_level);
            if (AGC_DBG && dut.u_agc.m_d2) $display("  agc inst %0d t=%0d: entry %0d L %0d base %0d -> %0d (trk %0d fast %0d clip %0d) chip %0d", gi, ns,
                                                   dut.u_agc.u_peer, dut.u_agc.lv_q, dut.u_agc.u_base, dut.u_agc.n_idx, dut.u_agc.m_trk, dut.u_agc.fast, dut.u_agc.m_clip, chip[gi]);
        end
    end endgenerate

    function [31:0] cell_crc_byte(input [31:0] old, input [7:0] data);
        integer i; reg [31:0] c;
        begin
            c=old^data;
            for (i=0;i<8;i=i+1) c=(c>>1)^(c[0] ? 32'hedb88320 : 0);
            cell_crc_byte=c;
        end
    endfunction
    task axi_wr(input integer i, input [15:0] a, input [31:0] d); begin
        @(posedge pclk); awaddr <= a; wdata <= d; awvalid[i] <= 1; wvalid[i] <= 1;
        @(posedge pclk); while (awvalid[i] || wvalid[i]) @(posedge pclk);
        while (!bvalid[i]) @(posedge pclk); @(posedge pclk);
    end endtask
    task axi_rd(input integer i, input [15:0] a, output [31:0] d); begin
        @(posedge pclk); araddr <= a; arvalid[i] <= 1;
        @(posedge pclk); while (arvalid[i]) @(posedge pclk);
        while (!rvalid[i]) @(posedge pclk); d = rdata[32*i +: 32]; @(posedge pclk);
    end endtask
    always @(posedge pclk) begin : hs
        integer i;
        for (i = 0; i < 3; i = i + 1) begin
            if (awvalid[i] && awready[i]) awvalid[i] <= 0;
            if (wvalid[i] && wready[i]) wvalid[i] <= 0;
            if (arvalid[i] && arready[i]) arvalid[i] <= 0;
        end
    end

    reg [31:0] v;
    task load_rich(input integer board);
        reg [31:0] words[0:463];
        reg [31:0] status;
        integer model,k,count;
        begin
            for(model=0;model<3;model=model+1)begin
                count=176+128*model;
                $readmemh($sformatf("sim/vectors/rich_mod%0d.hex",model),words,0,count-1);
                axi_wr(board,41*4,16'ha000+(model<<10));
                for(k=0;k<count;k=k+1)axi_wr(board,42*4,words[k]);
                axi_wr(board,41*4,16'hac00);
                axi_wr(board,42*4,model);
            end
            axi_rd(board,44*4,status);
            if(status[15:12]!==4'hf)$fatal(1,"rich model residency radio %0d: %h",board,status);
            axi_wr(board,40*4,4);
        end
    endtask
    task setup(input integer i, input integer role, input [31:0] txm, input [31:0] rxm, input integer ta); begin
        axi_wr(i, 16'h002c, role == 1 ? ((DMOD & 3) | ((DEBLK & 63) << 8) | (6 << 16) | (PROFILE_REP << 24)) : ((UMOD & 3) | ((UEBLK & 63) << 8) | (6 << 16)));   // MCS: own TX
        axi_wr(i, 16'h00d4, FRAME_PROFILE ? (role == 1 ? 0 : 32'h81190c02) : 32'h8000_0000 | (role == 1 ? ((UMOD & 3) | ((UEBLK & 63) << 8)) : ((DMOD & 3) | ((DEBLK & 63) << 8))) | (6 << 16));   // RX_MCS
        axi_wr(i, 16'h00c4, SYNC_CTL | ((TRK_THR & 15) << 28));
        axi_wr(i, 16'h0010, ((SYNC_MARGIN & 255) << 24) | ((SYNC_THR & 255) << 16));
        axi_wr(i, 16'h0030, 32'd671088);                                                                // SIGMA2
        axi_wr(i, 16'h0034, 32'd25600 | (AGC ? (4 << 16) : 0) | ((AGC_SQ & 63) << 19));                 // W_SCALE (AGC: 12-bit ADC, shift 4)
        if (AGC) axi_wr(i, 16'h0084, 1 | (AGC_SEED << 1) | (76 << 8) | (46 << 15) | (70 << 21));       // AGC_CFG (33)
        axi_wr(i, 16'h00d8, BAND | (((FRAME_PROFILE && role == 2 ? ~RS : RS) & 1) << 8));                                                    // BAND_CFG (54)
        axi_wr(i, 16'h00b4, txm);                                                                       // TDD_TXMASK (45)
        axi_wr(i, 16'h00b8, rxm);                                                                       // TDD_RXMASK (46)
        axi_wr(i, 16'h00dc, 32'd40 | (32'd20 << 8) | (32'd8 << 24));                                    // TDD_TIME (55): LEAD 40, TAIL 20, RXTAIL 32
        axi_wr(i, 16'h00cc, role | (FRAME_PROFILE << 19) | (((FRAME_PROFILE && role == 2 ? 1 : PSLOTS - 1) & 31) << 2) | ((FRAME_PROFILE && role == 2 ? 3 : (GS & 7)) << 7) | ((ta & 12'hFFF) << 20));   // TDD_CFG (51)
        axi_rd(i, 16'h00cc, v); if (v[1:0] !== role) begin $display("FAIL tb_tdd: TDD_CFG read-back %h", v); $finish; end
    end endtask

    task peer_readback(input integer board, input [31:0] wanted); reg [31:0] profile, status; begin
        axi_rd(board, 16'h008c, profile); axi_rd(board, 16'h0090, status);
        if (profile !== wanted || status[0] !== 1'b1 || status[7] !== (board == air_nr))
            $fatal(1,"peer profile inst %0d got %h, status %h, wanted %h",board,profile,status,wanted);
    end endtask

    task live_masks(input integer board,input [31:0] txbits,input [31:0] rxbits);
        reg [31:0] state; integer attempts;
        begin
            axi_wr(board,45*4,txbits); axi_wr(board,46*4,rxbits); axi_wr(board,57*4,1);
            axi_rd(board,57*4,state); attempts=0;
            while (state[0] && attempts<90) begin
                #(250000.0); axi_rd(board,57*4,state); attempts=attempts+1;
            end
            if(state[3:0]!=0) $fatal(1,"slot submit inst %0d status %h",board,state);
            axi_rd(board,58*4,state); if(state!==txbits) $fatal(1,"TX mask inst %0d %h",board,state);
            axi_rd(board,59*4,state); if(state!==rxbits) $fatal(1,"RX mask inst %0d %h",board,state);
        end
    endtask
    task live_standby(input integer board);
        reg [31:0] state; integer tries;
        begin
            axi_wr(board,51*4,(1<<19)|3);
            axi_rd(board,57*4,state); tries=0;
            while (!state[5] && tries<20) begin axi_rd(board,57*4,state); tries=tries+1; end
            if(!state[5]) $fatal(1,"standby inst %0d status %h",board,state);
        end
    endtask
    reg [31:0] r_ok [0:2], r_bad [0:2], r_fr [0:2], r_sent [0:2], r_ok_mid [0:2], r_sent_mid [0:2], r_unf [0:2], r_st [0:2], r_off, r_ag [0:2];
    integer ph_ok [0:2], ph_t0 [0:2], ph_ok0 [0:2], ph_n [0:2], phs;
    integer t_us, i, fail = 0, mid_set = 0;
    initial begin
        begin : gen_payload
            integer g, b; reg [31:0] lfsr;
            for (g = 0; g < 3; g = g + 1) begin
                lfsr = 32'h2545F491 ^ (32'h9E3779B9 * (g + 1));
                for (b = 0; b < NBYTES; b = b + 1) begin lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]}; vbytes[g][b] = lfsr[7:0]; end
                if (MULTICAST) begin : cells
                    integer j;
                    reg [31:0] crc;
                    for (b=0;b<NBYTES;b=b+78) begin
                        vbytes[g][b]="K"; vbytes[g][b+1]="U"; vbytes[g][b+2]="D"; vbytes[g][b+3]="2";
                        for (j=0;j<4;j=j+1) vbytes[g][b+4+j]=(b/78)>>(8*j);
                        vbytes[g][b+8]=56; vbytes[g][b+9]=0; vbytes[g][b+10]=0; vbytes[g][b+11]=0;
                        crc=32'hffffffff;
                        for(j=16;j<72;j=j+1) crc=cell_crc_byte(crc,vbytes[g][b+j]);
                        for(j=0;j<4;j=j+1) vbytes[g][b+12+j]=(~crc)>>(8*j);
                        vbytes[g][b+72]=16+g; vbytes[g][b+73]=g;
                        crc=32'hffffffff;
                        for(j=0;j<74;j=j+1) crc=cell_crc_byte(crc,vbytes[g][b+j]);
                        for(j=0;j<4;j=j+1) vbytes[g][b+74+j]=(~crc)>>(8*j);
                    end
                end
            end
        end
        begin : dump_payload
            integer g, b, fd;
            for (g = 0; g < 3; g = g + 1) begin
                fd = (g == 0) ? $fopen({`TDD_PFX, "_tx0.hex"}, "w") : (g == 1) ? $fopen({`TDD_PFX, "_tx1.hex"}, "w") : $fopen({`TDD_PFX, "_tx2.hex"}, "w");
                for (b = 0; b < NBYTES; b = b + 1) $fwrite(fd, "%h\n", vbytes[g][b]);
                $fclose(fd);
            end
        end
        fd_rx[0] = $fopen({`TDD_PFX, "_rx0.txt"}, "w"); fd_rx[1] = $fopen({`TDD_PFX, "_rx1.txt"}, "w"); fd_rx[2] = $fopen({`TDD_PFX, "_rx2.txt"}, "w");
        $display("tb_tdd: P %0d GS %0d (superframe %0d symbols), masks %h / %h / %h (ue2 %0d), band %02x rs %0d, DL MOD %0d EBLK %0d, UL MOD %0d EBLK %0d, tracking thr %0d, noise %0d -> %0d at %0d us",
                 PSLOTS, GS, SF, M0, M1, M2, EN2, BAND, RS, DMOD, DEBLK, UMOD, UEBLK, TRK_THR, NOISE, NOISE2, T2_US);
        repeat (20) @(posedge clk); rst = 0; @(posedge pclk); aresetn = 1;
        #(MODE0_US * 1000.0);
        setup(0, 1, M0, 0, 0); setup(1, 2, M1, MULTICAST ? M0|M2 : 32'h1, TA1);
        if (EN2) setup(2, 2, M2, MULTICAST ? M0|M1 : 32'h1, TA2);
        if (MULTICAST) for (i=0; i<3; i=i+1) begin
            axi_wr(i, 60*4, 256+16+i);
            axi_rd(i, 60*4, v);
            if (v !== (32'h4d430000 | (16+i))) $fatal(1,"local node address %h",v);
        end
        if (LIVE_SWITCH || LIVE_ROLES) begin
            axi_wr(0, 16'h0094, START_PROFILE);
            repeat (32) @(posedge clk);
            axi_rd(0, 16'h0098, v);
            if (v !== START_PROFILE) $fatal(1,"initial atomic NR profile %h, expected %h",v,START_PROFILE);
        end
        if(RICH_MODELS)begin
            load_rich(0);load_rich(1);if(EN2)load_rich(2);
        end
        axi_wr(1, 16'h0008, 32'd1);
        if (EN2) axi_wr(2, 16'h0008, 32'd1);
        axi_wr(0, 16'h0008, 32'd1);
        for (t_us = 0; t_us < RUN_US; t_us = t_us + 2000) begin
            #(2000 * 1000.0);
            for (i = 0; i < 3; i = i + 1) begin
                axi_rd(i, 16'h0040, r_ok[i]); axi_rd(i, 16'h0044, r_bad[i]); axi_rd(i, 16'h004c, r_fr[i]); axi_rd(i, 16'h0038, r_sent[i]);
                axi_rd(i, 16'h0060, r_unf[i]); axi_rd(i, 16'h00d0, r_st[i]);
            end
            axi_rd(0, 16'h00e0, r_off);
            if (LIVE_ROLES) case (t_us+2000)
                40000: begin
                    peer_readback(0,START_PROFILE); peer_readback(1,START_PROFILE);
                    $fdisplay(fd_rx[0],"# changing"); $fdisplay(fd_rx[1],"# changing");
                    live_masks(1,2,5); // UE relinquishes TX slot 2
                    live_masks(0,5,2); // NR can now acquire TX slot 2
                    transfer_live=1;
                end
                80000: begin
                    if(gained_bursts<2) $fatal(1,"NR emitted only %0d bursts in acquired slot",gained_bursts);
                    transfer_live=0;
                    wait(!txon[0] && !txon[1]); // complete the last test burst
                    live_standby(0); live_standby(1);
                    live_masks(0,6,1); live_masks(1,1,6);
                    // Former UE now becomes the only NR. All other RF and MODE registers stay live.
                    axi_wr(1,37*4,START_PROFILE); #(1000.0); axi_rd(1,38*4,v);
                    if(v!==START_PROFILE) $fatal(1,"standby NR profile %h",v);
                    nr_sf0=-1; air_nr=1;
                    axi_wr(0,51*4,(1<<19)|2); axi_wr(1,51*4,(1<<19)|1);
                    $display("live: slot 2 transferred for %0d NR bursts, roles exchanged in MODE 1",gained_bursts);
                end
                134000: begin
                    peer_readback(0,START_PROFILE); peer_readback(1,START_PROFILE);
                    $fdisplay(fd_rx[0],"# restored"); $fdisplay(fd_rx[1],"# restored");
                end
                default: ;
            endcase
            if (LIVE_SWITCH) case (t_us+2000)
                40000: begin
                    peer_readback(0,START_PROFILE); peer_readback(1,START_PROFILE);
                    if (r_ok[0]==0 || r_ok[1]==0) $fatal(1,"no initial bidirectional payload");
                    $fdisplay(fd_rx[0],"# changing"); $fdisplay(fd_rx[1],"# changing");
                    axi_wr(0,16'h0094,CHANGE_PROFILE);
                    $display("live: NR changed %08x -> %08x at 40 ms, both in MODE 1",START_PROFILE,CHANGE_PROFILE);
                end
                70000: begin
                    axi_rd(0,16'h0098,v); if (v !== CHANGE_PROFILE) $fatal(1,"NR failed commit %h",v);
                    axi_rd(0,16'h009c,v); if (v[4:0] !== 5'h10) $fatal(1,"NR submit status %h",v);
                    axi_rd(1,16'h0090,v);
                    if (v[0] !== 1'b0 || v[23:16]==0) $fatal(1,"UE has not rejected the incompatible NR: %h",v);
                    denied_rejections=v[23:16]; denied_air_start=ue_air_samples; denied_sample_start=ns; denied_bursts_start=nburst[1];
                end
                96000: begin
                    axi_rd(1,16'h0090,v);
                    if (v[0] !== 1'b0 || v[23:16]==denied_rejections || ue_air_samples!=denied_air_start || nburst[1]!=denied_bursts_start)
                        $fatal(1,"denied UE status %h, air samples +%0d and bursts +%0d",v,ue_air_samples-denied_air_start,nburst[1]-denied_bursts_start);
                    $display("live: UE emitted zero samples/bursts in %0d RF sample clocks; rejected count %0d -> %0d",
                             ns-denied_sample_start,denied_rejections,v[23:16]);
                    axi_wr(1,16'h00d8,32'h18); // only the local payload band changes
                end
                126000: begin
                    peer_readback(0,CHANGE_PROFILE); peer_readback(1,CHANGE_PROFILE);
                    axi_rd(1,16'h0098,v); if(v !== CHANGE_PROFILE) $fatal(1,"UE active profile %h",v);
                    $fdisplay(fd_rx[0],"# restored"); $fdisplay(fd_rx[1],"# restored");
                end
                default: ;
            endcase
            if (AGC) begin
                for (i = 0; i < 3; i = i + 1) axi_rd(i, 16'h0088, r_ag[i]);
                $display("t=%0d us: AGC chip index nr %0d (copy %0d) ue1 %0d (%0d) ue2 %0d (%0d); nr last update slot %0d index %0d fast %0d, pulses %0d",
                         t_us + 2000, chip[0], r_ag[0][6:0], chip[1], r_ag[1][6:0], chip[2], r_ag[2][6:0], r_ag[0][12:8], r_ag[0][19:13], r_ag[0][7], r_ag[0][31:20]);
                // decoding per phase (0 before the step, 1 stepped down, 2 back), counted from SETTLE_US after each phase start
                phs = (T_DN_US == 0 || t_us + 2000 <= T_DN_US) ? 0 : (T_UP_US == 0 || t_us + 2000 <= T_UP_US) ? 1 : 2;
                if (ph_t0[phs] < 0) ph_t0[phs] = (phs == 0 ? 0 : phs == 1 ? T_DN_US : T_UP_US) + SETTLE_US;
                if (t_us + 2000 > ph_t0[phs]) begin
                    if (ph_n[phs] == 0) ph_ok0[phs] = r_ok[0]; else ph_ok[phs] = r_ok[0] - ph_ok0[phs];
                    ph_n[phs] = ph_n[phs] + 1;
                end
            end
            if (!mid_set && t_us + 2000 >= RUN_US / 2) begin mid_set = 1; for (i = 0; i < 3; i = i + 1) begin r_ok_mid[i] = r_ok[i]; r_sent_mid[i] = r_sent[i]; end end
            $display("t=%0d us: inst0 sent %0d unf %0d ok %0d bad %0d syncs %0d stat %08x ul_off %08x | inst1 sent %0d ok %0d bad %0d syncs %0d stat %08x | inst2 sent %0d ok %0d bad %0d syncs %0d stat %08x",
                     t_us + 2000, r_sent[0], r_unf[0], r_ok[0], r_bad[0], r_fr[0], r_st[0], r_off, r_sent[1], r_ok[1], r_bad[1], r_fr[1], r_st[1],
                     r_sent[2], r_ok[2], r_bad[2], r_fr[2], r_st[2]);
        end
        $fclose(fd_rx[0]); $fclose(fd_rx[1]); $fclose(fd_rx[2]);
        $display("summary: bursts inst0 %0d inst1 %0d inst2 %0d; length errors %0d / %0d / %0d; ue alignment %0d ok %0d bad, offset %0d..%0d; overlap samples %0d / %0d / %0d; on-air samples outside the TX window %0d",
                 nburst[0], nburst[1], nburst[2], blen_bad[0], blen_bad[1], blen_bad[2], align_ok, align_bad, amin, amax, overlap[0], overlap[1], overlap[2], off_window);
        for (i = 0; i < 3; i = i + 1)
            $display("summary: inst %0d: tx blocks %0d underruns %0d, rx ok %0d (%0d at mid-run) bad %0d, re-syncs %0d, TDD_STAT %08x", i, r_sent[i], r_unf[i], r_ok[i], r_ok_mid[i], r_bad[i], r_fr[i], r_st[i]);
        if (overlap[0] + overlap[1] + overlap[2] != 0) begin $display("FAIL tb_tdd: transmitters overlap at a receiver"); fail = 1; end
        if (off_window != 0) begin $display("FAIL tb_tdd: DAC samples outside the TX window"); fail = 1; end
        if (align_bad != 0 || align_ok < 2) begin $display("FAIL tb_tdd: ue slot alignment"); fail = 1; end
        for (i = 0; i < 3; i = i + 1) if (i < 2 || EN2) begin
            if (AGC && i != 0 && (r_sent_mid[i] <= 5 || r_sent[i] <= r_sent_mid[i])) begin $display("FAIL tb_tdd: ue%0d uplink made no progress in one half (%0d -> %0d blocks)", i, r_sent_mid[i], r_sent[i]); fail = 1; end
            if (nburst[i] < 2) begin $display("FAIL tb_tdd: inst %0d fewer than two on-air bursts", i); fail = 1; end
            if (blen_bad[i] != 0) begin $display("FAIL tb_tdd: inst %0d burst length", i); fail = 1; end
            if (r_unf[i] != 0) begin $display("FAIL tb_tdd: inst %0d TX underruns", i); fail = 1; end
            if (!r_st[i][31]) begin $display("FAIL tb_tdd: inst %0d not referenced / running", i); fail = 1; end
            if (r_ok[i] == 0 || (!LIVE_SWITCH && !LIVE_ROLES && r_ok[i] <= r_ok_mid[i])) begin $display("FAIL tb_tdd: inst %0d not decoding (RX_OK %0d, mid %0d)", i, r_ok[i], r_ok_mid[i]); fail = 1; end
        end
        if (AGC) begin
            for (i = 0; i < 3; i = i + 1) if (ph_n[i] > 1 || (i > 0 && T_DN_US != 0)) begin
                $display("summary: AGC phase %0d (%s): nr RX_OK +%0d over %0d reads", i, i == 0 ? "start" : i == 1 ? "ue1 -30 dB" : "ue1 back", ph_ok[i], ph_n[i]);
                if (ph_ok[i] == 0) begin $display("FAIL tb_tdd: AGC phase %0d: the nr stopped decoding", i); fail = 1; end
            end
            if (r_bad[0] != 0 && EN2) begin $display("FAIL tb_tdd: near/far uplink CRC errors %0d", r_bad[0]); fail = 1; end
            if (lost != 0) begin $display("FAIL tb_tdd: a ue lost its reference %0d times", lost); fail = 1; end
            $display("summary: AGC nr bad blocks %0d of %0d", r_bad[0], r_ok[0] + r_bad[0]);
        end
        if (FRAME_PROFILE) begin
            axi_rd(1, 16'h008c, v);
            if (v !== (LIVE_SWITCH ? CHANGE_PROFILE : START_PROFILE)) begin
                $display("FAIL tb_tdd: learned UE profile %h",v); fail=1;
            end
            axi_rd(1, 16'h0090, v);
            if (v[0] !== 1'b1 || (!MULTICAST && v[7] !== (air_nr==1))) begin
                $display("FAIL tb_tdd: UE bootstrap status %h",v); fail=1;
            end
        end
        if(RICH_MODELS)for(i=0;i<3;i=i+1)if(i<2||EN2)begin
            $display("rich runtime radio %0d emitted %0d tones",i,rich_count[i]);
            if(rich_count[i]==0)$fatal(1,"rich runtime never selected");
        end
        if (!fail) $display("PASS tb_tdd");
        $finish;
    end
endmodule
