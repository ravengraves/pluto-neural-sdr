`timescale 1ns/1ps
// Feeds channel-distorted samples (sim/build/link_rx.hex) into kbnn_rx_top and dumps decoded bytes.
module tb_rx_link;
    parameter integer LOGN = 10;
    parameter integer CP = 72;
    parameter integer NSYM_FRAME = 14;
    parameter integer MOD = 1;
    parameter integer EBLK = 20;
    parameter integer LDPC_P = 16; // production lean-full lane count
    parameter integer RXLEN = 40000;
    parameter [31:0] SIGMA2 = 32'd1000000;
    parameter [15:0] WSCALE = 16'd4096;
    parameter [23:0] SYNC_CFG = 24'd0;         // {squelch, margin, threshold Q8} as the host writes them (0 = RTL defaults)
    parameter [31:0] SYNC_CTL = 32'd0;         // register SYNC_CTL (kbnn_modem_top register map)
    parameter [7:0]  BAND = 8'hFF;             // active subcarrier groups of the received signal (FF = full width)
    parameter integer GRID = 0;                // TDD: SYNC_CTL[15] grid_en forced on, [28] holdoff off (kbnn_modem_top with a role)
    parameter integer RS = 0;                  // RS density (docs/TDD.md section 2)
    parameter integer REP = 0;                 // repetition log2 R (kbnn_rx_deframer chase combining)
    parameter integer REP_PHASE = 0;           // deliberately wrong initial phase for acquisition tests
    localparam integer N = 1 << LOGN;
    reg clk = 0, pclk = 0, rst = 1, prst = 1;
    always #65.1 clk = ~clk;      // 7.68 MHz sample clock (cfg_5m: one sample per clock in this testbench)
    always #5 pclk = ~pclk;       // 100 MHz processing clock
    reg in_valid = 0; reg signed [15:0] in_re = 0, in_im = 0;
    reg word_rd = 0; wire [31:0] word_data; wire word_empty;
    reg [31:0] bnn_ctrl = 0, bnn_wdata = 0; reg bnn_we = 0; reg [15:0] bnn_addr = 0; wire [31:0] bnn_status;
    wire [31:0] sync_stat;
    wire [31:0] blocks_ok, blocks_bad, blocks_idle, frames_synced, rx_overruns; wire signed [31:0] cfo_inc; wire signed [15:0] cpe; wire fifo_ovf;
    wire f_req, f_ack, f_rd_en, f_ov, f_osof; wire [LOGN-1:0] f_rd_addr, f_oidx; wire [31:0] f_rd_data; wire signed [17:0] f_ore, f_oim;
    kbnn_rx_top #(.LOGN(LOGN), .CP(CP), .NSYM_FRAME(NSYM_FRAME), .LDPC_P(LDPC_P), .SYNC_PIPE_LAT(6)) dut (   // one sample per clock here: 6 detector stages = 6 samples

        .clk(clk), .rst(rst), .in_valid(in_valid), .in_re(in_re), .in_im(in_im), .enable(1'b1),
        .pclk(pclk), .prst(prst), .mod(MOD[1:0]), .e_blocks(EBLK[5:0]), .max_iter(5'd6), .sigma2(SIGMA2), .sync_cfg(SYNC_CFG), .sync_ctl(GRID ? {SYNC_CTL[31:16], 1'b1, SYNC_CTL[14:0]} : SYNC_CTL), .sync_stat(sync_stat), .re_mask({104{1'b1}}), .band(BAND), .w_scale(WSCALE),
        .rs(RS[0]), .mute(1'b0), .fw_start(1'b0), .trk(1'b0), .peer(5'd0), .tr_v(), .tr_err(), .rep_l2(REP[1:0]),
        .eng_rst(prst), .bnn_ctrl(bnn_ctrl), .bnn_we(bnn_we), .bnn_re(1'b0), .bnn_addr(bnn_addr), .bnn_wdata(bnn_wdata), .bnn_rdata(), .bnn_rvalid(), .bnn_status(bnn_status),
        .word_rd(word_rd), .word_data(word_data), .word_empty(word_empty),
        .blocks_ok(blocks_ok), .blocks_bad(blocks_bad), .blocks_idle(blocks_idle), .frames_synced(frames_synced),
        .cfo_inc(cfo_inc), .cpe_angle(cpe), .fifo_overflow(fifo_ovf), .rx_overruns(rx_overruns),
        .fft_req(f_req), .fft_ack(f_ack), .fft_rd_en(f_rd_en), .fft_rd_addr(f_rd_addr), .fft_rd_data(f_rd_data),
        .fft_out_valid(f_ov), .fft_out_sof(f_osof), .fft_out_idx(f_oidx), .fft_out_re(f_ore), .fft_out_im(f_oim));
    kbnn_fft_shared #(.LOGN(LOGN)) u_fft (.clk(pclk), .rst(prst),
        .tx_req(1'b0), .tx_ack(), .tx_rd_en(), .tx_rd_addr(), .tx_rd_data(32'd0), .tx_out_valid(), .tx_out_sof(), .tx_out_idx(), .tx_out_re(), .tx_out_im(),
        .rx_req(f_req), .rx_ack(f_ack), .rx_rd_en(f_rd_en), .rx_rd_addr(f_rd_addr), .rx_rd_data(f_rd_data),
        .rx_out_valid(f_ov), .rx_out_sof(f_osof), .rx_out_idx(f_oidx), .rx_out_re(f_ore), .rx_out_im(f_oim), .busy());
    reg [31:0] vrx [0:RXLEN-1];
    integer i, fd, fl, nwords = 0;
    // dump the LLRs entering the deframer and the equalised REs: "sym u pilot re im w l0 l1 l2 l3 l4 l5"
    always @(posedge pclk) if (dut.ce_v) begin
        $fwrite(fl, "%0d %0d %0d %0d %0d %0d\n", dut.cur_sym, dut.ce_u, dut.ce_pilot, dut.ce_re, dut.ce_im, dut.ce_w);
    end
    always @(posedge pclk) if (dut.decoder_fs) $fwrite(fl, "F\n");
    // equaliser noise estimate (RX_NOISE / RX_SIG registers), one line per update
    always @(posedge pclk) if (dut.u_ce.noise_valid) $display("RX_NOISE %0d RX_SIG %0d sym %0d", dut.u_ce.noise_acc, dut.u_ce.sig_acc, dut.cur_sym);
    always @(posedge pclk) if (dut.decoder_valid) begin
        $fwrite(fl, "L %0d %0d %0d %0d %0d %0d\n", $signed(dut.llr6[5:0]), $signed(dut.llr6[11:6]), $signed(dut.llr6[17:12]),
                $signed(dut.llr6[23:18]), $signed(dut.llr6[29:24]), $signed(dut.llr6[35:30]));
    end
    reg rd_pending = 0;
    integer sample_cnt = 0, n_ready = 0, n_start = 0, n_fs = 0, n_done = 0;
    always @(posedge pclk) begin
        if (dut.sym_ready) n_ready = n_ready + 1;
        if (dut.ce_start) begin n_start = n_start + 1; $display("CE_START #%0d sym %0d (ready %0d, fs %0d) at pclk-time %0t", n_start, dut.cur_sym, n_ready, n_fs, $time); end
        if (dut.fs_p) n_fs = n_fs + 1;
        if (dut.ce_done) n_done = n_done + 1;
    end
    always @(posedge clk) begin
        if (in_valid) sample_cnt = sample_cnt + 1;
        if (dut.sync_pulse) $display("SYNC pulse at input sample %0d: sync_delay %0d -> start sample %0d, cfo_inc %0d", sample_cnt, dut.sync_delay, sample_cnt - dut.sync_delay, dut.cfo_inc);
        if (dut.accept) $display("SYNC_EV accept at input sample %0d: start sample %0d", sample_cnt, sample_cnt - dut.sync_delay);
        if (dut.confirm) $display("SYNC_EV confirm at input sample %0d: start sample %0d", sample_cnt, sample_cnt - dut.sync_delay);
        if (dut.sym_start) $display("SYM_START issued at input sample %0d (delayed stream), cfo_hold %0d", sample_cnt, dut.cfo_hold);
        if (dut.frame_done) $display("FRAME_DONE at sample %0d", sample_cnt);

    end
    initial begin
        $readmemh("sim/build/link_rx.hex", vrx);
        fd = $fopen("sim/build/link_rx_bytes.hex", "w");
        fl = $fopen("sim/build/link_rx_llr.txt", "w");
        repeat (3) @(posedge clk); rst = 0; prst = 0;
        if (REP_PHASE != 0) begin
            force dut.u_defr.rr=REP_PHASE[1:0];
            @(negedge pclk); release dut.u_defr.rr;
        end
`ifdef TB_NEURAL_LLR
        begin : load_decoder
            reg [17:0] rows [0:1023]; integer k;
            $readmemh("sim/vectors/neural_llr.hex", rows);
            for (k=0; k<1024; k=k+1) begin
                @(negedge pclk); bnn_we=1; bnn_addr=16'h7000+MOD*1024+k; bnn_wdata=rows[k];
            end
            @(negedge pclk); bnn_addr=16'h6400; bnn_wdata=MOD;
            @(negedge pclk); bnn_we=0; bnn_ctrl=4;
            if (bnn_status[15:12] != (8 | (1 << MOD))) $fatal(1,"resident decoder image incomplete");
        end
`endif
`ifdef TB_BNN
        begin : load_bnn       // engine image through the host bus ports (sim/vectors/bnn_eng.hex: "addr data" per line)
            integer fe, n, nw; reg [15:0] ea; reg [31:0] ed;
            fe = $fopen("sim/vectors/bnn_eng.hex", "r"); nw = 0;
            if (fe == 0) begin $display("FAIL tb_rx_link: cannot open sim/vectors/bnn_eng.hex"); $finish; end
            while (!$feof(fe)) begin
                n = $fscanf(fe, "%h %h\n", ea, ed);
                if (n == 2) begin @(negedge pclk); bnn_we = 1; bnn_addr = ea; bnn_wdata = ed; @(negedge pclk); bnn_we = 0; nw = nw + 1; end
            end
            $fclose(fe);
            @(negedge pclk); bnn_ctrl = bnn_ctrl | 32'h0F01;        // enable, multi-head image (feature spec v4)
            $display("BNN image loaded (%0d engine writes), BNN_CTRL 0x%08x", nw, bnn_ctrl);
        end
`endif
        for (i = 0; i < RXLEN; i = i + 1) begin
            @(negedge clk); in_valid = 1; in_re = vrx[i][31:16]; in_im = vrx[i][15:0];
        end
        for (i = 0; i < 3 * N; i = i + 1) begin @(negedge clk); in_valid = 1; in_re = 0; in_im = 0; end
        @(negedge clk); in_valid = 0;
        repeat (60000) @(posedge pclk);     // let the last decodes finish
        $fclose(fd); $fclose(fl);
        $display("DONE tb_rx_link: frames_synced %0d blocks_ok %0d bad %0d idle %0d words %0d cfo_inc %0d cpe %0d fifo_ovf %b rx_overruns %0d bnn_status %08x sync_stat %08x",
                 frames_synced, blocks_ok, blocks_bad, blocks_idle, nwords, cfo_inc, cpe, fifo_ovf, rx_overruns, bnn_status, sync_stat);
        $finish;
    end
    // drain the word FIFO
    always @(posedge clk) begin
        word_rd <= !word_empty && !word_rd;
        rd_pending <= word_rd && !word_empty;
        if (rd_pending) begin
            $fwrite(fd, "%02x\n%02x\n%02x\n%02x\n", word_data[7:0], word_data[15:8], word_data[23:16], word_data[31:24]);
            nwords = nwords + 1;
        end
    end
endmodule
