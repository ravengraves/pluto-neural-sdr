`timescale 1ns/1ps
// Runs kbnn_tx_top for NFRAMES frames and dumps the transmitted I/Q samples to sim/build/link_tx.hex.
module tb_tx_dump;
    parameter integer LOGN = 10;
    parameter integer CP = 72;
    parameter integer NSYM_FRAME = 14;
    parameter integer MOD = 1;
    parameter integer EBLK = 20;
    parameter integer NBYTES = 78 * 40;
    parameter integer NFRAMES = 2;
    parameter [7:0]   BAND = 8'hFF;          // active subcarrier groups of the transmitter (FF = full width)
    parameter integer RS = 0;                // RS density (docs/TDD.md section 2)
    parameter integer GAP = 0;               // TDD bursts: GAP samples of zeros after every burst (tx_run released per burst)
    parameter integer BURST = 1;             // frames per burst (2 = the nr's slot 0)
    parameter integer GAP2 = 0;              // != 0: gaps alternate GAP2, GAP, GAP2, ... (a ue with two adjacent slots: GAP2 = GS symbols)
    parameter integer REP = 0;               // repetition log2 R (kbnn_tx_framer)
    localparam integer N = 1 << LOGN;
    // sample clock 61.44 MHz (16.276 ns), processing clock 100 MHz
    reg clk = 0, rst = 1; always #8.138 clk = ~clk;
    reg pclk = 0; always #5 pclk = ~pclk;
    reg byte_valid = 0; reg [7:0] byte_data = 0; wire byte_ready;
    wire tx_valid, tx_sym_start, tx_underrun; wire signed [15:0] tx_re, tx_im; wire [31:0] blocks_sent, idle_blocks, symbols_built;
    wire f_req, f_ack, f_rd_en, f_ov, f_osof; wire [LOGN-1:0] f_rd_addr, f_oidx; wire [31:0] f_rd_data; wire signed [17:0] f_ore, f_oim;
    // DAC sample request: one in DECIM clocks (4 -> 15.36 MSPS, 8 -> 7.68 MSPS)
    parameter integer DECIM = 8;
    parameter integer BYTE_GAPS = 0;
    reg [31:0] gap_rng = 32'h74192;
    always @(negedge clk) gap_rng <= {gap_rng[30:0],gap_rng[31]^gap_rng[21]^gap_rng[1]^gap_rng[0]};
    reg [3:0] dcnt = 0; always @(posedge clk) dcnt <= (dcnt == DECIM - 1) ? 4'd0 : dcnt + 1'b1;
    wire tx_adv = (dcnt == 0);
    // Wait for a filled CP buffer before the first burst, as kbnn_tdd_ctl does.
    // Starting the timer at reset truncated the first burst by the builder startup time.
    // Frame release: tx_run high for exactly NSYM_FRAME symbols of tx_adv, then GAP samples low (GAP = 0: continuous)
    reg tx_run = (GAP == 0); reg burst_started = 0; wire tx_ready; integer rcnt = 0, bcnt = 0;
    wire [31:0] gl = (GAP2 != 0 && bcnt % 2 == 1) ? GAP2 : GAP;   // continuous: with GAP2 = 0 an @* block has no sensitivity (gl stayed X)
    always @(posedge clk) if (GAP != 0 && tx_adv) begin
        if (!burst_started) begin
            if (tx_ready) begin tx_run <= 1'b1; burst_started <= 1'b1; rcnt <= 0; end
        end else if (tx_run) begin if (rcnt == BURST * NSYM_FRAME * (N + CP) - 1) begin tx_run <= 1'b0; rcnt <= 0; bcnt <= bcnt + 1; end else rcnt <= rcnt + 1; end
        else if (rcnt == gl - 1 && tx_ready) begin tx_run <= 1'b1; rcnt <= 0; end else if (rcnt != gl - 1) rcnt <= rcnt + 1;
    end
    kbnn_tx_top #(.LOGN(LOGN), .CP(CP), .NSYM_FRAME(NSYM_FRAME)) dut (.clk(clk), .rst(rst), .enable(1'b1), .tx_run(tx_run), .tx_ready(tx_ready), .re_mask({104{1'b1}}), .band(BAND), .rs(RS[0]), .tx_adv(tx_adv), .mod(MOD[1:0]), .e_blocks(EBLK[5:0]), .rep_l2(REP[1:0]),
        .byte_valid(byte_valid), .byte_data(byte_data), .byte_ready(byte_ready), .tx_valid(tx_valid), .tx_sym_start(tx_sym_start),
        .tx_re(tx_re), .tx_im(tx_im), .tx_underrun(tx_underrun), .blocks_sent(blocks_sent), .idle_blocks(idle_blocks), .symbols_built(symbols_built),
        .pclk(pclk), .prst(rst), .fft_req(f_req), .fft_ack(f_ack), .fft_rd_en(f_rd_en), .fft_rd_addr(f_rd_addr), .fft_rd_data(f_rd_data),
        .fft_out_valid(f_ov), .fft_out_sof(f_osof), .fft_out_idx(f_oidx), .fft_out_re(f_ore), .fft_out_im(f_oim), .dbg());
    kbnn_fft_shared #(.LOGN(LOGN)) u_fft (.clk(pclk), .rst(rst),
        .tx_req(f_req), .tx_ack(f_ack), .tx_rd_en(f_rd_en), .tx_rd_addr(f_rd_addr), .tx_rd_data(f_rd_data),
        .tx_out_valid(f_ov), .tx_out_sof(f_osof), .tx_out_idx(f_oidx), .tx_out_re(f_ore), .tx_out_im(f_oim),
        .rx_req(1'b0), .rx_ack(), .rx_rd_en(), .rx_rd_addr(), .rx_rd_data(32'd0), .rx_out_valid(), .rx_out_sof(), .rx_out_idx(), .rx_out_re(), .rx_out_im(), .busy(), .dbg());
    // Preserve the actual coded grid for frame-boundary continuity diagnosis.
    parameter integer GRID_TRACE = 0;
    integer grid_fd;
    initial if (GRID_TRACE) grid_fd=$fopen("sim/build/link_tx_grid.txt","w");
    always @(posedge clk)if(GRID_TRACE && dut.grid_we && !dut.init_busy)
        $fwrite(grid_fd,"%0d %0d %0d %0d %0d\n",dut.symbols_built,dut.sym_l,dut.grid_k,$signed(dut.grid_re),$signed(dut.grid_im));
    reg [7:0] vbytes [0:NBYTES-1];
    integer bi = 0, fd, nsamp = 0, starts = 0, underruns = 0;
    initial begin
        $readmemh("sim/vectors/tx_chain_bytes.hex", vbytes);
        fd = $fopen("sim/build/link_tx.hex", "w");
        repeat (3) @(posedge clk); @(posedge pclk); rst = 0;
        // run until NFRAMES frames + 1 symbol have been transmitted
        while (starts < NFRAMES * NSYM_FRAME + 1) @(posedge clk);
        $fclose(fd);
        $display("DONE tb_tx_dump: %0d samples, %0d symbol starts, blocks_sent %0d idle %0d underruns %0d", nsamp, starts, blocks_sent, idle_blocks, underruns);
        $finish;
    end
    always @(posedge clk) if (byte_valid && byte_ready) bi <= bi + 1;  // same-cycle valid/ready; non-blocking: the DUT samples the old byte (race-free)
    always @* begin
        byte_valid = (bi < NBYTES) && (!BYTE_GAPS || gap_rng[3:0] == 0);
        byte_data = vbytes[(bi < NBYTES) ? bi : 0];
    end
    always @(posedge clk) begin
        if (tx_valid) begin
            if (tx_sym_start) starts = starts + 1;
            if (starts >= 1 && starts <= NFRAMES * NSYM_FRAME) begin $fwrite(fd, "%04x%04x\n", tx_re & 16'hffff, tx_im & 16'hffff); nsamp = nsamp + 1; end
        end
        if (GAP != 0 && tx_adv && !tx_run && starts >= 1 && starts < NFRAMES * NSYM_FRAME) begin $fwrite(fd, "00000000\n"); nsamp = nsamp + 1; end   // burst gap on air
        if (tx_underrun) begin underruns = underruns + 1; $display("  underrun at %0t (symbol start #%0d), fft_req %b inflight %0d cp_free %0d wtog %b rtog %b rd_buf %0d filled_r %b", $time, starts, f_req, dut.inflight, dut.cp_free, dut.u_cp.wtog, dut.u_cp.rtog, dut.u_cp.rd_buf, dut.u_cp.filled_r); end
    end
    always @(posedge pclk) if (f_ack) $display("  fft ack at %0t  wtog %b rtog %b wr_buf %0d rd_buf %0d wr_busy %b", $time, dut.u_cp.wtog, dut.u_cp.rtog, dut.u_cp.wr_buf, dut.u_cp.rd_buf, dut.u_cp.wr_busy);
    always @(posedge pclk) if (f_ov && f_osof) $display("  fft out sof at %0t -> wr_buf %0d wr_busy %b filled_w %b", $time, dut.u_cp.wr_buf, dut.u_cp.wr_busy, dut.u_cp.filled_w);
    always @(posedge pclk) if (dut.u_cp.in_valid && !dut.u_cp.in_sof && dut.u_cp.in_cnt == N-1) $display("  cp frame complete at %0t buf %0d", $time, dut.u_cp.wr_buf);
    always @(posedge clk) if (tx_valid && tx_sym_start) $display("  sym start #%0d at %0t", starts + 1, $time);
endmodule
