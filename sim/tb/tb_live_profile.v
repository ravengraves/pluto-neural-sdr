// Exercise the independent AXI/source clocks, actual register bank, profile
// mailbox and frame-safe path transitions. The integration TDD bench drives
// real RF frames; this bench controls individual boundary/flush edge cases.
`timescale 1ns/1ps
module tb_live_profile;
    reg clk=0; always #8 clk=~clk;
    reg [3:0] wstrb=15;
    localparam DECIM=1;
    reg pclk = 0; always #5 pclk = ~pclk;
    reg rst = 1, aresetn = 0;
    // sample cadence
    reg [3:0] dcnt = 0; always @(posedge clk) dcnt <= (dcnt == DECIM - 1) ? 4'd0 : dcnt + 1'b1;
    wire svalid = (dcnt == 0);
    // AXI-Lite
    reg awvalid = 0, wvalid = 0, bready = 1, arvalid = 0, rready = 1; reg [15:0] awaddr = 0, araddr = 0; reg [31:0] wdata = 0;
    wire awready, wready, bvalid, arready, rvalid; wire [31:0] rdata; wire [1:0] bresp, rresp;
    // DAC / ADC
    wire [15:0] dac_i0, dac_q0, dac_i1, dac_q1; wire dac_dunf, adc_dovf;
    reg  signed [15:0] adc_i0 = 0, adc_q0 = 0;
    wire cp_we; wire [15:0] cp_d0, cp_d1, cp_d2, cp_d3; wire cp_en0, cp_en1, cp_en2, cp_en3;
    wire up_rd_en; wire up_en0, up_en1, up_en2, up_en3;
    reg  [15:0] up_d0 = 0, up_d1 = 0;
    kbnn_modem_top #(.MODEM_FULL(1), .NSYM_FRAME(14), .TW_DIR("rtl/fft/twiddles/"),
                     .PROG_FILE("rtl/ldpc/kbnn_ldpc_bg2_z64_prog.hex"), .EDGE_FILE("rtl/ldpc/kbnn_ldpc_bg2_z64_edges.hex"), .TANH_FILE("rtl/xnor/kbnn_tanh_q64.hex")) dut (
        .clk(clk), .rst(rst),
        .adc_valid_i0(svalid), .adc_valid_q0(svalid), .adc_valid_i1(svalid), .adc_valid_q1(svalid),
        .adc_enable_i0(1'b1), .adc_enable_q0(1'b1), .adc_enable_i1(1'b0), .adc_enable_q1(1'b0),
        .adc_data_i0(adc_i0), .adc_data_q0(adc_q0), .adc_data_i1(16'd0), .adc_data_q1(16'd0), .adc_dovf(adc_dovf),
        .cpack_fifo_wr_en(cp_we), .cpack_enable_0(cp_en0), .cpack_enable_1(cp_en1), .cpack_enable_2(cp_en2), .cpack_enable_3(cp_en3),
        .cpack_fifo_wr_data_0(cp_d0), .cpack_fifo_wr_data_1(cp_d1), .cpack_fifo_wr_data_2(cp_d2), .cpack_fifo_wr_data_3(cp_d3), .cpack_fifo_wr_overflow(1'b0),
        .upack_fifo_rd_en(up_rd_en), .upack_enable_0(up_en0), .upack_enable_1(up_en1), .upack_enable_2(up_en2), .upack_enable_3(up_en3),
        .upack_fifo_rd_data_0(up_d0), .upack_fifo_rd_data_1(up_d1), .upack_fifo_rd_data_2(16'd0), .upack_fifo_rd_data_3(16'd0), .upack_fifo_rd_underflow(1'b0),
        .dac_valid_i0(svalid), .dac_valid_q0(svalid), .dac_valid_i1(svalid), .dac_valid_q1(svalid),
        .dac_enable_i0(1'b1), .dac_enable_q0(1'b1), .dac_enable_i1(1'b0), .dac_enable_q1(1'b0),
        .dac_data_i0(dac_i0), .dac_data_q0(dac_q0), .dac_data_i1(dac_i1), .dac_data_q1(dac_q1), .dac_dunf(dac_dunf), .ensm_enable(), .ensm_txnrx(),
        .s_axi_aclk(pclk), .s_axi_aresetn(aresetn),
        .s_axi_awvalid(awvalid), .s_axi_awaddr(awaddr), .s_axi_awprot(3'd0), .s_axi_awready(awready),
        .s_axi_wvalid(wvalid), .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wready(wready),
        .s_axi_bvalid(bvalid), .s_axi_bresp(bresp), .s_axi_bready(bready),
        .s_axi_arvalid(arvalid), .s_axi_araddr(araddr), .s_axi_arprot(3'd0), .s_axi_arready(arready),
        .s_axi_rvalid(rvalid), .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rready(rready));

    task axi_wr(input [15:0] a, input [31:0] d); begin
        @(posedge pclk); awaddr <= a; wdata <= d; awvalid <= 1; wvalid <= 1;
        @(posedge pclk); while (awvalid || wvalid) @(posedge pclk);     // the handshake block below clears them (race-free in any simulator)
        while (!bvalid) @(posedge pclk); @(posedge pclk);
    end endtask
    task axi_rd(input [15:0] a, output [31:0] d); begin
        @(posedge pclk); araddr <= a; arvalid <= 1;
        @(posedge pclk); while (arvalid) @(posedge pclk);
        while (!rvalid) @(posedge pclk); d = rdata; @(posedge pclk);
    end endtask
    // actually sample the handshake at the clock edge
    always @(posedge pclk) begin
        if (awvalid && awready) awvalid <= 0;
        if (wvalid && wready) wvalid <= 0;
        if (arvalid && arready) arvalid <= 0;
    end


    localparam [31:0] P0={5'd3,3'd1,8'h18,1'b0,2'd0,5'd6,6'd20,2'd0},
        P1={5'd3,3'd1,8'h18,1'b1,2'd1,5'd8,6'd24,2'd1},
        P2={5'd2,3'd2,8'h08,1'b0,2'd2,5'd7,6'd23,2'd2};
    reg [31:0] value;
    task expect_reg(input integer index,input [31:0] mask,input [31:0] expected);
        begin
            axi_rd(index*4,value);
            if((value&mask)!==expected) $fatal(1,"reg%0d %08h mask %08h expected %08h",index,value,mask,expected);
        end
    endtask
    task submit(input [31:0] word);
        axi_wr(37*4,word);
    endtask
    task no_pending;
        integer n;
        begin
            n=0;
            axi_rd(39*4,value);
            while(value[0] && n<3000) begin n=n+1; axi_rd(39*4,value); end
            if(value[0]) $fatal(1,"stuck pending status=%h req=%h active=%h pending=%b geo=%b sf=%d flush=%d run=%b submit=%b seen=%b ack=%b",value,dut.requested_profile,dut.active_profile,dut.profile_pending,dut.geometry_change,dut.silent_sf,dut.tx_flush,dut.tx_run,dut.submit_toggle,dut.submit_seen,dut.submit_ack);
        end
    endtask
    task boundary(input bit drained);
        begin
            force dut.g_modem.u_core.u_rx.plane_drained=drained;
            force dut.g_modem.u_core.u_rx.boot_good=1;
            @(negedge pclk); @(negedge pclk);
            release dut.g_modem.u_core.u_rx.boot_good; release dut.g_modem.u_core.u_rx.plane_drained;
        end
    endtask
    // Seed a long-running receiver and put a pending block at CRC comparison.
    // AXI must observe the original counts while acquisition discards that block.
`define RX dut.g_modem.u_core.u_rx
    task counter_epochs;
        begin
            @(negedge pclk);
            if (!`RX.use_boot || `RX.prst) $fatal(1,"receiver not in automatic mode");
            `RX.u_defr.blocks_ok = 32'h10010001;
            `RX.u_defr.blocks_bad = 32'h20020002;
            `RX.u_defr.blocks_idle = 32'h30030003;
            `RX.u_defr.dstate = `RX.u_defr.D_CMP;
            force `RX.boot_changed = 1;
            @(negedge pclk);
            if (`RX.u_defr.dstate != `RX.u_defr.D_IDLE) $fatal(1,"partial block survived acquisition");
            release `RX.boot_changed;
            expect_reg(16,-1,32'h10010001); expect_reg(17,-1,32'h20020002); expect_reg(18,-1,32'h30030003);
            // A completed bad block in the new profile still advances its counter.
            @(negedge pclk); `RX.u_defr.dstate = `RX.u_defr.D_CMP; `RX.u_defr.any_one = 0;
            @(negedge pclk);
            expect_reg(17,-1,32'h20020003);
            axi_wr(2*4,0);
            expect_reg(16,-1,0); expect_reg(17,-1,0); expect_reg(18,-1,0);
            axi_wr(2*4,1);
            expect_reg(39,32'h4000,32'h4000);
            $display("PASS AXI RX counters survive acquisition, discard a pending CRC and clear on MODE 0");
        end
    endtask
`undef RX
    integer i;
    initial begin
        repeat(8) @(negedge pclk); rst=0; aresetn=1;
        expect_reg(1,-1,32'h0008ffff); expect_reg(61,-1,32'h48430421);
        axi_wr(61*4,0); expect_reg(61,-1,32'h48430421);
        axi_wr(45*4,1); axi_wr(46*4,6);
        repeat(4) @(negedge clk);
        expect_reg(58,-1,1); expect_reg(59,-1,6); expect_reg(57,63,16);
        axi_wr(57*4,1); expect_reg(57,14,6);
        submit(P0); no_pending(); expect_reg(37,-1,P0); expect_reg(38,-1,P0); expect_reg(39,31,16);
        submit(P0); no_pending();
        wstrb=3; submit(P1); wstrb=15; expect_reg(39,14,8); expect_reg(37,-1,P0);
        submit(P1|3); expect_reg(39,14,2);
        submit({5'd3,3'd1,8'hff,1'b0,2'd2,5'd6,6'd20,2'd2}); expect_reg(39,14,2);
        expect_reg(38,-1,P0);
        axi_wr(40*4,32'hf05); expect_reg(39,'h700,'h300); // immediate idle
        axi_wr(51*4,32'h80001); axi_wr(2*4,1);
        repeat(10) @(negedge clk);
        counter_epochs();
        force dut.tx_run=1;
        submit(P1); expect_reg(39,15,1); expect_reg(37,-1,P1); expect_reg(38,-1,P0);
        submit(P1); expect_reg(39,15,1);
        submit(P2); expect_reg(39,15,5); expect_reg(37,-1,P1);
        submit(0); expect_reg(39,15,3); expect_reg(38,-1,P0);
        axi_wr(40*4,32'hf04); expect_reg(39,'h700,'h700);
        boundary(0); expect_reg(39,'h700,'h700); boundary(1); expect_reg(39,'h700,'h200);
        axi_wr(40*4,32'hf01); expect_reg(39,'h700,'h600);
        boundary(1); expect_reg(39,'h700,'h100);
        force dut.tx_run=0;
        no_pending(); expect_reg(38,-1,P1);
        submit(P1); expect_reg(39,15,0);
        // An old UE's lease expires before an NR scheduler-geometry change.
        submit(P2); repeat(12) @(negedge clk);
        for(i=0;i<3;i=i+1) begin
            @(negedge clk); force dut.sf_tick=1; @(negedge clk); force dut.sf_tick=0;
            expect_reg(38,-1,P1); expect_reg(39,1,1);
        end
        @(negedge clk); force dut.sf_tick=1; @(negedge clk); force dut.sf_tick=0;
        no_pending(); expect_reg(38,-1,P2);
        release dut.sf_tick; release dut.tx_run;
        force dut.mask_boundary=0;
        axi_wr(45*4,3); axi_wr(46*4,4); expect_reg(58,-1,1); expect_reg(59,-1,6);
        wstrb=3; axi_wr(57*4,1); wstrb=15; expect_reg(57,14,8);
        axi_wr(57*4,1); expect_reg(57,15,1);
        // Staging and resubmission cannot overwrite the pair while it transfers.
        axi_wr(46*4,8); expect_reg(46,-1,4); expect_reg(57,15,5);
        axi_wr(57*4,1); expect_reg(57,15,5); expect_reg(58,-1,1);
        force dut.mask_boundary=1; repeat(10) @(negedge clk);
        expect_reg(58,-1,3); expect_reg(59,-1,4); expect_reg(57,1,0);
        release dut.mask_boundary;
        axi_wr(46*4,2); axi_wr(57*4,1); expect_reg(57,14,2); expect_reg(58,-1,3);
        axi_wr(45*4,0); axi_wr(57*4,1); expect_reg(57,14,2);
        axi_wr(51*4,32'h80003); repeat(16) @(negedge clk);
        expect_reg(39,'h60,'h60); expect_reg(57,'h30,'h30);
        if(dut.ensm_txnrx || cp_we || up_rd_en || dac_i0!=0 || dac_q0!=0)
            $fatal(1,"standby RF or DMA enabled");
        submit(P1); no_pending(); expect_reg(38,-1,P1); expect_reg(39,'h300,'h100);
        axi_wr(46*4,1); axi_wr(57*4,1); repeat(12) @(negedge clk);
        expect_reg(57,63,48); expect_reg(58,-1,0); expect_reg(59,-1,1);
        axi_wr(51*4,32'h80002); repeat(10) @(negedge clk);
        submit(P0); expect_reg(39,14,6); expect_reg(37,-1,P1);
        axi_wr(57*4,1); repeat(12) @(negedge clk); expect_reg(57,15,0);
        axi_wr(46*4,2); axi_wr(57*4,1); expect_reg(57,14,2); expect_reg(59,-1,1);
        // A former NR (last submission P1) learns a different active profile
        // as UE. A duplicate P1 on returning to standby must publish P1 again.
        force dut.peer_profile=P0; force dut.lease_sync=7;
        @(negedge clk); force dut.new_peer=1; @(negedge clk); release dut.new_peer;
        repeat(20) @(negedge clk); expect_reg(38,-1,P0);
        axi_wr(51*4,32'h80003); repeat(16) @(negedge clk);
        release dut.lease_sync; release dut.peer_profile;
        submit(P1); no_pending(); expect_reg(38,-1,P1); expect_reg(57,48,48);
        $display("PASS local AXI ownership staging, boundary commit, invalid/busy writes, UE zero TX and radio standby");
        $display("PASS live profile AXI submission, retries, boundary/geometry flush, NN enables");
        $finish;
    end
    initial begin #1000000; $fatal(1,"timeout"); end
endmodule
