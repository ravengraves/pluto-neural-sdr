// Verify slot-map grants at the scheduler's real guard boundary.
`timescale 1ns/1ps
module tb_mask_guard;
    localparam SYM=1096;
    reg clk=0; always #5 clk=~clk;
    reg rst=1, pending=0;
    reg [31:0] txmask=5, next_txmask=0;
    wire run, txnrx, safe;
    kbnn_tdd_ctl dut(.clk(clk),.rst(rst),.enable(1'b1),.role(2'd1),.p_m1(5'd3),
        .gs(3'd1),.txmask(txmask),.rxmask(~txmask),.ta(12'd0),.lead(8'd40),.tail(8'd20),.rxtail(8'd8),
        .idle_tx(1'b0),.adv(1'b1),.rx_tick(1'b1),.rx_ev(1'b0),.rx_since_start(32'd0),.tx_ready(1'b1),
        .tr_v(1'b0),.tr_err(12'd0),.mask_wait(pending),.mask_boundary(safe),.tx_run(run),.ensm_txnrx(txnrx));
    integer ticks=0, grants=0, burst_start, burst_length;
    always @(posedge clk) begin
        ticks=ticks+1;
        if(pending && safe) begin
            if(run || txnrx || dut.lead_on || dut.keep_on || dut.at_lead || dut.at_trig)
                $fatal(1,"grant overlapped a frame, lead, bridge or trigger");
            txmask<=next_txmask; pending<=0; grants=grants+1;
        end
    end
    initial begin
        repeat(5) @(negedge clk); rst=0;
        // An already-armed slot must transmit its complete frame before retirement.
        wait(dut.lead_on && dut.nslot==2); @(negedge clk); next_txmask=1; pending=1;
        @(posedge run); burst_start=ticks; @(negedge run); burst_length=ticks-burst_start;
        if(burst_length!=14*SYM || grants!=0) $fatal(1,"armed frame truncated: %0d",burst_length);
        wait(grants==1);
        @(posedge run); if(dut.cur_slot!=0) $fatal(1,"retired slot %0d transmitted",dut.cur_slot);
        // Restore adjacent slots, then relinquish them during the TX-window bridge.
        @(negedge clk); next_txmask=7; pending=1;
        wait(grants==2); wait(dut.keep_on); @(negedge clk); next_txmask=1; pending=1;
        wait(grants==3);
        @(posedge run); if(dut.cur_slot!=0) $fatal(1,"old window continued after grant");
        $display("PASS slot permissions drain armed frame (%0d samples) and release consecutive-slot TX bridge",burst_length);
        $finish;
    end
    initial begin #10000000; $fatal(1,"timeout grants=%0d slot=%0d",grants,dut.slot); end
endmodule
