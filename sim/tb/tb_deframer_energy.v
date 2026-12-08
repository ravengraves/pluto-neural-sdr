// Drive the deployed 16-lane decoder with two good e20 payload blocks followed
// by one block of zero LLRs. The third block reuses the first block's RAM bank
// while the decoder is still working on that first block.
`timescale 1ns/1ps
module tb_deframer_energy;
    reg clk = 0;
    always #5 clk = ~clk;
    reg rst = 1, valid = 0;
    reg [35:0] llrs = 0;
    reg [23:0] vectors [0:639];
    wire [31:0] ok, bad, idle;
    wire byte_valid, overflow;
    wire [7:0] byte_data;
    kbnn_rx_deframer #(.P(16)) dut (
        .clk(clk), .session_rst(rst), .profile_flush(1'b0), .bootstrap(1'b0),
        .frame_phase(2'b0), .frame_sync(1'b0), .e_blocks(6'd20), .mod(2'd1),
        .max_iter(5'd6), .rep_l2(2'd0), .mask_ok(1'b1), .llr_valid(valid),
        .llr_in(llrs), .blocks_ok(ok), .blocks_bad(bad), .blocks_idle(idle),
        .byte_valid(byte_valid), .byte_data(byte_data), .fifo_overflow(overflow));

    integer i, emitted = 0, mismatches = 0;
    always @(posedge clk) begin
        if (byte_valid) begin
            if (byte_data !== emitted[7:0]) mismatches = mismatches + 1;
            emitted = emitted + 1;
        end
    end

    initial begin
        $readmemh("sim/build/deframer_energy.hex", vectors);
        repeat (5) @(negedge clk);
        rst = 0;
        for (i = 0; i < 960; i = i + 1) begin
            @(negedge clk);
            valid = 1;
            llrs = i < 640 ? {12'd0, vectors[i]} : 36'd0;
        end
        @(negedge clk); valid = 0;
        repeat (30000) @(negedge clk);
        if (ok !== 2 || bad !== 1 || idle !== 0 || overflow !== 0 ||
            emitted != 156 || mismatches != 0)
            $fatal(1, "ok=%0d bad=%0d idle=%0d overflow=%b bytes=%0d mismatches=%0d",
                   ok, bad, idle, overflow, emitted, mismatches);
        $display("PASS deframer energy follows the decoded block through input bank reuse");
        $finish;
    end
endmodule
