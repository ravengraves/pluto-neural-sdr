// Replay measured comb-table snapshots and compare complete corrected H and
// all rich integer context fields against the frozen training reference.
`timescale 1ns/1ps
module tb_pilot_history;
    localparam NCOMB=208, NSYM=13, NV=NCOMB*NSYM;
    reg clk=0; always #5 clk=~clk;
    reg rst=1,start=0,raw_we=0,update=0,build=0;
    reg [3:0] symbol;
    reg signed [15:0] prior_drift;
    reg [7:0] addr=0,rd=0,ages;
    reg [35:0] raw,old;
    reg [63:0] rc,rs;
    wire done; wire [35:0] smooth; wire [138:0] features;
    kbnn_pilot_history u_dut (.clk(clk),.rst(rst),.start_symbol(start),.enable(1'b1),
        .symbol(symbol),.prior_drift(prior_drift),.raw_we(raw_we),.raw_addr(addr),
        .raw_data(raw),.pilot_update(update),.old_data(old),.build(build),
        .ages(ages),.rot_re(rc),.rot_im(rs),.done(done),.read_addr(rd),
        .smooth_data(smooth),.feature_addr(rd),.feature_data(features));
    reg [72:0] inputs[0:NV-1];
    reg [155:0] controls[0:NSYM-1];
    reg [35:0] expected_h[0:NV-1];
    reg [138:0] expected_f[0:NV-1];
    reg [1023:0] path;
    integer i,j,k,ncycles,peak=0,errors=0;
    initial begin
        if (!$value$plusargs("prefix=%s",path)) $fatal(1,"missing +prefix");
        $readmemh({path[($bits(path)-1):0],".history_in.hex"},inputs);
        $readmemh({path[($bits(path)-1):0],".history_ctrl.hex"},controls);
        $readmemh({path[($bits(path)-1):0],".history_smooth.hex"},expected_h);
        $readmemh({path[($bits(path)-1):0],".history_feat.hex"},expected_f);
        repeat(4) @(negedge clk);rst=0;
        for(i=0;i<NSYM;i=i+1) begin
            {symbol,prior_drift,ages,rc,rs}=controls[i];
            start=1;@(negedge clk);start=0;
            repeat(8) @(negedge clk);
            for(j=0;j<NCOMB;j=j+1) begin
                addr=j; {raw,old,update}=inputs[i*NCOMB+j]; raw_we=1;
                @(negedge clk);
            end
            raw_we=0;update=0;
            repeat(4) @(negedge clk);
            build=1;@(negedge clk);build=0;
            ncycles=0;
            while(!done && ncycles<10000) begin @(negedge clk);ncycles=ncycles+1; end
            if (!done) $fatal(1,"history build timeout");
            if(ncycles>peak)peak=ncycles;
            for(j=0;j<NCOMB;j=j+1) begin
                rd=j;repeat(3) @(negedge clk);k=i*NCOMB+j;
                if(smooth!==expected_h[k] || features!==expected_f[k]) begin
                    if(errors<8) $display("history mismatch sym=%0d comb=%0d H=%h/%h feat=%h/%h",symbol,j,smooth,expected_h[k],features,expected_f[k]);
                    errors=errors+1;
                end
            end
        end
        if(errors) $fatal(1,"history errors=%0d",errors);
        $display("PASS history %0d combs, max prepass %0d clocks",NV,peak);
        $finish;
    end
endmodule
