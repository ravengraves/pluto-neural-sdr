// Captured FFT-symbol replay. Seed the first recorded raw table (the sync
// training symbol itself is absent from HDF5), then run all 13 data symbols.
`timescale 1ns/1ps
module tb_rich_equalizer;
    reg clk=0;always #5 clk=~clk;
    reg rst=1,start=0;
    reg [3:0] symbol=1;
    wire ren;wire [9:0] rk;reg [31:0] rd;
    reg [31:0] fft[0:13*624-1];
    reg [47:0] want[0:13*572-1];
    reg [72:0] tables[0:13*208-1];
    reg [138:0] feat[0:13*208-1];
    reg [31:0] cfg[0:2];
    integer offset;
    always @(posedge clk) if(ren) begin
        if(rk>=712) rd<=fft[offset+rk-712];
        else rd<=fft[offset+rk+311];
    end
    wire done,v,pilot;wire [15:0] u,w;
    wire signed [15:0] re,im,drift;
    wire [138:0] hist;
    kbnn_chan_eq #(.HISTORY(1)) dut (.clk(clk),.rst(rst),.rd_en(ren),.rd_k(rk),.rd_data(rd),.start(start),
        .sym_l(symbol),.band(8'hff),.rs(1'b0),.slot(8'd0),.sigma2(cfg[0]),.w_scale(cfg[1][15:0]),
        .table_reset(1'b0),.busy(),.done(done),.out_valid(v),.out_u(u),.out_is_pilot(pilot),
        .out_re(re),.out_im(im),.out_w(w),.out_h_re(),.out_h_im(),.cpe_angle(),
        .ext_raddr(8'd0),.ext_rdata(),.drift_o(drift),.table_filled(),.noise_acc(),.sig_acc(),.noise_valid(),
        .history_enable(1'b1),.history_features(hist));
    // The complete equalizer->runtime model receives the exact same data.
    reg [1:0] mod_code;
    reg enable=0,bus_we=0;
    reg [15:0] bus_addr=0;
    reg [31:0] bus_data=0;
    wire rich_v,rich_mask,rich_drained,rich_overflow;
    wire [35:0] rich_llr;wire [2:0] resident;
    reg [15:0] prev_w=0;
    always @(posedge clk) if(v) prev_w<=w;
    wire signed [16:0] dw=u==0 ? 17'sd0 : $signed({1'b0,w})-$signed({1'b0,prev_w});
    kbnn_rich_demod rich (.clk(clk),.rst(rst),.eng_rst(rst),.enable(enable),.mod_code(mod_code),
        .in_valid(v&&!pilot),.in_mask(1'b1),.eq_re(re),.eq_im(im),.weight(w),
        .delta_re(hist[138:120]),.delta_im(hist[119:101]),
        .neighbor_delta_re(hist[100:82]),.neighbor_delta_im(hist[81:63]),
        .spatial_re(hist[62:44]),.spatial_im(hist[43:25]),
        .rho_re(hist[24:14]),.rho_im(hist[13:3]),.age(hist[2:1]),.history_valid(hist[0]),.drift(drift),
        .left_weight_delta(dw),.out_valid(rich_v),.out_mask(rich_mask),.llr(rich_llr),
        .drained(rich_drained),.overflow(rich_overflow),.resident(resident),
        .bus_we(bus_we),.bus_re(1'b0),.bus_addr(bus_addr),.bus_data(bus_data),.read_valid(),.readback());
    reg [35:0] want_llr[0:13*572-1];
    reg [32:0] want_drift_dw[0:13*572-1];
    reg [101:0] want_ctx[0:13*572-1];
    integer ctx_errors=0;
    reg [31:0] program_mem[0:463];
    integer rich_count=0,rl_errors=0,mod_arg,words,cycle=0,first_out,last_out,max_span=0,max_total=0;
    integer symbol_start_cycles[0:12];
    always @(negedge clk) begin
        cycle=cycle+1;
        if(rich_v) begin
            if(rich_llr!==want_llr[rich_count] || !rich_mask) begin
                if(rl_errors<8)$display("LLR mismatch tone %0d got %h expected %h",rich_count,rich_llr,want_llr[rich_count]);
                rl_errors=rl_errors+1;
            end
            if(rich_count%572==0) first_out=cycle;
            if(rich_count%572==571) begin
                last_out=cycle;
                if(last_out-first_out>max_span)max_span=last_out-first_out;
                if(last_out-symbol_start_cycles[rich_count/572]>max_total)
                    max_total=last_out-symbol_start_cycles[rich_count/572];
            end
            rich_count=rich_count+1;
        end
    end
    reg [1023:0] path;
    integer i,j,k,ncycles,nout=0,errors=0,peak=0;
    initial begin
        if (!$value$plusargs("prefix=%s",path)) $fatal(1,"missing +prefix");
        $readmemh({path,".fft.hex"},fft);
        $readmemh({path,".eq.hex"},want);
        $readmemh({path,".history_in.hex"},tables);
        $readmemh({path,".history_feat.hex"},feat);
        $readmemh({path,".params.hex"},cfg);
        if(!$value$plusargs("mod=%d",mod_arg))$fatal(1,"missing +mod");
        mod_code=mod_arg;words=176+128*mod_arg;
        $readmemh({path,".program.hex"},program_mem,0,words-1);
        $readmemh({path,".llr.hex"},want_llr);
        $readmemh({path,".driftdw.hex"},want_drift_dw);
        $readmemh({path,".ctx.hex"},want_ctx);
        repeat(4)@(negedge clk);rst=0;
        for(j=0;j<words;j=j+1)begin
            bus_we=1;bus_addr=16'ha000+(mod_arg<<10)+j;bus_data=program_mem[j];
            @(negedge clk);
        end
        bus_addr=16'hac00;bus_data=mod_arg;@(negedge clk);bus_we=0;
        if(!resident[mod_arg])$fatal(1,"model upload failed");
        enable=1;
        // The first recorded data symbol has already updated one pilot class.
        // Replaying it with the same old estimates does not update drift until
        // symbol 5, and these entries are ineligible for history before then.
        dut.drift=cfg[2][15:0];dut.table_fill=4;
        for(j=0;j<208;j=j+1) begin
            dut.hram[j]=tables[j][72:37];
            dut.hist.u_history.raw_ram[j]=tables[j][72:37];
        end
        for(i=0;i<13;i=i+1) begin
            symbol=i+1;offset=i*624;symbol_start_cycles[i]=cycle;start=1;@(negedge clk);start=0;
            ncycles=0;
            while(!done && ncycles<12000) begin
                @(negedge clk);ncycles=ncycles+1;
                if(v && !pilot) begin
                    if({6'd0,rich.ci,6'd0,rich.cq}!==want_ctx[nout]) begin
                        if(ctx_errors<8)$display("CTX mismatch tone=%0d got %h expected %h diff=%h",nout,{6'd0,rich.ci,6'd0,rich.cq},want_ctx[nout],{6'd0,rich.ci,6'd0,rich.cq}^want_ctx[nout]);
                        ctx_errors=ctx_errors+1;
                    end
                    k=i*208+u/3;
                    if({re,im,w}!==want[nout] || hist!==feat[k] || {drift,dw}!==want_drift_dw[nout]) begin
                        if(errors<8)$display("eq mismatch l=%0d u=%0d out=%h/%h hist=%h/%h drift/dw=%h/%h",symbol,u,{re,im,w},want[nout],hist,feat[k],{drift,dw},want_drift_dw[nout]);
                        errors=errors+1;
                    end
                    nout=nout+1;
                end
            end
            if(!done)$fatal(1,"CE timeout");
            if(ncycles>peak)peak=ncycles;
            // Actual OFDM symbol period is 14,270 clocks at 100 MHz.
            repeat(14270-ncycles-1)@(negedge clk);
        end
        wait(rich_drained);repeat(2)@(negedge clk);
        if(ctx_errors)$fatal(1,"context errors=%0d",ctx_errors);
        if(rl_errors || rich_count!=13*572 || rich_overflow)$fatal(1,"rich mismatch=%0d count=%0d overflow=%b",rl_errors,rich_count,rich_overflow);
        $display("PASS captured rich LLRs %0d tones, max symbol output span %0d clocks, CE-start to final LLR %0d clocks",rich_count,max_span,max_total);
        if(errors || nout!=13*572)$fatal(1,"CE mismatches=%0d count=%0d",errors,nout);
        $display("PASS captured equalizer %0d data tones, max %0d clocks per symbol",nout,peak);$finish;
    end
endmodule
