// Run from the directory containing rich_demod_vectors.py's generated files.
`timescale 1ns/1ps
module tb_rich_demod;
    reg clk=0; always #5 clk=~clk;
    reg rst=1,eng_rst=1,enable=0,in_valid=0,in_mask=0,bus_we=0,bus_re=0;
    reg [1:0] mod_code=0,age;
    reg signed [15:0] eq_re,eq_im,drift;
    reg [15:0] weight,bus_addr=0;
    reg signed [18:0] delta_re,delta_im,neighbor_delta_re,neighbor_delta_im,spatial_re,spatial_im;
    reg history_valid;
    reg signed [10:0] rho_re,rho_im;
    reg signed [16:0] left_weight_delta;
    reg [31:0] bus_data=0;
    wire [35:0] llr; wire [2:0] resident;
    wire out_mask,out_valid,drained,overflow,read_valid; wire [31:0] readback;
    kbnn_rich_demod dut(.*);
    task write_word(input [15:0] addr,input [31:0] val);
        begin
            @(negedge clk); bus_addr=addr; bus_data=val; bus_we=1;
            @(posedge clk); #1; bus_we=0;
        end
    endtask
    task check_word(input [15:0] addr,input [31:0] val);
        begin
            @(negedge clk); bus_addr=addr; bus_re=1;
            @(posedge clk); #1;
            if (!read_valid || readback!==val) $fatal(1,"read %h = %h expected %h",addr,readback,val);
            bus_re=0;
        end
    endtask
    reg [31:0] image [0:463];
    reg [35:0] expected [0:13*572-1];
    reg masks [0:13*572-1];
    reg [31:0] relocated[0:463];
    integer symbols=1;
    integer n,m,seen,cycles=0,first_cycle,last_cycle,fd,rc,words;
    always @(posedge clk) begin
        cycles<=cycles+1;
        if(out_valid) begin
            if(llr!==expected[seen] || out_mask!==masks[seen])
                $fatal(1,"mod%0d tone %0d got %09x mask %d expected %09x mask %d",m,seen,llr,out_mask,expected[seen],masks[seen]);
            if(seen==0) first_cycle<=cycles;
            last_cycle<=cycles; seen<=seen+1;
        end
        if(cycles>symbols*60000) $fatal(1,"timeout");
    end
    initial begin
        if ($value$plusargs("symbols=%d",symbols) && (symbols<1 || symbols>13)) $fatal(1,"invalid symbol count");
        repeat(4) @(negedge clk); rst=0; eng_rst=0;
        check_word(16'hac01,32'h52424431);
        write_word(16'ha000,0); write_word(16'hac00,0);
        if(resident!=0) $fatal(1,"malformed upload committed");
        for(m=0;m<3;m=m+1) begin
            words=176+128*m;
            $readmemh($sformatf("program%0d.hex",m),image,0,words-1);
            // Swap the two instruction regions in bank 1. Inference must
            // follow the uploaded W_BASE descriptors in both layers.
            if(m==1) begin
                for(n=0;n<32;n=n+1) relocated[words-32+n]=image[16+n];
                for(n=16;n<words-32;n=n+1) relocated[n]=image[n+32];
                for(n=16;n<words;n=n+1) image[n]=relocated[n];
                image[5][31:16]=16;
                image[9][31:16]=0;
            end
            for(n=0;n<words;n=n+1) write_word(16'ha000+(m<<10)+n,image[n]);
            for(n=0;n<words;n=n+1) check_word(16'ha000+(m<<10)+n,image[n]);
            write_word(16'hac00,m);
        end
        if(resident!==7) $fatal(1,"incomplete upload %d",resident);
        @(negedge clk); rst=1; @(negedge clk); rst=0;
        if(resident!==7) $fatal(1,"session reset lost model");
        enable=1;
        for(m=0;m<3;m=m+1) begin
            mod_code=m; seen=0; fd=$fopen($sformatf("input%0d.txt",m),"r");
            for(n=0;n<572*symbols;n=n+1) begin
                if (n!=0 && n%572==0) begin
                    @(negedge clk); in_valid=0; repeat(14270-573) @(negedge clk);
                end
                @(negedge clk);
                rc=$fscanf(fd,"%d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %h",
                    eq_re,eq_im,weight,delta_re,delta_im,neighbor_delta_re,neighbor_delta_im,
                    age,history_valid,drift,spatial_re,spatial_im,rho_re,rho_im,left_weight_delta,
                    in_mask,expected[n]);
                if(rc!=17) $fatal(1,"bad fixture");
                masks[n]=in_mask; in_valid=1;
            end
            @(negedge clk); in_valid=0; wait(drained); @(negedge clk);
            if(seen!=572*symbols || overflow) $fatal(1,"lost tone(s) %d",seen);
            $display("mod%0d: %0d tones matched, %0d clocks between first and last output",m,seen,last_cycle-first_cycle);
            $fclose(fd);
        end
        $finish;
    end
endmodule
