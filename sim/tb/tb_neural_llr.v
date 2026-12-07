// Streaming replay of the host-loadable soft demapper, including legacy
// loading, independent resident slots, readback, and back-to-back changes.
`timescale 1ns/1ps
module tb_neural_llr;
    reg clk=0, rst=1, en=0, we=0, re=0;
    reg [1:0] mod_code=0, bin=0;
    reg [15:0] addr=0;
    reg [31:0] data=0;
    reg [47:0] base=0;
    wire [35:0] result;
    wire [17:0] rd;
    wire valid;
    wire [3:0] status;
    kbnn_neural_llr dut(.clk(clk),.eng_rst(rst),.enable(en),.mod_code(mod_code),
        .weight_bin(bin),.baseline(base),.bus_we(we),.bus_re(re),.bus_addr(addr),
        .bus_data(data),.readback(rd),.read_valid(valid),.status(status),.llr(result));
    always #5 clk=~clk;
    reg [17:0] image [0:3071];
    reg [35:0] expected;

    task write_word(input [15:0] a, input [31:0] v);
        begin
            addr=a; data=v; we=1; @(negedge clk); we=0;
        end
    endtask
    task load_slot(input integer m, input integer resident);
        integer i, start;
        begin
            start=resident ? 'h7000+1024*m : 'h6000;
            for (i=0;i<1024;i=i+1) begin
                write_word(start+i, image[1024*m+i]);
                if (i%64==0) repeat (3) @(negedge clk);
            end
            write_word('h6400,m);
        end
    endtask
    task read_slot(input integer m, input integer resident);
        integer i, start;
        begin
            start=resident ? 'h7000+1024*m : 'h6000;
            for (i=0;i<1024;i=i+1) begin
                addr=start+i; re=1; @(negedge clk);
                if (!valid || rd!==image[1024*m+i]) $fatal(1,"slot %d readback at %d",m,i);
            end
            re=0;
        end
    endtask
    task check_status(input [3:0] value);
        if (status!==value) $fatal(1,"status %h expected %h",status,value);
    endtask

    string vectors;
    integer fp,fields,n,i,model;
    initial begin
        if (!$value$plusargs("MOD=%d",model)) $fatal;
        $readmemh("images.hex",image);
        if (!$value$plusargs("VECTORS=%s",vectors)) vectors="tones.txt";
        fp=$fopen(vectors,"r");
        if (!fp) $fatal;
        @(negedge clk); rst=0;
        check_status(6);
        if ($test$plusargs("BANKED")) begin
            for (i=0;i<3;i=i+1) begin
                load_slot(i,1); check_status(8 | ((2<<i)-1));
            end
            for (i=0;i<3;i=i+1) read_slot(i,1);
            // An out-of-order row and commit must invalidate only this slot.
            write_word('h7400,0); write_word('h7402,0); write_word('h6400,1);
            check_status(13);
            en=1; mod_code=1; bin=1; base=48'h407f80101042;
            @(negedge clk);
            if (result!=={6'd31,6'd31,6'd32,6'd16,6'd16,6'd31}) $fatal(1,"unready slot fallback");
            write_word('h7800,0); check_status(13); // writes inhibited while enabled
            en=0; load_slot(1,1); check_status(15);
            read_slot(0,1); read_slot(2,1);
        end else begin
            write_word('h6400,model); if (status[0]) $fatal;
            load_slot(model,0); check_status(1|(model<<1));
            read_slot(model,0);
        end
        n=0;
        while (!$feof(fp)) begin
            fields=$fscanf(fp,"%d %d %d %h %h\n",en,mod_code,bin,base,expected);
            if (fields==5) begin
                @(negedge clk);
                if (result!==expected) $fatal(1,"tone %d: %h != %h",n,result,expected);
                n=n+1;
            end else if (!$feof(fp)) $fatal;
        end
        if (n<1024) $fatal;
        if ($test$plusargs("BANKED")) begin
            en=0; load_slot(1,0); check_status(3); read_slot(1,0);
            load_slot(2,1); check_status(12);
            rst=1; @(negedge clk); check_status(6);
        end
        $display("PASS neural_llr modulation=%d resident=%d tones=%d",model,$test$plusargs("BANKED"),n);
        $finish;
    end
endmodule
