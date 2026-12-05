// Streaming replay of the host-loadable soft demapper, including readback,
// bypass, incomplete loads, modulation mismatch and fully occupied clocks.
`timescale 1ns/1ps
module tb_neural_llr;
    reg clk=0, rst=1, en=0, we=0, re=0;
    reg [1:0] mod_code=0, bin=0;
    reg [15:0] addr=0;
    reg [31:0] data=0;
    reg [47:0] base=0;
    wire [35:0] result;
    wire [17:0] rd;
    wire valid,ready;
    wire [1:0] tag;
    kbnn_neural_llr dut(.clk(clk),.eng_rst(rst),.enable(en),.mod_code(mod_code),
        .weight_bin(bin),.baseline(base),.bus_we(we),.bus_re(re),.bus_addr(addr),
        .bus_data(data),.readback(rd),.read_valid(valid),.ready(ready),
        .loaded_mod(tag),.llr(result));
    always #5 clk=~clk;
    reg [17:0] image [0:1023];
    reg [35:0] expected;
    integer fp,fields,n,i,model;
    initial begin
        if (!$value$plusargs("MOD=%d",model)) $fatal;
        $readmemh("image.hex",image);
        fp=$fopen("tones.txt","r");
        if (!fp) $fatal;
        @(negedge clk); rst=0; we=1; addr='h6400; data=model;
        @(negedge clk); if (ready) $fatal;
        for (i=0;i<1024;i=i+1) begin
            we=1; addr='h6000+i; data=image[i]; @(negedge clk);
            // AXI host transactions have idle gaps, unlike streamed tones.
            we=0; repeat (3) @(negedge clk);
        end
        we=1; addr='h6400; data=model; @(negedge clk); we=0;
        if (!ready || tag!=model) $fatal;
        for (i=0;i<1024;i=i+1) begin
            addr='h6000+i; re=1; @(negedge clk);
            if (!valid || rd!==image[i]) $fatal(1,"readback at %d",i);
        end
        re=0; n=0;
        while (!$feof(fp)) begin
            fields=$fscanf(fp,"%d %d %d %h %h\n",en,mod_code,bin,base,expected);
            if (fields==5) begin
                @(negedge clk);
                if (result!==expected) $fatal(1,"tone %d: %h != %h",n,result,expected);
                n=n+1;
            end else if (!$feof(fp)) $fatal;
        end
        if (n<1024) $fatal;
        $display("PASS neural_llr modulation=%d tones=%d",model,n);
        $finish;
    end
endmodule
