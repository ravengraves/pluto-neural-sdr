`timescale 1ns/1ps
module tb_cell_align;
    reg clk=0, rst=1, enable=0, addressed=0, in_valid=0, out_ready=0;
    reg [7:0] in_data=0;
    wire in_ready, out_valid;
    wire [7:0] out_data;
    kbnn_cell_align dut(.clk(clk), .rst(rst), .enable(enable), .addressed(addressed),
        .in_valid(in_valid), .in_data(in_data), .in_ready(in_ready),
        .out_valid(out_valid), .out_data(out_data), .out_ready(out_ready));
    always #5 clk=~clk;
    integer cycle=0, produced=0, consumed=0, expected=0;
    reg [7:0] wanted [0:511];
    always @(posedge clk) if (!rst && out_valid && out_ready) begin
        if (consumed>=expected || out_data!==wanted[consumed])
            $fatal(1,"byte %0d was %02x, expected %02x", consumed, out_data, wanted[consumed]);
        consumed=consumed+1;
    end
    always @(negedge clk) begin
        cycle=cycle+1;
        out_ready=(cycle%7!=0 && cycle%5!=0);
    end
    task send(input [7:0] value, input integer deliver);
        begin
            if (deliver) begin wanted[expected]=value; expected=expected+1; end
            @(negedge clk);
            in_valid=1; in_data=value;
            @(posedge clk); while(!in_ready) @(posedge clk);
            @(negedge clk); in_valid=0;
            produced=produced+1;
            if (produced%4==0) repeat(2) @(negedge clk);
        end
    endtask
    task cell_bytes(input integer tag);
        integer i;
        begin
            send("K",1); send("U",1); send("D",1); send(addressed?"2":"1",1);
            for(i=0;i<74;i=i+1) send(tag+i,1);
        end
    endtask
    task flush;
        begin
            @(negedge clk); rst=1;
            repeat(2) @(negedge clk); rst=0;
        end
    endtask
    integer k;
    initial begin
        flush();
        send(8'h00,1); send("K",1); send(8'hff,1);  // Raw DMA bypass.
        @(negedge clk); enable=1;
        for(k=0;k<2;k=k+1) begin
            addressed=k;
            send("K",0); send("U",0); flush(); send("D",0); send(addressed?"2":"1",0);
            send("K",0); send("U",0); send("D",0); send(addressed?"1":"2",0);
            send("K",0);  // Overlapping partial prefix before a correct cell.
            cell_bytes(17); cell_bytes(201);
            if (consumed!=expected) $fatal(1,"incomplete output");
        end
        $display("PASS tb_cell_align: %0d bytes, KUD1/KUD2, reset, stalls and raw bypass",consumed);
        $finish;
    end
    initial begin #100000; $fatal(1,"timeout"); end
endmodule
