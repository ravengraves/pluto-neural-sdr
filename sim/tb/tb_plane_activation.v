// Exhaustive 1024-address parity and one-clock latency for each variant.
`timescale 1ns/1ps
module tb_plane_activation;
    reg clk=0;
    reg [9:0] addr=0;
    reg [1:0] mod_code=0;
    always #5 clk=~clk;
    wire signed [15:0] legacy, clip16_1, clip16_2, clip16_4, clip32_1, clip32_2, qtanh16, qtanh32;
    kbnn_plane_activation #(.MODE(0),.ROM_FILE("legacy16_s16.hex")) u_legacy(clk,addr,legacy,2'd0);
    kbnn_plane_activation #(.MODE(1),.INPUT_SHIFT(0),.OUTPUT_SHIFT(4)) u_clip16_1(clk,addr,clip16_1,2'd0);
    kbnn_plane_activation #(.MODE(1),.INPUT_SHIFT(1),.OUTPUT_SHIFT(4)) u_clip16_2(clk,addr,clip16_2,2'd0);
    kbnn_plane_activation #(.MODE(1),.INPUT_SHIFT(2),.OUTPUT_SHIFT(4)) u_clip16_4(clk,addr,clip16_4,2'd0);
    kbnn_plane_activation #(.MODE(1),.INPUT_SHIFT(0),.OUTPUT_SHIFT(5),.MIN_CODE(-8'sd77),.MAX_CODE(8'sd77)) u_clip32_1(clk,addr,clip32_1,2'd0);
    kbnn_plane_activation #(.MODE(1),.INPUT_SHIFT(1),.OUTPUT_SHIFT(5),.MIN_CODE(-8'sd77),.MAX_CODE(8'sd77)) u_clip32_2(clk,addr,clip32_2,2'd0);
    kbnn_plane_activation #(.MODE(2),.OUTPUT_SHIFT(4),.ROM_FILE("qtanh16_s8.hex")) u_qtanh16(clk,addr,qtanh16,2'd0);
    kbnn_plane_activation #(.MODE(2),.OUTPUT_SHIFT(5),.ROM_FILE("qtanh32_s8.hex")) u_qtanh32(clk,addr,qtanh32,2'd0);
    wire signed [15:0] multimod;
    kbnn_plane_activation #(.MODE(1),.PER_MOD_SHIFT(1)) u_multimod(clk,addr,multimod,mod_code);
    reg [15:0] r_legacy[0:1023],r_clip16_1[0:1023],r_clip16_2[0:1023],r_clip16_4[0:1023],
               r_clip32_1[0:1023],r_clip32_2[0:1023],r_qtanh16[0:1023],r_qtanh32[0:1023];
    integer i;
    initial begin
        $readmemh("legacy16_s16.hex",r_legacy);
        $readmemh("clip16_x1_s16.hex",r_clip16_1);
        $readmemh("clip16_x2_s16.hex",r_clip16_2);
        $readmemh("clip16_x4_s16.hex",r_clip16_4);
        $readmemh("clip32_x1_s16.hex",r_clip32_1);
        $readmemh("clip32_x2_s16.hex",r_clip32_2);
        $readmemh("qtanh16_s16.hex",r_qtanh16);
        $readmemh("qtanh32_s16.hex",r_qtanh32);
        for (i=0;i<1024;i=i+1) begin
            @(negedge clk); addr=i[9:0];
            @(posedge clk); #1;
            if (legacy!==r_legacy[i] || clip16_1!==r_clip16_1[i] ||
                clip16_2!==r_clip16_2[i] || clip16_4!==r_clip16_4[i] ||
                clip32_1!==r_clip32_1[i] || clip32_2!==r_clip32_2[i] ||
                qtanh16!==r_qtanh16[i] || qtanh32!==r_qtanh32[i])
                $fatal(1,"activation mismatch address %0d",i);
        end
        for (i=0;i<3072;i=i+1) begin
            @(negedge clk); addr=i[9:0]; mod_code=i[11:10];
            @(posedge clk); #1;
            if ((mod_code==0 && multimod!==r_clip16_2[addr]) ||
                (mod_code==1 && multimod!==r_clip16_4[addr]) ||
                (mod_code==2 && multimod!==r_clip16_1[addr]))
                $fatal(1,"multimod activation mismatch modulation %0d address %0d",mod_code,addr);
        end
        $display("PASS: 11264 activation outputs (8 configs + 3 modulation shifts x 1024 addresses)");
        $finish;
    end
endmodule
