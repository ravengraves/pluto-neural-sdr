// End-to-end symbol-zero grid -> adjacent-pair detector. Sweep within realistic
// integer headroom, including complex rotation, sign reversal, and bit damage.
`timescale 1ns/1ps
module tb_bootstrap;
    reg clk=0, rst=1, go=0, frame_begin=0, rd=0, lost=0, local_ue=1;
    always #5 clk=~clk;
    reg [43:0] body; reg [7:0] tx_source=0; wire [7:0] rx_source; reg listen_peers=0;
    reg [9:0] k=0;
    reg [31:0] y; reg [7:0] allowed_band=8'h18;
    wire [9:0] w_k;
    wire signed [15:0] w_re,w_im;
    wire we,done,init_busy,accepted,changed,usable;
    wire [31:0] profile;
    wire [23:0] status;
    reg [31:0] sym [0:1023];
    kbnn_tx_grid tx(.clk(clk),.rst(rst),.sym_go(go),.frame_sym0(1'b1),.flush_bits(1'b0),
        .bootstrap(1'b1),.boot_body(body),.boot_source(tx_source),.sym_l(0),.slot(0),.mod(2'd2),.re_mask({104{1'b1}}),
        .band(8'h01),.rs(1'b0),.busy(),.sym_done(),.word_req(),.word_valid(1'b0),.word_data(0),
        .grid_we(we),.grid_k(w_k),.grid_re(w_re),.grid_im(w_im),.grid_done(done),.ring_bits(),
        .init_busy(init_busy),.init_sel());
    always @(posedge clk) if (we) sym[w_k]<={w_re,w_im};
    kbnn_boot_rx rx(.clk(clk),.rst(rst),.lost(lost),.local_ue(local_ue),.listen_peers(listen_peers),.source(rx_source),.allowed_band(allowed_band),.frame_begin(frame_begin),
        .sync_symbol(1'b1),.rd_en(rd),.rd_k(k),.rd_data(y),.profile(profile),.status(status),
        .accepted(accepted),.changed(changed),.usable(usable));

    reg [31:0] cfg;
    integer accept_total=0,reject_total=0,checked=0;
    task send_header(input [3:0] gid,input [1:0] phase,input peer_ue,input badbit,
                     input expect_valid,input expect_usable,input integer rot);
        integer i,t,sr,si,yr,yi;
        reg [31:0] q;
        begin
            body={5'b10110,peer_ue,gid,cfg,phase};
            @(negedge clk); go=1; @(negedge clk); go=0;
            wait(done); @(negedge clk); frame_begin=1; @(negedge clk); frame_begin=0;
            for(i=-52;i<=70;i=i+1) if(i!=0) begin
                // The RAM used by the real receiver provides data one edge
                // after rd_k is presented. Its read port is stalled in gaps.
                rd=1; k=i; q=sym[k];
                sr=$signed(q[31:16]); si=$signed(q[15:0]);
                if(rot==0) begin yr=sr/2-si/4; yi=si/2+sr/4; end
                else begin yr=-si/2+sr/8; yi=sr/2+si/8; end
                if(badbit && i==(tx_source!=0 ? 45 : 13)) begin yr=-yr; yi=-yi; end
                t=(i*i*213)%101-50; yr=yr+t; yi=yi-t;
                @(posedge clk); #1; y={yr[15:0],yi[15:0]};
                @(negedge clk);
            end
            rd=0; repeat(4) @(negedge clk);
            if(expect_valid && peer_ue!=local_ue) accept_total=accept_total+1;
            if(!expect_valid) reject_total=reject_total+1;
            if(expect_valid && rx_source!==tx_source) $fatal(1,"source %02x expected %02x",rx_source,tx_source);
            if (status[15:8]!==accept_total[7:0] || status[23:16]!==reject_total[7:0] ||
                usable!==expect_usable) $fatal(1,"counts/usable got=%h %b expected=%0d %0d %b",status,usable,accept_total,reject_total,expect_usable);
            if(expect_valid && (profile!==cfg || status[7:0]!=={peer_ue,gid,phase,1'b1}))
                $fatal(1,"profile/sequence %h %h",profile,status);
            checked=checked+1;
        end
    endtask
    initial begin
        repeat(3) @(negedge clk); rst=0; wait(!init_busy); repeat(3) @(negedge clk);
        cfg={5'd15,3'd2,8'h18,1'b1,2'd2,5'd6,6'd20,2'd2};
        // UE acquisition halfway through a group, then a complete group.
        send_header(13,2,0,0,1,0,0); send_header(13,3,0,0,1,0,1);
        send_header(14,0,0,0,1,1,0); send_header(14,1,0,0,1,1,1);
        send_header(14,2,0,0,1,1,0); send_header(14,3,0,0,1,1,1);
        // A CRC failure breaks the chain; another group's indistinguishable
        // phase also cannot reuse stale combining memory.
        send_header(15,0,0,0,1,1,0); send_header(15,1,0,1,0,0,1);
        send_header(15,2,0,0,1,0,0); send_header(0,0,0,0,1,1,1);
        send_header(1,1,0,0,1,0,0); send_header(1,0,1,0,0,0,1);
        lost=1; @(negedge clk); lost=0; if(status[0]) $fatal(1,"stale header");
        allowed_band=8'hff;
        send_header(1,0,0,0,0,0,1); if (status[0]) $fatal(1,"subset is not an exact match");
        allowed_band=8'h08;
        send_header(1,0,0,0,0,0,1); if(status[0]) $fatal(1,"disallowed advertised band");
        cfg[23:16]=8'h08;
        send_header(2,0,0,0,1,1,0);
        allowed_band=8'h10; repeat(2) @(negedge clk); if(status[0] || usable) $fatal(1,"local permission revocation");
        // NR accepts the UE's own repeat group and phase.
        local_ue=0; cfg[1:0]=1; cfg[14:13]=1; cfg[23:16]=8'hff;
        send_header(3,0,1,0,1,1,1); send_header(3,1,1,0,1,1,0);
        cfg[7:2]=2; send_header(4,0,1,0,0,0,1);
        local_ue=1; listen_peers=1; allowed_band=8'hff;
        lost=1; @(negedge clk); lost=0;
        cfg[7:2]=20; tx_source=39;
        send_header(2,0,1,0,0,0,1); // Peer alone cannot acquire the lead lease.
        tx_source=8; send_header(2,0,0,0,1,1,0);
        tx_source=39; send_header(2,1,1,0,1,0,1); // Same group, another sender.
        send_header(3,0,1,0,1,1,1); send_header(3,1,1,0,1,1,1);
        send_header(4,0,1,1,0,0,0); // Damage to the added address is covered by CRC.
        tx_source=40; send_header(4,0,1,0,1,1,0);
        tx_source=39; send_header(4,1,1,0,1,0,0);
        cfg[1:0]=2; send_header(4,0,1,0,0,0,0); // Wrong peer profile leaves lead profile intact.
        if (profile[1:0]!=1 || !status[0]) $fatal(1,"peer altered control profile");
        $display("PASS bootstrap %0d headers accepted=%0d rejected=%0d",checked,accept_total,reject_total);
        $finish;
    end
endmodule
