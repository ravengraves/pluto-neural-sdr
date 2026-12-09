// Streaming RBD1 soft demapper. Model memories survive a receive-session reset.
// A tone issues four context rows followed by two signed bitplane rows per
// axis/pair. Four 64-bit lanes share the activation and popcount pipeline.
`timescale 1ns/1ps
module kbnn_rich_features (
    input wire [1:0] mod_code,
    input wire signed [7:0] qi, qq,
    input wire [15:0] weight,
    input wire signed [18:0] delta_re, delta_im, neighbor_delta_re, neighbor_delta_im,
    input wire [1:0] age, input wire history_valid, input wire signed [15:0] drift,
    input wire signed [18:0] spatial_re, spatial_im,
    input wire signed [10:0] rho_re, rho_im, input wire signed [16:0] left_weight_delta,
    output reg [44:0] context_i, context_q, output reg [47:0] skip_i, skip_q,
    output reg [1:0] bin_idx
);
    wire [7:0] abs_i = qi[7] ? -qi : qi;
    wire [7:0] abs_q = qq[7] ? -qq : qq;
    wire same_sign = qi[7] == qq[7];
    `include "kbnn_rich_features.vh"
endmodule

module kbnn_rich_demod (
    input wire clk, rst, eng_rst, enable, input wire [1:0] mod_code,
    input wire in_valid, in_mask, input wire signed [15:0] eq_re, eq_im,
    input wire [15:0] weight,
    input wire signed [18:0] delta_re, delta_im, neighbor_delta_re, neighbor_delta_im,
    input wire [1:0] age, input wire history_valid, input wire signed [15:0] drift,
    input wire signed [18:0] spatial_re, spatial_im,
    input wire signed [10:0] rho_re, rho_im, input wire signed [16:0] left_weight_delta,
    output reg out_valid, out_mask, output reg [35:0] llr,
    output wire drained, output reg overflow, output reg [2:0] resident,
    input wire bus_we, bus_re, input wire [15:0] bus_addr, input wire [31:0] bus_data,
    output reg read_valid, output wire [31:0] readback
);
    function signed [7:0] quantize(input signed [15:0] x);
        reg signed [16:0] rounded;
        begin
            rounded = ($signed({x[15],x}) + 17'sd64) >>> 7;
            quantize = rounded > 127 ? 8'sd127 : rounded < -128 ? -8'sd128 : rounded[7:0];
        end
    endfunction
    wire signed [7:0] qi = quantize(eq_re), qq = quantize(eq_im);
    wire [44:0] ci;
    wire [44:0] cq={ci[44:15],1'b1,ci[13:10],ci[4:0],ci[9:5]};
    wire [1:0] wb;
    kbnn_rich_features u_encode (
        .mod_code(mod_code),.qi(qi),.qq(qq),.weight(weight),.delta_re(delta_re),.delta_im(delta_im),
        .neighbor_delta_re(neighbor_delta_re),.neighbor_delta_im(neighbor_delta_im),.age(age),
        .history_valid(history_valid),.drift(drift),.spatial_re(spatial_re),.spatial_im(spatial_im),
        .rho_re(rho_re),.rho_im(rho_im),.left_weight_delta(left_weight_delta),
        .context_i(ci),.context_q(),.bin_idx(wb),.skip_i(),.skip_q());
    // I and Q use identical magnitude cuts. Swap the two five-bit groups and
    // set the Q axis tag when the FIFO entry is issued.
    localparam FW = 1+2+2+16+45;
    (* ram_style="block" *) reg [FW-1:0] fifo [0:1023];
    reg [FW-1:0] front;
    reg [10:0] wp, rp;
    reg front_valid, active;
    reg [4:0] step;
    reg [1:0] cur_mod, cur_bin;
    reg cur_mask;
    reg [44:0] feat_i;
    wire [44:0] feat_q={feat_i[44:15],1'b1,feat_i[13:10],feat_i[4:0],feat_i[9:5]};
    reg signed [7:0] cur_i, cur_q;
    wire full = wp == {~rp[10],rp[9:0]};
    wire empty = wp == rp;
    wire [4:0] q_begin = 5'd8+{2'b0,cur_mod,1'b0};
    wire [4:0] last_step = q_begin + {2'b0,cur_mod,1'b0} + 1'b1;
    wire take = front_valid && (!active || step == last_step);
    wire fetch = (!front_valid || take) && !empty;
    wire accept = in_valid && enable && mod_code != 3 && resident[mod_code];
    always @(posedge clk) begin
        if (accept && !full) fifo[wp[9:0]] <= {in_mask,mod_code,wb,qi,qq,ci};
        if (fetch) front <= fifo[rp[9:0]];
    end
    wire [44:0] fci;
    wire [1:0] fmod, fbin;
    wire fmask;
    wire signed [7:0] fi,fq;
    assign {fmask,fmod,fbin,fi,fq,fci}=front;
    always @(posedge clk) begin
        if (rst || eng_rst) begin
            wp<=0; rp<=0; front_valid<=0; active<=0; overflow<=0; step<=0;
        end else begin
            if (accept && full) overflow<=1;
            if (accept && !full) wp<=wp+1'b1;
            if (fetch) rp<=rp+1'b1;
            if (take || fetch) front_valid<=fetch;
            if (active) begin
                step<=step+1'b1;
                if (step == last_step) active<=0;
            end
            if (take) begin
                step<=0; active<=1; cur_mod<=fmod; cur_bin<=fbin; cur_mask<=fmask;
                cur_i<=fi; cur_q<=fq; feat_i<=fci;
            end
        end
    end
    wire [47:0] skip_i,skip_q;
    kbnn_rich_features u_skip (.mod_code(cur_mod),.qi(cur_i),.qq(cur_q),
        .weight(16'd0),.delta_re(19'd0),.delta_im(19'd0),.neighbor_delta_re(19'd0),
        .neighbor_delta_im(19'd0),.age(2'd0),.history_valid(1'b0),.drift(16'd0),
        .spatial_re(19'd0),.spatial_im(19'd0),.rho_re(11'd0),.rho_im(11'd0),
        .left_weight_delta(17'd0),.skip_i(skip_i),.skip_q(skip_q),.context_i(),.context_q(),.bin_idx());

    // Model bank and two descriptors. The fixed issue schedule specializes the
    // validated descriptor pair. Concurrent software uploads are excluded.
    `include "kbnn_rich_header.vh"
    wire [1:0] slot=bus_addr[11:10];
    wire window=bus_addr[15:12]==4'ha && slot!=3;
    wire idle=!enable && drained;
    wire wr=bus_we && idle && window;
    wire [9:0] offset=bus_addr[9:0];
    wire [5:0] row_index=offset[9:4];
    wire [3:0] col=offset[3:0];
    wire header=row_index==0;
    wire [9:0] word_count=10'd176+{1'b0,slot,7'd0};
    reg [9:0] next_offset;
    reg [1:0] writing;
    reg valid_upload;
    reg [4:0] ctx_base[0:2], head_base[0:2];
    wire descriptor_base = header && (col==5 || col==9);
    wire [31:0] expected_header = header_word(slot,col);
    wire [5:0] head_rows={1'b0,slot,3'b0}+6'd8;
    wire [5:0] base_limit=col==5 ? head_rows : 6'd2;
    wire descriptor_ok=bus_data[15:0]==expected_header[15:0] && bus_data[31:16]<=base_limit;
    wire payload_ok=header ? (descriptor_base ? descriptor_ok : bus_data==expected_header) :
                    col<=8 || bus_data==0;
    always @(posedge clk) if (wr && descriptor_base) begin
        if (col==5) ctx_base[slot]<=bus_data[20:16];
        else head_base[slot]<=bus_data[20:16];
    end
    wire [31:0] loaded_header = descriptor_base ?
        {11'd0,(col==5 ? ctx_base[slot] : head_base[slot]),expected_header[15:0]} : expected_header;
    always @(posedge clk) begin
        if (eng_rst) begin
            next_offset<=0; writing<=3; resident<=0; valid_upload<=0;
        end else if (wr) begin
            resident[slot]<=0;
            if (offset==0) begin writing<=slot; next_offset<=1; valid_upload<=payload_ok; end
            else begin
                valid_upload<=valid_upload && slot==writing && offset==next_offset && offset<word_count && payload_ok;
                next_offset<=offset+1'b1;
            end
        end else if (idle && bus_we && bus_addr==16'hac00) begin
            if (valid_upload && bus_data=={30'd0,writing} && next_offset==10'd176+{1'b0,writing,7'd0})
                resident[writing]<=1;
            valid_upload<=0;
        end
    end
    wire is_ctx=step<4;
    wire head_q=step>=q_begin;
    wire axis_q=is_ctx ? step[1] : head_q;
    wire [4:0] head_step=head_q ? step-q_begin : step-5'd6;
    wire [1:0] pair_idx=head_step[2:1];
    wire issue=active && (is_ctx || (step>=6 && pair_idx<=cur_mod));
    wire [4:0] row=is_ctx ? ctx_base[cur_mod]+step[0] : head_base[cur_mod]+{pair_idx,cur_bin,head_step[0]};
    wire [6:0] ram_addr=idle ? {slot,row_index[4:0]-5'd1} : {cur_mod,row};
    reg [7:0] hidden_i,hidden_q;
    reg [55:0] operand;
    always @(posedge clk)
        operand<= is_ctx ? {11'd0,axis_q ? feat_q : feat_i} :
                           (axis_q ? {hidden_q,skip_q} : {hidden_i,skip_i});
    wire [287:0] ram_q;
    genvar c;
    generate for(c=0;c<9;c=c+1) begin: cols
        (* ram_style="block" *) reg [31:0] mem [0:95];
        reg [31:0] value;
        always @(posedge clk) begin
            if (wr && !header && offset<word_count && col==c) mem[ram_addr]<=bus_data;
            value<=mem[ram_addr];
        end
        assign ram_q[32*c+:32]=value;
    end endgenerate
    reg [31:0] special_q;
    reg from_ram;
    reg [3:0] col_q;
    always @(posedge clk) begin
        read_valid<=bus_re && (window || bus_addr==16'hac01 || bus_addr==16'hac00);
        col_q<=col; from_ram<=idle && window && !header && offset<word_count && col<=8;
        special_q<=bus_addr==16'hac01 ? 32'h52424431 :
                   bus_addr==16'hac00 ? {29'd0,resident} :
                   (idle && window && header ? loaded_header : 32'b0);
    end
    assign readback=from_ram ? ram_q[32*col_q+:32] : special_q;

    // Synchronous row read, three popcount stages, then compare/accumulate.
    reg [3:0] vp, cp, ap, hp, endp, mp, negp, zerop;
    reg [1:0] group_p[0:3];
    reg [31:0] aux1, aux2, aux3;
    integer t;
    always @(posedge clk) begin
        vp<={vp[2:0],issue}; cp<={cp[2:0],is_ctx}; ap<={ap[2:0],axis_q};
        hp<={hp[2:0],head_step[0]}; endp<={endp[2:0],step==last_step};
        mp<={mp[2:0],cur_mask}; negp<={negp[2:0],axis_q ? cur_q[7] : cur_i[7]};
        zerop<={zerop[2:0],axis_q ? cur_q==0 : cur_i==0};
        group_p[0]<=is_ctx ? {1'b0,step[0]} : pair_idx;
        for (t=1;t<4;t=t+1) group_p[t]<=group_p[t-1];
        aux1<=ram_q[287:256]; aux2<=aux1; aux3<=aux2;
        if (rst || eng_rst) vp<=0;
    end
    wire [5:0] count[0:3];
    wire [3:0] context_pass;
    genvar lane;
    generate for(lane=0;lane<4;lane=lane+1) begin: dots
        wire [55:0] w=ram_q[64*lane+:56];
        wire [55:0] x=cp[0] ? operand ^ w : operand & w;
        kbnn_popcnt_pipe #(.W(56),.OW(6)) u_pop (.clk(clk),.x(x),.count(count[lane]));
        assign context_pass[lane]=count[lane]<=aux3[8*lane+:7];
    end endgenerate
    always @(posedge clk) if (vp[3] && cp[3]) begin
        if (ap[3]) hidden_q[4*group_p[3]+:4]<=context_pass;
        else hidden_i[4*group_p[3]+:4]<=context_pass;
    end
    // With binary hidden bits a, sum(w*(2*a-1)) = 2*sum(w*a)-sum(w).
    // The compiler folds -sum(w) into the bias. High bitplane 7 is negative.
    wire signed [17:0] c0=$signed({1'b0,count[0]}), c1=$signed({1'b0,count[1]});
    wire signed [17:0] c2=$signed({1'b0,count[2]}), c3=$signed({1'b0,count[3]});
    wire signed [17:0] positive=c0+(c1<<<1)+(c2<<<2);
    reg signed [17:0] subtotal;
    reg signed [15:0] adjust;
    reg head_v, high, last_lane, mask_l, neg, zero_axis, q_lane;
    reg [1:0] pair_l;
    always @(posedge clk) begin
        subtotal<=hp[3] ? positive-(c3<<<3) : positive+(c3<<<3);
        adjust<=aux3[15:0]; head_v<=vp[3] && !cp[3]; high<=hp[3];
        last_lane<=endp[3]; mask_l<=mp[3]; neg<=negp[3]; zero_axis<=zerop[3];
        q_lane<=ap[3]; pair_l<=group_p[3];
        if (rst || eng_rst) head_v<=0;
    end
    reg signed [17:0] low_mac, rounded;
    reg score_v, score_last, score_mask, score_neg, score_zero, score_q;
    reg [1:0] score_pair;
    always @(posedge clk) begin
        if (head_v && !high) low_mac<=$signed(adjust)+(subtotal<<<1);
        rounded<=(low_mac+(subtotal<<<5)+18'sd4)>>>3;
        score_v<=head_v && high; score_last<=last_lane; score_mask<=mask_l;
        score_neg<=neg; score_zero<=zero_axis; score_pair<=pair_l; score_q<=q_lane;
        if (rst || eng_rst) score_v<=0;
    end
    wire signed [17:0] score=score_pair!=0 ? rounded : score_zero ? 0 : score_neg ? -rounded : rounded;
    wire [5:0] clipped=score>31 ? 6'd31 : score< -32 ? 6'd32 : score[5:0];
    always @(posedge clk) begin
        out_valid<=score_v && score_last;
        if (score_v) begin
            if (!score_q && score_pair==0) llr<={30'd0,clipped};
            else llr[6*{score_pair,score_q}+:6]<=clipped;
            out_mask<=score_mask;
        end
        if (rst || eng_rst) out_valid<=0;
    end
    assign drained=empty && !front_valid && !active && vp==0 && !head_v && !score_v && !out_valid;
endmodule
