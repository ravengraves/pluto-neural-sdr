// Causal complex pilot history and three-comb shift filter. The original LS
// table and phase/noise tracker are kept raw; only the data equalizer uses
// the filtered table. One finite, sequential prepass per OFDM symbol.
`timescale 1ns/1ps
module kbnn_pilot_history #(
    parameter integer NCOMB = 208,
    parameter integer AW = $clog2(NCOMB)
) (
    input wire clk, rst,
    input wire start_symbol, enable,
    input wire [3:0] symbol,
    input wire signed [15:0] prior_drift,
    input wire raw_we,
    input wire [AW-1:0] raw_addr,
    input wire [35:0] raw_data,
    input wire pilot_update,
    input wire [35:0] old_data,
    input wire build,
    input wire [7:0] ages,
    input wire [63:0] rot_re, rot_im,
    output reg done,
    input wire [AW-1:0] read_addr,
    output reg [35:0] smooth_data,
    input wire [AW-1:0] feature_addr,
    output wire [138:0] feature_data
);
    // Store unrestricted half-delta as signed19 (its positive endpoint is
    // 131072); age rotations saturate to signed18 just like the reference.
    (* ram_style="block" *) reg [35:0] raw_ram [0:NCOMB-1];
    (* ram_style="block" *) reg [37:0] delta_ram [0:NCOMB-1];
    (* ram_style="block" *) reg [35:0] smooth_ram [0:NCOMB-1];
    (* ram_style="block" *) reg [116:0] feature_ram [0:NCOMB-1];
    reg [116:0] feature_q;
    // Projected complex features are not used by the compact model.
    // Preserve the metadata bus layout and zero the removed fields.
    assign feature_data = {feature_q[116:3],22'd0,feature_q[2:0]};
    reg active;
    reg [3:0] valid_class;
    reg [AW-1:0] pos, scan;
    reg [35:0] raw_q, smooth_q;
    reg [37:0] delta_q;
    (* dont_touch="yes" *) reg [73:0] left, center, right;
    localparam [3:0] IDLE=0, READ=1, ROT_H=2, ROT_D=3, WAIT_D=4,
        FILTER_SUM=5, FILTER=6, WRITE=7;
    reg [3:0] state;
    always @(posedge clk) begin
        if (raw_we) raw_ram[raw_addr] <= raw_data;
        raw_q <= raw_ram[scan];
        delta_q <= delta_ram[scan];
        smooth_q <= smooth_ram[read_addr];
        smooth_data <= smooth_q;
        feature_q <= feature_ram[feature_addr];
    end
    wire signed [15:0] prior_c, prior_s;
    wire sc_valid;
    kbnn_sincos u_prior (.clk(clk), .in_valid(start_symbol),
        .angle(prior_drift <<< 2), .out_valid(sc_valid),
        .cos_o(prior_c), .sin_o(prior_s));
    reg signed [15:0] coeff_c, coeff_s;
    always @(posedge clk) if (sc_valid) begin
        coeff_c <= prior_c; coeff_s <= prior_s;
    end

    wire [1:0] age = ages[2*scan[1:0] +: 2];
    wire class_ok = valid_class[scan[1:0]];
    wire upd = pilot_update && active && symbol >= 5;
    wire build_h = state == ROT_H, build_d = state == ROT_D;
    wire rot_req = upd || build_h || build_d;
    // One pipelined complex multiplier shared by old-pilot rotation and
    // the two prepass rotations. For zero age use the unrotated word exactly.
    wire signed [18:0] x_re = upd ? $signed({old_data[35],old_data[35:18]}) :
        build_h ? $signed({raw_q[35],raw_q[35:18]}) :
        class_ok ? $signed(delta_q[37:19]) : 19'sd0;
    wire signed [18:0] x_im = upd ? $signed({old_data[17],old_data[17:0]}) :
        build_h ? $signed({raw_q[17],raw_q[17:0]}) :
        class_ok ? $signed(delta_q[18:0]) : 19'sd0;
    wire signed [15:0] c = upd ? coeff_c : rot_re[16*scan[1:0] +: 16];
    wire signed [15:0] s = upd ? coeff_s : rot_im[16*scan[1:0] +: 16];
    reg signed [34:0] p0,p1,p2,p3;
    reg signed [35:0] sum_re, sum_im;
    reg rv1,rv2,rv3, upd1,upd2,upd3, is_d1,is_d2,is_d3, bypass1,bypass2;
    reg [AW-1:0] addr1,addr2,addr3;
    reg [35:0] new1,new2,new3;
    reg signed [18:0] orig_re1,orig_re2,orig_im1,orig_im2;
    function signed [17:0] sat18;
        input signed [38:0] value;
        begin
            if (value > 39'sd131071) sat18 = 18'sd131071;
            else if (value < -39'sd131072) sat18 = -18'sd131072;
            else sat18 = value[17:0];
        end
    endfunction
    wire signed [17:0] rr = sat18((sum_re + 36'sd16384) >>> 15);
    wire signed [17:0] ri = sat18((sum_im + 36'sd16384) >>> 15);
    wire signed [18:0] rotated_re = bypass2 ? orig_re2 : $signed({rr[17],rr});
    wire signed [18:0] rotated_im = bypass2 ? orig_im2 : $signed({ri[17],ri});
    // Preserve the rotation result boundary through synthesis retiming.
    (* dont_touch="yes" *) reg signed [18:0] rot_re3,rot_im3;
    wire signed [19:0] diff_re = ($signed(rot_re3)-$signed(new3[35:18])+20'sd1) >>> 1;
    wire signed [19:0] diff_im = ($signed(rot_im3)-$signed(new3[17:0])+20'sd1) >>> 1;
    (* dont_touch="yes" *) reg signed [18:0] base_re,base_im;
    wire signed [17:0] adjusted_re = sat18($signed({base_re[18],base_re})+$signed({rot_re3[18],rot_re3}));
    wire signed [17:0] adjusted_im = sat18($signed({base_im[18],base_im})+$signed({rot_im3[18],rot_im3}));
    always @(posedge clk) begin
        if (rst) begin rv1<=0; rv2<=0; rv3<=0; valid_class<=0; active<=0; end
        else begin
            if (start_symbol) begin
                active <= enable;
                if (symbol==0 || !enable) valid_class<=0;
            end
            rv1<=rot_req; rv2<=rv1; rv3<=rv2;
            if (rot_req) begin
                p0<=x_re*c; p1<=x_im*s; p2<=x_re*s; p3<=x_im*c;
                upd1<=upd; is_d1<=build_d; bypass1<=!upd && age==0;
                addr1<=upd ? raw_addr : scan; new1<=raw_data;
                orig_re1<=x_re; orig_im1<=x_im;
            end
            if (rv1) begin
                sum_re<=$signed({p0[34],p0})-$signed({p1[34],p1});
                sum_im<=$signed({p2[34],p2})+$signed({p3[34],p3});
                upd2<=upd1; is_d2<=is_d1; bypass2<=bypass1;
                addr2<=addr1; new2<=new1; orig_re2<=orig_re1; orig_im2<=orig_im1;
            end
            if(rv2) begin
                rot_re3<=rotated_re;rot_im3<=rotated_im;
                upd3<=upd2;is_d3<=is_d2;addr3<=addr2;new3<=new2;
            end
            if (rv3) begin
                if (upd3) begin
                    delta_ram[addr3]<={diff_re[18:0],diff_im[18:0]};
                    valid_class[addr3[1:0]]<=1;
                end else if (!is_d3) begin
                    base_re<=rot_re3; base_im<=rot_im3;
                end
            end
        end
    end

    // A three-entry streaming window eliminates the intermediate adjusted
    // comb RAM and its wide distributed-RAM implementation.
    wire [73:0] adj_next={adjusted_re,adjusted_im,rot_re3,rot_im3};
    wire signed [17:0] lh_re=left[73:56], lh_im=left[55:38];
    wire signed [17:0] ch_re=center[73:56],ch_im=center[55:38];
    wire signed [17:0] rh_re=right[73:56],rh_im=right[55:38];
    wire signed [18:0] ld_re=left[37:19],ld_im=left[18:0];
    wire signed [18:0] cd_re=center[37:19],cd_im=center[18:0];
    wire signed [18:0] rd_re=right[37:19],rd_im=right[18:0];
    (* dont_touch="yes" *) reg signed [19:0] sum_lr_re,sum_lr_im;
    wire signed [20:0] filt_re = ($signed(sum_lr_re)+2*$signed(ch_re)) >>> 2;
    wire signed [20:0] filt_im = ($signed(sum_lr_im)+2*$signed(ch_im)) >>> 2;
    wire signed [19:0] n_re = ($signed(ld_re)+$signed(rd_re)) >>> 1;
    wire signed [19:0] n_im = ($signed(ld_im)+$signed(rd_im)) >>> 1;
    (* dont_touch="yes" *) reg signed [17:0] sm_re,sm_im;
    reg signed [18:0] nb_re,nb_im,dl_re,dl_im;
    wire signed [18:0] sp_re=$signed({ch_re[17],ch_re})-$signed(sm_re);
    wire signed [18:0] sp_im=$signed({ch_im[17],ch_im})-$signed(sm_im);
    // The trained feature is the nominal comb age modulo four, including
    // the first four data symbols. Raw H rotates using the TS-clamped age.
    wire [1:0] nominal_age = symbol[1:0]-pos[1:0];
    // Metadata ordering: two signed19 local deltas, two signed19 neighbor
    // deltas, two signed19 spatial residuals,
    // age and validity. 117 stored bits; projected fields are zero.
    always @(posedge clk) begin
        done<=0;
        if (rst) begin state<=IDLE; pos<=0; scan<=0; end
        else case(state)
            IDLE: if (build) begin scan<=0; state<=READ; end
            READ: state<=ROT_H;
            ROT_H: state<=ROT_D;
            ROT_D: state<=WAIT_D;
            WAIT_D: if (rv3 && !upd3 && is_d3) begin
                if (scan==0) begin
                    left<=adj_next; center<=adj_next;
                    scan<=1; state<=READ;
                end else begin
                    right<=adj_next; pos<=scan-1'b1; state<=FILTER_SUM;
                end
            end
            FILTER_SUM: begin
                sum_lr_re<=$signed(lh_re)+$signed(rh_re)+20'sd2;
                sum_lr_im<=$signed(lh_im)+$signed(rh_im)+20'sd2;
                state<=FILTER;
            end
            FILTER: begin
                sm_re<=filt_re[17:0]; sm_im<=filt_im[17:0];
                nb_re<=n_re[18:0]; nb_im<=n_im[18:0]; dl_re<=cd_re; dl_im<=cd_im;
                state<=WRITE;
            end
            WRITE: begin
                smooth_ram[pos]<={sm_re,sm_im};
                feature_ram[pos]<={dl_re,dl_im,nb_re,nb_im,sp_re,sp_im,nominal_age,valid_class[pos[1:0]]};
                if (pos==NCOMB-1) begin done<=1; state<=IDLE; end
                else begin
                    left<=center; center<=right;
                    if (pos==NCOMB-2) begin pos<=pos+1'b1; state<=FILTER_SUM; end
                    else begin scan<=scan+1'b1; state<=READ; end
                end
            end
            default: state<=IDLE;
        endcase
    end
endmodule
