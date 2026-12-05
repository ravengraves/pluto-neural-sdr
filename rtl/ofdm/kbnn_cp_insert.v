// kbnn_cp_insert: time-domain reorder (IFFT output arrives bit-reversed) + cyclic prefix insertion,
// dual clock: the IFFT writes on `wclk` (processing clock), the sample stream is read on `clk` (sample
// clock). Three N-sample s16 buffers. The IFFT writes symbol m into buffer m%3 at natural time index
// `in_idx`, scaled by >> OUT_SHIFT (rounded, saturated to s16); the reader streams [N-CP .. N-1, 0 .. N-1]
// of the oldest filled buffer, one sample per `adv` cycle (continuously once `enable`; a missing symbol is
// replaced by zeros with an `underrun` pulse, without advancing the read buffer).
// Buffer state crosses the clock domains with one toggle pair per buffer (filled when the toggles differ).
//
// 2026-10-24 (opt): the three buffers are three explicit N x 32 memories (one RAMB36 each at N = 1024) with a
// registered 2-bit buffer select at the output instead of one 3N x 32 array (which the tools pad to 4N);
// the CP read index is (rd_cnt + N - CP) mod N, i.e. one adder instead of a compare, two adders and a mux.
`timescale 1ns/1ps
module kbnn_cp_insert #(
    parameter integer LOGN = 10,
    parameter integer CP = 72,
    parameter integer WINT = 18,
    parameter integer OUT_SHIFT = 2
) (
    // write side (wclk)
    input  wire                   wclk,
    input  wire                   wrst,
    input  wire                   in_valid,
    input  wire                   in_sof,
    input  wire [LOGN-1:0]        in_idx,
    input  wire signed [WINT-1:0] in_re,
    input  wire signed [WINT-1:0] in_im,
    output wire                   buf_free,      // the buffer the next frame will land in is free
    output wire [1:0]             free_cnt,      // buffers neither filled nor being written (0..3)
    output wire                   head_ready,    // clk: the buffer the reader starts next is filled (TDD frame release)
    // read side (clk)
    input  wire                   clk,
    input  wire                   rst,
    input  wire                   enable,
    input  wire                   adv,           // sample request: one output sample per adv cycle (DAC rate)
    output reg                    out_valid,
    output reg                    out_sym_start,
    output reg  signed [15:0]     out_re,
    output reg  signed [15:0]     out_im,
    output reg                    underrun
);
    localparam integer N = 1 << LOGN;

    function signed [15:0] scale16;
        input signed [WINT-1:0] v;
        reg signed [WINT:0] r;
        begin
            r = (v + (OUT_SHIFT > 0 ? (1 << (OUT_SHIFT-1)) : 0)) >>> OUT_SHIFT;
            if (r > 32767) scale16 = 16'sd32767;
            else if (r < -32768) scale16 = -16'sd32768;
            else scale16 = r[15:0];
        end
    endfunction
    function [1:0] inc3;
        input [1:0] b;
        begin inc3 = (b == 2'd2) ? 2'd0 : b + 2'd1; end
    endfunction

    // ---------------------------------------------------------------- toggles
    reg [2:0] wtog;            // wclk: flipped when a buffer is filled
    reg [2:0] rtog;            // clk : flipped when a buffer is consumed
    reg [2:0] rtog_s1, rtog_s2;   // rtog synchronised into wclk
    reg [2:0] wtog_s1, wtog_s2;   // wtog synchronised into clk
    always @(posedge wclk) begin rtog_s1 <= rtog; rtog_s2 <= rtog_s1; end
    always @(posedge clk)  begin wtog_s1 <= wtog; wtog_s2 <= wtog_s1; end
    wire [2:0] filled_w = wtog ^ rtog_s2;      // write-side view
    wire [2:0] filled_r = wtog_s2 ^ rtog;      // read-side view

    // ---------------------------------------------------------------- write side
    reg [1:0]      wr_buf;
    reg            wr_busy;
    reg [LOGN-1:0] in_cnt;
    // While a frame is being written (wr_busy) the next frame will land in the following buffer.
    assign buf_free = wr_busy ? ~filled_w[inc3(wr_buf)] : ~filled_w[wr_buf];
    wire [1:0] n_filled = {1'b0, filled_w[0]} + {1'b0, filled_w[1]} + {1'b0, filled_w[2]};
    assign free_cnt = 2'd3 - n_filled - {1'b0, wr_busy};
    wire [31:0] in_word = {scale16(in_re), scale16(in_im)};
    always @(posedge wclk) begin
        if (wrst) begin
            wr_buf <= 2'd0; wr_busy <= 1'b0; in_cnt <= {LOGN{1'b0}}; wtog <= 3'b000;
        end else if (in_valid) begin
            if (in_sof) begin wr_busy <= 1'b1; in_cnt <= 1; end
            else in_cnt <= in_cnt + 1'b1;
            if (!in_sof && in_cnt == N - 1) begin
                wr_busy <= 1'b0; wtog[wr_buf] <= ~wtog[wr_buf]; wr_buf <= inc3(wr_buf);
            end
        end
    end

    // ---------------------------------------------------------------- read side
    reg [1:0]    rd_buf, rd_buf_q;
    reg          streaming, rd_active, rd_zero, rd_v, rd_start;
    reg [LOGN:0] rd_cnt;
    // sample i of the CP'd symbol is buffer index (i + N - CP) mod N: [N-CP .. N-1, 0 .. N-1]
    wire [LOGN-1:0] rd_idx = rd_cnt[LOGN-1:0] + (N - CP);
    wire [LOGN-1:0] rd_a = rd_active ? rd_idx : (N - CP);          // first sample is prefetched when a symbol starts
    wire rd_en = enable && adv && (rd_active || filled_r[rd_buf] || streaming);
    assign head_ready = filled_r[rd_buf];

    // ---------------------------------------------------------------- three sample buffers (write wclk, read clk)
    wire [31:0] rd_q [0:2];
    genvar gb;
    generate for (gb = 0; gb < 3; gb = gb + 1) begin : g_buf
        (* ram_style = "block" *) reg [31:0] mem [0:N-1];
        reg [31:0] q;
        always @(posedge wclk) if (in_valid && wr_buf == gb) mem[in_idx] <= in_word;
        always @(posedge clk)  if (rd_en) q <= mem[rd_a];
        assign rd_q[gb] = q;
    end endgenerate
    wire [31:0] rd_data = (rd_buf_q == 2'd0) ? rd_q[0] : (rd_buf_q == 2'd1) ? rd_q[1] : rd_q[2];

    always @(posedge clk) begin
        if (rst) begin
            rd_buf <= 2'd0; rd_active <= 1'b0; rd_cnt <= 0; rd_v <= 1'b0; rd_start <= 1'b0; rd_zero <= 1'b0;
            underrun <= 1'b0; streaming <= 1'b0; rtog <= 3'b000;
        end else begin
            underrun <= 1'b0;
            rd_v <= 1'b0; rd_start <= 1'b0;
            if (rd_en) rd_buf_q <= rd_buf;
            if (enable && adv) begin
                if (!rd_active) begin
                    if (filled_r[rd_buf] || streaming) begin
                        streaming <= 1'b1;
                        rd_active <= 1'b1;
                        rd_zero <= ~filled_r[rd_buf];
                        if (!filled_r[rd_buf]) underrun <= 1'b1;
                        rd_v <= 1'b1; rd_start <= 1'b1;
                        rd_cnt <= 1;
                    end
                end else begin
                    rd_v <= 1'b1;
                    if (rd_cnt == N + CP - 1) begin
                        rd_active <= 1'b0;
                        if (!rd_zero) begin rtog[rd_buf] <= ~rtog[rd_buf]; rd_buf <= inc3(rd_buf); end
                    end
                    rd_cnt <= rd_cnt + 1'b1;
                end
            end else if (!enable) begin rd_active <= 1'b0; streaming <= 1'b0; end
        end
    end

    always @(posedge clk) begin
        out_valid <= rd_v & ~rst;
        out_sym_start <= rd_start;
        if (rd_v) begin
            out_re <= rd_zero ? 16'sd0 : $signed(rd_data[31:16]);
            out_im <= rd_zero ? 16'sd0 : $signed(rd_data[15:0]);
        end
    end
endmodule
