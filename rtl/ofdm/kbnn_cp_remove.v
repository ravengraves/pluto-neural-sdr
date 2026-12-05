// kbnn_cp_remove: symbol timing -> FFT window extraction.
// `sym_start` (one valid-cycle pulse, aligned with the first CP sample of a symbol) starts a symbol:
// the CP samples are dropped, the next N samples are forwarded with sof on the first one. Optionally
// `free_run` keeps generating symbol windows every N+CP samples after the first start for NSYM symbols.
// Timing adjustment (2026-10-28, kbnn_rx_top narrow-band timing loop): while `adj_req` is high the next wrap into symbol 0
// (free_run + wrap) starts that frame `adj` samples later (adj < 0: earlier, |adj| < CP: the shortened prefix skip of symbol 0
// overlaps the previous symbol's body, which is still output in full); `adj_done` pulses when it is applied and `adj_frame`
// is high during that frame (its first symbols see a moved window). A sym_start cancels nothing by itself: the caller drops
// its request on a re-sync. adj_req = 0: the former behaviour, bit-exact.
`timescale 1ns/1ps
module kbnn_cp_remove #(
    parameter integer LOGN = 10,
    parameter integer CP = 72
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    input  wire signed [15:0] in_re,
    input  wire signed [15:0] in_im,
    input  wire               sym_start,
    input  wire               free_run,
    input  wire               wrap,          // with free_run: keep going, symbol index wraps at nsym (continuous frames)
    input  wire [7:0]         nsym,          // symbols to extract per sym_start when free_run (0 = until next start)
    input  wire               adj_req,       // move the next frame start by adj samples (header)
    input  wire signed [7:0]  adj,
    output reg                adj_done,
    output reg                adj_frame,
    output reg                out_valid,
    output reg                out_sof,
    output reg  signed [15:0] out_re,
    output reg  signed [15:0] out_im,
    output reg  [7:0]         out_sym,
    output wire               active
);
    localparam integer N = 1 << LOGN;
    reg active_r;
    assign active = active_r;
    reg signed [LOGN+1:0] cnt;   // 0 .. N+CP-1 within the symbol (negative while a later start is waited for)
    reg [7:0] sym;
    wire sym_last = (nsym != 0) && (sym + 1 >= nsym);
    always @(posedge clk) begin
        out_valid <= 1'b0; out_sof <= 1'b0; adj_done <= 1'b0;
        if (rst) begin active_r <= 1'b0; cnt <= 0; sym <= 0; adj_frame <= 1'b0; end
        else if (in_valid) begin
            if (sym_start) begin
                active_r <= 1'b1; cnt <= 1; sym <= 0; adj_frame <= 1'b0;      // this sample is CP sample 0
            end else if (active_r) begin
                if (cnt >= CP) begin
                    out_valid <= 1'b1; out_sof <= (cnt == CP);
                    out_re <= in_re; out_im <= in_im; out_sym <= sym;
                end
                if (cnt == N + CP - 1) begin
                    cnt <= 0;
                    if (free_run && !sym_last) sym <= sym + 1'b1;
                    else if (free_run && wrap) begin
                        sym <= 8'd0; adj_frame <= adj_req; adj_done <= adj_req;
                        if (adj_req) cnt <= -adj;              // symbol 0 of the next frame starts adj samples later
                    end else active_r <= 1'b0;
                end else cnt <= cnt + 1'b1;
            end
        end
    end
endmodule
