// kbnn_fft_shared: one kbnn_fft_mem serving two clients (TX = inverse transform, RX = forward), processing
// clock domain. Each client keeps its frames in its own RAM with a 1-cycle read port on this clock and
// raises `*_req` (level) while a frame is ready; the arbiter (round robin) copies the N words into the FFT
// and pulses `*_ack` when the copy is complete (the client may then release the buffer). Transformed
// frames are streamed back to the owning client (`*_out_*`, storage order, `out_idx` = natural index).
// Clients are responsible for having sink space for every frame they request (frames are never stalled).
`timescale 1ns/1ps
module kbnn_fft_shared #(
    parameter integer LOGN = 10,
    parameter integer W = 18,
    parameter integer IN_SHIFT = 2,
    parameter [LOGN-1:0] SHIFTS_FWD = 10'b0000001111,
    parameter [LOGN-1:0] SHIFTS_INV = 10'b0000011111,
    parameter TW_DIR = "rtl/fft/twiddles/"
) (
    input  wire                 clk,
    input  wire                 rst,
    // TX client (inverse)
    input  wire                 tx_req,
    output reg                  tx_ack,
    output reg                  tx_rd_en,
    output reg  [LOGN-1:0]      tx_rd_addr,
    input  wire [31:0]          tx_rd_data,     // {re, im} s16, valid the cycle after tx_rd_en
    output wire                 tx_out_valid,
    output wire                 tx_out_sof,
    output wire [LOGN-1:0]      tx_out_idx,
    output wire signed [W-1:0]  tx_out_re,
    output wire signed [W-1:0]  tx_out_im,
    // RX client (forward)
    input  wire                 rx_req,
    output reg                  rx_ack,
    output reg                  rx_rd_en,
    output reg  [LOGN-1:0]      rx_rd_addr,
    input  wire [31:0]          rx_rd_data,
    output wire                 rx_out_valid,
    output wire                 rx_out_sof,
    output wire [LOGN-1:0]      rx_out_idx,
    output wire signed [W-1:0]  rx_out_re,
    output wire signed [W-1:0]  rx_out_im,
    output wire                 busy,
    output wire [31:0]          dbg
);
    localparam integer N = 1 << LOGN;
    wire ld_ready, ld_frame_done, o_valid, o_sof, o_inv;
    wire [LOGN-1:0] o_idx; wire signed [W-1:0] o_re, o_im;
    reg  ld_start, ld_inverse, ld_valid; reg [LOGN-1:0] ld_idx;
    reg  side;               // 0 = RX, 1 = TX (frame being copied)
    reg  last;               // last side served (round robin)
    reg  copying;
    reg  hold;               // one idle cycle after an ack so the client can update its request
    reg  [LOGN:0] ca;        // copy address counter
    reg  rd_v1; reg [LOGN-1:0] rd_i1;
    wire [31:0] rd_data = side ? tx_rd_data : rx_rd_data;
    reg [11:0] dbg_tx_acks, dbg_rx_acks;
    always @(posedge clk) if (rst) begin dbg_tx_acks <= 0; dbg_rx_acks <= 0; end else begin if (tx_ack) dbg_tx_acks <= dbg_tx_acks + 1'b1; if (rx_ack) dbg_rx_acks <= dbg_rx_acks + 1'b1; end
    assign dbg = {dbg_tx_acks, dbg_rx_acks, side, last, copying, hold, ld_ready, busy, tx_req, rx_req};

    kbnn_fft_mem #(.LOGN(LOGN), .W(W), .IN_SHIFT(IN_SHIFT), .SHIFTS_FWD(SHIFTS_FWD), .SHIFTS_INV(SHIFTS_INV), .TW_DIR(TW_DIR)) u_fft (
        .clk(clk), .rst(rst), .ld_ready(ld_ready), .ld_start(ld_start), .ld_inverse(ld_inverse), .ld_valid(ld_valid), .ld_idx(ld_idx),
        .ld_re(rd_data[31:16]), .ld_im(rd_data[15:0]), .ld_frame_done(ld_frame_done),
        .out_valid(o_valid), .out_sof(o_sof), .out_idx(o_idx), .out_re(o_re), .out_im(o_im), .out_inverse(o_inv), .busy(busy));

    always @(posedge clk) begin
        ld_start <= 1'b0; tx_ack <= 1'b0; rx_ack <= 1'b0; tx_rd_en <= 1'b0; rx_rd_en <= 1'b0;
        if (rst) begin
            copying <= 1'b0; hold <= 1'b0; last <= 1'b0; side <= 1'b0; ca <= 0; rd_v1 <= 1'b0; ld_valid <= 1'b0;
        end else begin
            // reads issued last cycle deliver their data now -> load it
            ld_valid <= rd_v1; ld_idx <= rd_i1;
            rd_v1 <= 1'b0; hold <= 1'b0;
            if (!copying) begin
                if (!hold && ld_ready && (tx_req || rx_req)) begin
                    // round robin: prefer the side not served last when both request
                    side <= (tx_req && rx_req) ? ~last : tx_req;
                    ld_start <= 1'b1; ld_inverse <= (tx_req && rx_req) ? ~last : tx_req;
                    copying <= 1'b1; ca <= 0;
                end
            end else if (ca < N) begin
                if (side) begin tx_rd_en <= 1'b1; tx_rd_addr <= ca[LOGN-1:0]; end
                else      begin rx_rd_en <= 1'b1; rx_rd_addr <= ca[LOGN-1:0]; end
                rd_v1 <= 1'b1; rd_i1 <= ca[LOGN-1:0];
                ca <= ca + 1'b1;
            end else if (ld_frame_done) begin
                copying <= 1'b0; hold <= 1'b1; last <= side;
                if (side) tx_ack <= 1'b1; else rx_ack <= 1'b1;
            end
        end
    end
    assign tx_out_valid = o_valid & o_inv;   assign rx_out_valid = o_valid & ~o_inv;
    assign tx_out_sof = o_sof; assign rx_out_sof = o_sof;
    assign tx_out_idx = o_idx; assign rx_out_idx = o_idx;
    assign tx_out_re = o_re; assign tx_out_im = o_im; assign rx_out_re = o_re; assign rx_out_im = o_im;
endmodule
