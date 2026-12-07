// Compiled thermometer BNN + int8 head. Each 18-bit row holds three
// signed-six-bit soft decisions (sign, magnitude, inner), shared by I/Q.
// The host compiles the finite input domain before uploading the model.
// Two synchronous reads per bit class sustain one complex tone per clock.
`timescale 1ns/1ps
module kbnn_neural_llr (
    input wire clk, eng_rst, enable,
    input wire [1:0] mod_code, weight_bin,
    input wire [47:0] baseline,
    input wire bus_we, bus_re,
    input wire [15:0] bus_addr,
    input wire [31:0] bus_data,
    output wire [17:0] readback,
    output reg read_valid,
    output reg [3:0] status,
    output wire [35:0] llr
);
    // 6000..63ff is the original single-model window. Native windows
    // 7000/7400/7800 select QPSK/16-QAM/64-QAM before the first row.
    wire legacy_row = bus_addr[15:10] == 6'h18;
    wire native_row = bus_addr[15:12] == 4'h7 && bus_addr[11:10] != 2'd3;
    wire write_row = (legacy_row || native_row) && bus_we && !enable;
    wire read_row = (legacy_row || native_row) && bus_re && !enable;
    wire [1:0] window = native_row ? bus_addr[11:10] : 2'd3;
    wire [9:0] row_idx = bus_addr[9:0];
    reg [1:0] upload_window;
    reg [10:0] written;
    wire [2:0] window_bit = 3'b001 << bus_addr[11:10];
    always @(posedge clk) begin
        read_valid <= !eng_rst && read_row;
        if (eng_rst) begin
            written <= 0;
            upload_window <= 3;
            status <= 4'b0110; // legacy mode, invalid modulation, idle
        end else if (write_row) begin
            // First write makes this slot unavailable. Switching between the
            // legacy and resident APIs starts a new set of valid images.
            if (legacy_row) status <= {1'b0, status[2:1], 1'b0};
            else status <= {1'b1, (status[3] ? status[2:0] : 3'b0) & ~window_bit};
            upload_window <= window;
            if (row_idx == 0) written <= 1;
            else if (window == upload_window && written == {1'b0,row_idx})
                written <= written + 1'b1;
            else written <= 0;
        end else if (!enable && bus_we && bus_addr == 16'h6400) begin
            if (!status[3])
                status <= {1'b0, bus_data[1:0], written == 1024 && bus_data < 3};
            else if (written == 1024 && bus_data == {30'b0, upload_window})
                status[upload_window] <= 1'b1;
            written <= 0;
        end
    end

    wire [3:0] valid_mod = {1'b0,status[2:0]};
    reg use_model;
    always @(posedge clk)
        use_model <= enable && (status[3] ? valid_mod[mod_code] :
                                status[0] && mod_code == status[2:1]);

    // The legacy API names its modulation only after uploading all rows.
    // Give it the full-width 64-QAM slot, which has storage for all classes.
    wire [1:0] slot = enable ? (status[3] ? mod_code : 2'd2) :
                               (native_row ? bus_addr[11:10] : 2'd2);
    genvar pair, axis;
    generate for (pair=0; pair<3; pair=pair+1) begin : bank
        // QPSK needs one bit class, 16-QAM two and 64-QAM three.
        // Independent I/Q read addresses sustain one complex tone per clock.
        localparam AW = pair == 0 ? 12 : pair == 1 ? 11 : 10;
        (* ram_style = "block" *) reg [5:0] weights [0:(3-pair)*1024-1];
        wire [9:0] i_row = enable ? {weight_bin, baseline[16*pair +: 8]} : row_idx;
        wire [9:0] q_row = {weight_bin, baseline[16*pair+8 +: 8]};
        wire [AW-1:0] i_addr, q_addr;
        if (pair == 0) begin
            assign i_addr = {slot, i_row};
            assign q_addr = {slot, q_row};
        end else if (pair == 1) begin
            assign i_addr = {slot[1], i_row};
            assign q_addr = {slot[1], q_row};
        end else begin
            assign i_addr = i_row;
            assign q_addr = q_row;
        end
        wire present = slot >= pair;
        reg present_q;
        reg [5:0] i_llr, q_llr;
        always @(posedge clk) begin
            present_q <= present;
            if (write_row && present) weights[i_addr] <= bus_data[6*pair +: 6];
            i_llr <= weights[i_addr];
        end
        always @(posedge clk) if (enable) q_llr <= weights[q_addr];
        assign readback[6*pair +: 6] = present_q ? i_llr : 6'b0;
        for (axis=0; axis<2; axis=axis+1) begin : component
            wire signed [7:0] v = baseline[16*pair+8*axis +: 8];
            reg [5:0] classical;
            always @(posedge clk)
                classical <= v > 31 ? 6'd31 : v < -32 ? 6'd32 : v[5:0];
            assign llr[12*pair+6*axis +: 6] =
                use_model ? (present_q ? (axis == 0 ? i_llr : q_llr) : 6'b0) : classical;
        end
    end endgenerate
endmodule
