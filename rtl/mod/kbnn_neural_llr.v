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
    output reg ready,
    output reg [1:0] loaded_mod,
    output wire [35:0] llr
);
    wire table_sel = bus_addr[15:10] == 6'h18; // 0x6000..63ff
    wire write_row = table_sel && bus_we && !enable;
    wire read_row = table_sel && bus_re && !enable;
    wire [9:0] row_idx = bus_addr[9:0];
    // The address bus holds its last transaction between AXI strobes. Give the
    // host continuous ownership of port A while disabled, including idle clocks.
    // This also avoids a read/write collision on port B during image upload.
    reg [10:0] written;
    always @(posedge clk) begin
        read_valid <= !eng_rst && read_row;
        if (eng_rst) begin
            written <= 0;
            ready <= 0;
            loaded_mod <= 3;
        end else if (write_row) begin
            ready <= 0;
            if (row_idx == 0) written <= 1;
            else if (written == {1'b0,row_idx}) written <= written + 1'b1;
            else written <= 0;
        end else if (!enable && bus_we && bus_addr == 16'h6400) begin
            ready <= written == 1024 && bus_data < 3;
            loaded_mod <= bus_data[1:0];
            written <= 0;
        end
    end

    reg use_model;
    always @(posedge clk) use_model <= enable && ready && mod_code == loaded_mod;
    genvar pair, axis;
    generate for (pair=0; pair<3; pair=pair+1) begin : bank
        (* ram_style = "block" *) reg [5:0] weights [0:1023];
        wire [9:0] i_addr = !enable ? row_idx :
                            {weight_bin, baseline[16*pair +: 8]};
        reg [5:0] i_llr, q_llr;
        always @(posedge clk) begin
            if (write_row) weights[i_addr] <= bus_data[6*pair +: 6];
            i_llr <= weights[i_addr];
        end
        always @(posedge clk) if (enable) q_llr <= weights[{weight_bin,baseline[16*pair+8 +: 8]}];
        assign readback[6*pair +: 6] = i_llr;
        for (axis=0; axis<2; axis=axis+1) begin : component
            wire signed [7:0] v = baseline[16*pair+8*axis +: 8];
            reg [5:0] classical;
            always @(posedge clk)
                classical <= v > 31 ? 6'd31 : v < -32 ? 6'd32 : v[5:0];
            assign llr[12*pair+6*axis +: 6] =
                use_model ? (axis == 0 ? i_llr : q_llr) : classical;
        end
    end endgenerate
endmodule
