// kbnn_axi_lite_regs: minimal AXI4-Lite slave with NREG 32-bit registers (NREG need not be a power of two; AW address bits).
// Registers 0..NREG-1 are readable; writes to register i are reflected on wr_regs[i] and pulse
// wr_strobe[i]. Read data for register i comes from rd_regs[i] (the parent decides whether a
// register reads back its written value or a status). Word addressing: addr[2 +: AW].
// RB_MASK (2026-10-29 refactor; 0 = the behaviour above): registers with bit i set read back their written value from a block-RAM
// mirror of the write port (one RAMB18; rd_regs[i] is ignored), so the read mux only spans the status registers and the flops of
// written bits that no logic uses are pruned. Reads take one clock more (rvalid two clocks after the AR handshake). The mirror is
// zero at configuration but not cleared by s_axi_aresetn (wr_regs is): after an AXI reset without reconfiguration a masked
// register reads back its last written value although the logic sees 0.
`timescale 1ns/1ps
module kbnn_axi_lite_regs #(
    parameter integer NREG = 32,
    parameter integer AW   = 5,
    parameter [NREG-1:0] RB_MASK = {NREG{1'b0}},
    parameter [NREG-1:0] LOCK_MASK = {NREG{1'b0}}
) (
    input  wire        s_axi_aclk,
    input  wire        lock_words, // keep a submitted bundled-data mailbox immutable until acknowledged
    input  wire        s_axi_aresetn,
    input  wire        s_axi_awvalid,
    input  wire [15:0] s_axi_awaddr,
    input  wire [2:0]  s_axi_awprot,
    output reg         s_axi_awready,
    input  wire        s_axi_wvalid,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    output reg         s_axi_wready,
    output reg         s_axi_bvalid,
    output wire [1:0]  s_axi_bresp,
    input  wire        s_axi_bready,
    input  wire        s_axi_arvalid,
    input  wire [15:0] s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,
    output reg         s_axi_arready,
    output reg         s_axi_rvalid,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    input  wire        s_axi_rready,
    output reg  [NREG*32-1:0] wr_regs,
    output reg  [NREG-1:0]    wr_strobe,
    output wire [31:0]        wr_payload, // complete write bus, sampled with wr_strobe
    output reg                wr_fullword,  // full byte-enable write, alongside wr_strobe
    input  wire [NREG*32-1:0] rd_regs
);
    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;
    reg        aw_got, w_got;
    reg [AW-1:0] aw_addr;
    reg [31:0] w_data;
    reg [3:0]  w_strb;
    assign wr_payload = w_data;
    wire       do_write = aw_got && w_got && !s_axi_bvalid;
    always @(posedge s_axi_aclk) wr_fullword <= do_write && (&w_strb);
    // one explicit decode per register (clock enable = address match): a variable-index part-select write over the whole
    // NREG*32-bit vector made Vivado build per-bit muxes once NREG was not a power of two (2,267 LUT for 40 registers)
    genvar g;
    generate for (g = 0; g < NREG; g = g + 1) begin : g_reg
        always @(posedge s_axi_aclk) begin
            if (!s_axi_aresetn) begin wr_regs[g*32 +: 32] <= 32'd0; wr_strobe[g] <= 1'b0; end
            else begin
                wr_strobe[g] <= do_write && (aw_addr == g);
                if (do_write && (aw_addr == g) && (!LOCK_MASK[g] || !lock_words)) begin
                    if (w_strb[0]) wr_regs[g*32 +  0 +: 8] <= w_data[7:0];
                    if (w_strb[1]) wr_regs[g*32 +  8 +: 8] <= w_data[15:8];
                    if (w_strb[2]) wr_regs[g*32 + 16 +: 8] <= w_data[23:16];
                    if (w_strb[3]) wr_regs[g*32 + 24 +: 8] <= w_data[31:24];
                end
            end
        end
    end endgenerate
    wire locked_write = LOCK_MASK[aw_addr] && lock_words;
    // read mux: registers beyond NREG (and RB_MASK registers) read as zero here
    reg [31:0] rd_mux; integer i;
    always @(*) begin
        rd_mux = 32'd0;
        for (i = 0; i < NREG; i = i + 1) if (s_axi_araddr[2 +: AW] == i && !RB_MASK[i]) rd_mux = rd_regs[i*32 +: 32];
    end
    // RB_MASK: write mirror (block RAM, byte writes) read at the AR address. s_axi_rdata still captures rd_mux in the AR cycle (the
    // clock-crossing status paths end at s_axi_rdata_reg, false-path constraint in kbnn_modem_constr.xdc) and takes the mirror word one
    // clock later for an RB_MASK register
    localparam integer RB = (RB_MASK != {NREG{1'b0}}) ? 1 : 0;
    wire [31:0] rb_q;
    reg         rb_pend, rb_sel;
    generate if (RB) begin : g_rb
        (* ram_style = "block" *) reg [31:0] rb [0:(1 << AW) - 1];
        integer k;
        initial for (k = 0; k < (1 << AW); k = k + 1) rb[k] = 32'd0;
        reg [31:0] q;
        always @(posedge s_axi_aclk) begin
            if (do_write && !locked_write) begin
                if (w_strb[0]) rb[aw_addr][7:0]   <= w_data[7:0];
                if (w_strb[1]) rb[aw_addr][15:8]  <= w_data[15:8];
                if (w_strb[2]) rb[aw_addr][23:16] <= w_data[23:16];
                if (w_strb[3]) rb[aw_addr][31:24] <= w_data[31:24];
            end
            q <= rb[s_axi_araddr[2 +: AW]];
        end
        assign rb_q = q;
    end else begin : g_norb
        assign rb_q = 32'd0;
    end endgenerate
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_awready <= 1'b0; s_axi_wready <= 1'b0; s_axi_bvalid <= 1'b0;
            s_axi_arready <= 1'b0; s_axi_rvalid <= 1'b0;
            aw_got <= 1'b0; w_got <= 1'b0; rb_pend <= 1'b0;
        end else begin
            // write address / data (accept independently, complete when both are present)
            s_axi_awready <= !aw_got && !s_axi_bvalid;
            s_axi_wready  <= !w_got && !s_axi_bvalid;
            if (s_axi_awvalid && s_axi_awready) begin aw_got <= 1'b1; aw_addr <= s_axi_awaddr[2 +: AW]; end
            if (s_axi_wvalid && s_axi_wready) begin w_got <= 1'b1; w_data <= s_axi_wdata; w_strb <= s_axi_wstrb; end
            if (do_write) begin s_axi_bvalid <= 1'b1; aw_got <= 1'b0; w_got <= 1'b0; end
            if (s_axi_bvalid && s_axi_bready) s_axi_bvalid <= 1'b0;
            // read
            if (!RB) begin
                s_axi_arready <= !s_axi_rvalid;
                if (s_axi_arvalid && s_axi_arready) begin
                    s_axi_rvalid <= 1'b1;
                    s_axi_rdata  <= rd_mux;
                end
            end else begin
                s_axi_arready <= !s_axi_rvalid && !rb_pend && !(s_axi_arvalid && s_axi_arready);
                rb_pend <= 1'b0;
                if (s_axi_arvalid && s_axi_arready) begin
                    rb_pend <= 1'b1; s_axi_rdata <= rd_mux;
                    rb_sel <= (s_axi_araddr[2 +: AW] < NREG) && RB_MASK[s_axi_araddr[2 +: AW]];
                end
                if (rb_pend) begin
                    s_axi_rvalid <= 1'b1;
                    if (rb_sel) s_axi_rdata <= rb_q;
                end
            end
            if (s_axi_rvalid && s_axi_rready) s_axi_rvalid <= 1'b0;
        end
    end
endmodule
