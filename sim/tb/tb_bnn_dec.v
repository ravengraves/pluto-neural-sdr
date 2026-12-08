// Script testbench for kbnn_bnn_dec (script from sim/golden/bnn_dec_golden.py): loads an image over the host engine bus,
// enables the path, models the equaliser's table read port (chan_eq latency) and streams symbols; outputs are queued and
// compared in order with the expected corrected REs / frame syncs.
`timescale 1ns/1ps
module tb_bnn_dec;
    parameter integer RS = 0;                  // RS density (feature v4 ages; = bnn_dec_golden.py --rs, --ts 1)
    localparam integer MAXOPS = 300000;
    localparam integer QN = 8192;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg         h_we = 0, h_re = 0; reg [15:0] h_addr = 0; reg [31:0] h_wdata = 0;
    wire [31:0] h_rdata; wire h_rvalid;
    reg  [31:0] ctrl = 0; reg [1:0] cur_mod = 0;
    reg         ce_start = 0, ce_done = 0, ce_v = 0, ce_pilot = 0, fs_in = 0;
    reg  [7:0]  ce_sym = 0; reg [15:0] ce_u = 0, ce_w = 0; reg signed [15:0] ce_re = 0, ce_im = 0;
    reg  signed [15:0] drift = 0; reg table_filled = 0; reg [31:0] noise_acc = 0, sig_acc = 0;
    reg  signed [17:0] ce_h_re = 0, ce_h_im = 0;
    wire [7:0]  tb_addr; wire hold, active;
    wire        out_v, fs_out; wire [15:0] out_u, out_w; wire signed [15:0] out_re, out_im; wire [7:0] out_sym;
    wire [31:0] status;

    // chan_eq table read model: h_raddr <= ext_raddr (idle), h_q <= hram[h_raddr], h_rdata <= h_q
    reg [35:0] hram [0:207]; reg [7:0] m_raddr = 0; reg [35:0] m_q = 0, m_rdata = 0;
    always @(posedge clk) begin m_raddr <= tb_addr; m_q <= hram[m_raddr]; m_rdata <= m_q; end

    kbnn_bnn_dec #(.USED(624), .TANH_FILE("rtl/xnor/kbnn_tanh_q64.hex")) dut (
        .clk(clk), .rst(rst), .eng_rst(rst), .ctrl(ctrl), .cur_mod(cur_mod), .rs(RS[0]), .active(active),
        .h_we(h_we), .h_re(h_re), .h_addr(h_addr), .h_wdata(h_wdata), .h_rdata(h_rdata), .h_rvalid(h_rvalid),
        .ce_start(ce_start), .ce_sym(ce_sym), .ce_done(ce_done), .ce_v(ce_v), .ce_pilot(ce_pilot), .ce_re(ce_re), .ce_im(ce_im), .ce_w(ce_w),
        .ce_h_re(ce_h_re), .ce_h_im(ce_h_im), .noise_acc(noise_acc), .sig_acc(sig_acc),
        .fs_in(fs_in), .tb_addr(tb_addr), .tb_data(m_rdata), .drift(drift), .table_filled(table_filled), .hold(hold),
        .out_v(out_v), .out_u(out_u), .out_re(out_re), .out_im(out_im), .out_w(out_w), .out_sym(out_sym), .fs_out(fs_out),
        .status(status));

    // output queue (monitor): entries {is_fs, sym, u, re, im, w}
    reg [72:0] q [0:QN-1]; integer qw = 0, qr = 0;
    always @(posedge clk) begin
        if (out_v) begin q[qw % QN] = {1'b0, out_sym, out_u, out_re, out_im, out_w}; qw = qw + 1; end
        if (fs_out) begin q[qw % QN] = {1'b1, 72'd0}; qw = qw + 1; end
        if (out_v && fs_out) $display("FAIL: out_v and fs_out in the same clock");
    end
    // cycle accounting of one symbol: ce_done -> net_done -> replay_done
    integer t_done = 0, t_net = 0, t_rep = 0, t_hold = 0, nsym_t = 0;
    always @(posedge clk) begin
        if (ce_done) begin t_done = $time; t_hold = 0; end
        if (hold) t_hold = t_hold + 1;
        if (dut.net_done) t_net = $time;
        if (dut.replay_done) begin t_rep = $time; nsym_t = nsym_t + 1;
            $display("  symbol %0d: hold %0d clk, ce_done -> net_done %0d clk, -> replay_done %0d clk (engine cycles last group %0d)",
                     nsym_t, t_hold, (t_net - t_done) / 10, (t_rep - t_done) / 10, dut.u_eng.cycles); end
    end

    reg [127:0] prog [0:MAXOPS-1];
    integer pc, errors = 0, checks = 0, timeout, i, aux_err = 0;
    reg [7:0] op; reg [15:0] a; reg [103:0] d; reg [72:0] e;

    task bus_write(input [15:0] addr, input [31:0] data);
        begin @(negedge clk); h_we = 1; h_addr = addr; h_wdata = data; @(negedge clk); h_we = 0; end
    endtask
    task wait_free;   // the next symbol may only start when the buffer is free (as the symbol period guarantees on hardware)
        begin
            timeout = 0;
            while ((dut.bstate != 2'd0 || hold) && timeout < 200000) begin @(negedge clk); timeout = timeout + 1; end
            if (timeout >= 200000) begin $display("FAIL: buffer never freed (bstate %0d st %0d est %0d)", dut.bstate, dut.st, dut.est); errors = errors + 1; end
        end
    endtask
    task expect_entry(input is_fs, input [71:0] want);
        begin
            timeout = 0;
            while (qr == qw && timeout < 200000) begin @(negedge clk); timeout = timeout + 1; end
            checks = checks + 1;
            if (qr == qw) begin
                errors = errors + 1;
                if (errors <= 20) $display("MISSING output: expected %s %h (st %0d est %0d bstate %0d)", is_fs ? "fs" : "re", want, dut.st, dut.est, dut.bstate);
            end else begin
                e = q[qr % QN]; qr = qr + 1;
                if (e[72] !== is_fs || (!is_fs && e[71:0] !== want)) begin
                    errors = errors + 1;
                    if (errors <= 20) $display("MISMATCH: got %s sym %0d u %0d re %0d im %0d w %0d, expected %s sym %0d u %0d re %0d im %0d w %0d",
                        e[72] ? "fs" : "re", e[71:64], e[63:48], $signed(e[47:32]), $signed(e[31:16]), e[15:0],
                        is_fs ? "fs" : "re", want[71:64], want[63:48], $signed(want[47:32]), $signed(want[31:16]), want[15:0]);
                end
            end
        end
    endtask

    initial begin
        for (i = 0; i < 208; i = i + 1) hram[i] = 0;
        for (pc = 0; pc < MAXOPS; pc = pc + 1) prog[pc] = {8'hFF, 120'd0};
        $readmemh("sim/vectors/bnn_dec_prog.hex", prog);
        repeat (3) @(posedge clk);
        @(negedge clk); rst = 0;
        pc = 0;
        while (prog[pc][127:120] != 8'hFF && pc < MAXOPS) begin
            op = prog[pc][127:120]; a = prog[pc][119:104]; d = prog[pc][103:0];
            case (op)
                8'h00: bus_write(a, d[31:0]);
                8'h10: begin @(negedge clk); ctrl = d[31:0]; cur_mod = a[1:0]; @(negedge clk); end
                8'h13: begin @(negedge clk); cur_mod = a[1:0]; @(negedge clk); end
                8'h20: hram[a[7:0]] = d[35:0];
                8'h21: begin
                    wait_free;
                    @(negedge clk); ce_start = 1; ce_sym = a[7:0]; table_filled = d[80]; drift = d[79:64]; noise_acc = d[63:32]; sig_acc = d[31:0];
                    @(negedge clk); ce_start = 0;
                    repeat (20) @(negedge clk);
                end
                8'h22: begin
                    @(negedge clk); ce_v = 1; ce_u = a; ce_pilot = d[48]; ce_re = d[47:32]; ce_im = d[31:16]; ce_w = d[15:0];
                    ce_h_re = d[84:67]; ce_h_im = d[66:49];
                    @(negedge clk); ce_v = 0;
                end
                8'h23: begin repeat (4) @(negedge clk); ce_done = 1; @(negedge clk); ce_done = 0; end
                8'h24: begin @(negedge clk); fs_in = 1; @(negedge clk); fs_in = 0; end
                8'h30: expect_entry(1'b0, {d[55:48], a, d[47:32], d[31:16], d[15:0]});
                8'h31: expect_entry(1'b1, 72'd0);
                8'h32: begin                       // AUX word check (after the symbol's replay; hierarchical peek)
                    checks = checks + 1;
                    if (dut.u_eng.xmem[a[10:0]] !== d[15:0]) begin
                        errors = errors + 1; aux_err = aux_err + 1;
                        if (aux_err <= 40) $display("AUX[0x%03x] = %0d (0x%04x), expected %0d (0x%04x)", a, $signed(dut.u_eng.xmem[a[10:0]]), dut.u_eng.xmem[a[10:0]], $signed(d[15:0]), d[15:0]);
                    end
                end
                8'h40: repeat (d[31:0]) @(negedge clk);
                8'h12: begin
                    timeout = 0;
                    while (status[0] && timeout < 20000) begin @(negedge clk); timeout = timeout + 1; end
                    if (status[0]) begin $display("FAIL: engine still busy %0d clocks after disable", timeout); errors = errors + 1; end
                    else $display("  engine idle %0d clocks after disable (status %08x)", timeout, status);
                    if (qw != qr) begin $display("FAIL: %0d outputs after disable", qw - qr); errors = errors + 1; end
                end
                default: ;
            endcase
            pc = pc + 1;
        end
        repeat (200) @(negedge clk);
        if (qr != qw) begin $display("FAIL: %0d unexpected extra outputs", qw - qr); errors = errors + 1; end
        if (status[31:24] != 0) begin $display("FAIL: %0d overruns", status[31:24]); errors = errors + 1; end
        if (errors == 0) $display("PASS tb_bnn_dec: %0d checks, %0d symbols", checks, nsym_t);
        else $display("FAIL tb_bnn_dec: %0d errors in %0d checks", errors, checks);
        $finish;
    end
endmodule
