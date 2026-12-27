// Runs a program on a netlist and records which signals switch, for power.py.
// Recording starts SKIP cycles after the program marks the start of REGION (bench_start), or after
// reset if REGION is 0, and lasts LEN cycles.
`timescale 1ns/1ps
module power_tb;
    parameter real PERIOD = 4.0;
    localparam SKEW = 0.3;
    logic clk = 1'b0, rst_n = 1'b1;
    always #(PERIOD / 2) clk = ~clk;

    logic        a_valid, b_valid, periph_valid, illegal;
    logic [19:0] a_addr, b_addr;
    logic [31:0] a_wdata, b_wdata, periph_addr, periph_wdata, a_rdata, b_rdata;
    logic [3:0]  a_wstrb, b_wstrb;
    logic        a_rvalid, b_rvalid, wake = 1'b1;
    mrv32_core core (.clk(clk), .rst_n(rst_n),
        .a_valid(a_valid), .a_ready(1'b1), .a_addr(a_addr), .a_wdata(a_wdata), .a_wstrb(a_wstrb), .a_rdata(a_rdata), .a_rvalid(a_rvalid),
        .b_valid(b_valid), .b_ready(1'b1), .b_addr(b_addr), .b_wdata(b_wdata), .b_wstrb(b_wstrb), .b_rdata(b_rdata), .b_rvalid(b_rvalid),
        .periph_valid(periph_valid), .periph_addr(periph_addr), .periph_wdata(periph_wdata),
`ifdef HAS_WAKE
        .wake(wake),
`endif
`ifdef HAS_IRQ
        .irq_timer(1'b0), .irq_external(1'b0),
`endif
        .illegal_instr(illegal));

    logic [7:0]    mem [0:1048575];
    reg   [2047:0] prog, vcd;
    integer        len = 1000, skip = 300, region = 1, timer = 0, cycle = 0, start = -1;
    initial begin
        for (int i = 0; i < 1048576; i++) mem[i] = 8'h00;
        void'($value$plusargs("PROG=%s", prog));
        void'($value$plusargs("VCD=%s", vcd));
        void'($value$plusargs("LEN=%d", len));
        void'($value$plusargs("SKIP=%d", skip));
        void'($value$plusargs("REGION=%d", region));
        $readmemh(prog, mem);
        // Reset only after the registers got their random start values: a clock gate may give
        // them no clock edge during reset, and then they are cleared by its falling edge alone
        #SKEW rst_n = 1'b0;
        repeat (6) @(posedge clk);
        #SKEW rst_n = 1'b1;
    end

    // Data comes two cycles after the request. Inputs change a little after the clock edge.
    logic        a_valid_1 = 1'b0, b_valid_1 = 1'b0;
    logic [31:0] a_data_1 = '0, b_data_1 = '0;
    initial {a_rvalid, b_rvalid, a_rdata, b_rdata} = '0;
    always @(posedge clk) begin
        cycle <= cycle + 1;
        if (rst_n) begin
            a_valid_1 <= a_valid;
            b_valid_1 <= b_valid & (b_wstrb == 4'b0000);
            if (a_valid) a_data_1 <= {mem[a_addr+3], mem[a_addr+2], mem[a_addr+1], mem[a_addr]};
            if (b_valid) b_data_1 <= {mem[b_addr+3], mem[b_addr+2], mem[b_addr+1], mem[b_addr]};
            if (b_valid) for (int i = 0; i < 4; i++) if (b_wstrb[i]) mem[b_addr+i] <= b_wdata[8*i +: 8];
            if (start < 0 && (region == 0 || (periph_valid && periph_addr == 32'h10000030 && periph_wdata == region))) start <= cycle;
            if (timer != 0) timer <= timer - 1;  // the timer of peripherals.sv, for wfi
            if (periph_valid && periph_addr == 32'h10000040) timer <= periph_wdata;
            if (start >= 0 && cycle == start + 1 + skip) begin $dumpfile(vcd); $dumpvars(1, core); end
            if (start >= 0 && cycle == start + 1 + skip + len) begin $display("RECORDED"); $finish; end
            if (illegal === 1'b1 || cycle > 500000) begin $display("STOPPED at cycle %0d, illegal=%b", cycle, illegal); $finish; end
        end
        wake     <= #SKEW !(timer > 1 || (periph_valid && periph_addr == 32'h10000040 && periph_wdata != 0));
        a_rvalid <= #SKEW a_valid_1;
        b_rvalid <= #SKEW b_valid_1;
        a_rdata  <= #SKEW a_data_1;
        b_rdata  <= #SKEW b_data_1;
    end
endmodule
