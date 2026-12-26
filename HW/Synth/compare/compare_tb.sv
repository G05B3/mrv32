// Runs a program on the netlist of Ibex or PicoRV32 (macro IBEX or PICO) and records which signals
// switch, for compare.py. Like power_tb.sv, but with the memory protocols of these cores.
// The memory answers one cycle after the request.
`timescale 1ns/1ps
module power_tb;
    parameter real PERIOD = 4.0;
    localparam SKEW = 0.3;
    logic clk = 1'b0, rst_n = 1'b1;
    always #(PERIOD / 2) clk = ~clk;

    logic [7:0]    mem [0:1048575];
    reg   [2047:0] prog, vcd;
    integer        len = 1000, skip = 300, cycle = 0, start = -1, stop = -1;
    function automatic [31:0] word(input [31:0] a);
        // Ibex starts at the boot address + 0x80, outside the RAM: a jump to 0
        word = a[31:20] == 12'hfff ? 32'h00000067 : a[31:20] != 0 ? 32'd0 :
               {mem[{a[19:2], 2'd3}], mem[{a[19:2], 2'd2}], mem[{a[19:2], 2'd1}], mem[{a[19:2], 2'd0}]};
    endfunction

    logic        write;              // a store is accepted in this cycle
    logic [31:0] w_addr, w_data;
    logic [3:0]  w_strb;
    always @(posedge clk) begin
        cycle <= cycle + 1;
        if (rst_n && write) begin
            if (w_addr[31:20] == 0)
                for (int i = 0; i < 4; i++) if (w_strb[i]) mem[{w_addr[19:2], 2'(i)}] <= w_data[8*i +: 8];
            if (w_addr == 32'h10000030 && w_data != 0 && start < 0) start <= cycle;
            if (w_addr == 32'h10000030 && w_data == 0 && start >= 0 && stop < 0) begin
                stop <= cycle; $display("REGION %0d", cycle - start); if (len == 0) $finish;
            end
            if (w_addr == 32'h10000010) begin $display("STOPPED: exit code %0d at cycle %0d", w_data, cycle); $finish; end
        end
        if (len != 0 && start >= 0 && cycle == start + 1 + skip) begin $dumpfile(vcd); $dumpvars(0, core); end
        if (len != 0 && start >= 0 && cycle == start + 1 + skip + len) begin $display("RECORDED"); $finish; end
        if (cycle > 3000000) begin $display("STOPPED: no end"); $finish; end
    end

`ifdef IBEX
    logic        i_req, d_req, d_we, i_rvalid = 0, d_rvalid = 0;
    logic [31:0] i_addr, d_addr, d_wdata, i_rdata = 0, d_rdata = 0;
    logic [3:0]  d_be;
    ibex_core core (.clk_i(clk), .rst_ni(rst_n), .test_en_i(1'b0), .hart_id_i(32'd0), .boot_addr_i(32'hffffff00),
        .instr_req_o(i_req), .instr_gnt_i(1'b1), .instr_rvalid_i(i_rvalid), .instr_addr_o(i_addr), .instr_rdata_i(i_rdata), .instr_err_i(1'b0),
        .data_req_o(d_req), .data_gnt_i(1'b1), .data_rvalid_i(d_rvalid), .data_we_o(d_we), .data_be_o(d_be), .data_addr_o(d_addr),
        .data_wdata_o(d_wdata), .data_rdata_i(d_rdata), .data_err_i(1'b0),
        .irq_software_i(1'b0), .irq_timer_i(1'b0), .irq_external_i(1'b0), .irq_fast_i(15'd0), .irq_nm_i(1'b0),
        .debug_req_i(1'b0), .fetch_enable_i(1'b1), .alert_minor_o(), .alert_major_o(), .core_sleep_o());
    assign {write, w_addr, w_data, w_strb} = {d_req & d_we, d_addr, d_wdata, d_be};
    always @(posedge clk) begin
        i_rvalid <= #SKEW rst_n & i_req;
        d_rvalid <= #SKEW rst_n & d_req;
        if (i_req)         i_rdata <= #SKEW word(i_addr);
        if (d_req & !d_we) d_rdata <= #SKEW word(d_addr);
    end
`else
    logic        valid, ready = 0;
    logic [31:0] addr, wdata, rdata = 0;
    logic [3:0]  wstrb;
    picorv32 core (.clk(clk), .resetn(rst_n), .mem_valid(valid), .mem_ready(ready), .mem_addr(addr), .mem_wdata(wdata),
        .mem_wstrb(wstrb), .mem_rdata(rdata), .pcpi_wr(1'b0), .pcpi_rd(32'd0), .pcpi_wait(1'b0), .pcpi_ready(1'b0), .irq(32'd0));
    assign {write, w_addr, w_data, w_strb} = {valid & !ready & (wstrb != 0), addr, wdata, wstrb};
    always @(posedge clk) begin
        ready <= #SKEW rst_n & valid & !ready;
        if (valid & !ready) rdata <= #SKEW word(addr);
    end
`endif

    initial begin
        for (int i = 0; i < 1048576; i++) mem[i] = 8'h00;
        void'($value$plusargs("PROG=%s", prog));
        void'($value$plusargs("VCD=%s", vcd));
        void'($value$plusargs("LEN=%d", len));
        void'($value$plusargs("SKIP=%d", skip));
        $readmemh(prog, mem);
        #SKEW rst_n = 1'b0;
        repeat (6) @(posedge clk);
        #SKEW rst_n = 1'b1;
    end
endmodule
