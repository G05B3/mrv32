//==============================================================================
// Testbench: gate_tb
//------------------------------------------------------------------------------
// Runs the RTL core and its gate-level netlist (renamed mrv32_core_gates) side by
// side on one program, and compares their outputs and registers in every cycle. No gate delays:
// this checks function, not timing. Driven by gatesim.sh.
//
// Plusargs: PROG=<hex> MAX_CYCLES=<n>
//==============================================================================
module gate_tb;
  import mrv32_pkg::*;

  localparam integer OUT_BITS = 2*(1 + ADDR_WIDTH + 32 + 4) + 1 + 32 + 32 + 1;

  string  prog;
  integer max_cycles = 1000000;
  integer cycles = 0, errors = 0;
  logic   clk = 0, rst_n = 1;
  always #5 clk = ~clk;

  initial begin
    if (!$value$plusargs("PROG=%s", prog)) $fatal(1, "missing +PROG");
    void'($value$plusargs("MAX_CYCLES=%d", max_cycles));
    // Reset after the registers got their random start values: one behind a clock gate may see no
    // clock edge during reset, and then only this edge clears it
    #1 rst_n = 0;
    $readmemh(prog, mem.mem);
    repeat (5) @(posedge clk);
    #1 rst_n = 1;
  end

  logic                  a_valid, a_ready, a_rvalid, b_valid, b_ready, b_rvalid;
  logic [ADDR_WIDTH-1:0] a_addr, b_addr;
  logic [31:0]           a_wdata, a_rdata, b_wdata, b_rdata;
  logic [3:0]            a_wstrb, b_wstrb;
  logic                  illegal_instr, periph_valid, wake;
  integer                timer = 0, irq_t = 0, irq_e = 0;  // the timer of peripherals.sv, for wfi
  logic                  irq_timer = 0, irq_external = 0, irq_used = 0;  // and its interrupts
  assign wake = (timer == 0) && !irq_used;
  always @(posedge clk) begin
    if (timer != 0) timer <= timer - 1;
    if (periph_valid && periph_addr == 32'h10000040) timer <= periph_wdata;
    if (irq_t != 0) irq_t <= irq_t - 1;
    if (irq_e != 0) irq_e <= irq_e - 1;
    if (irq_t == 1) irq_timer    <= 1;
    if (irq_e == 1) irq_external <= 1;
    if (periph_valid && periph_addr == 32'h10000044) {irq_timer, irq_t, irq_used}    <= {1'b0, periph_wdata, 1'b1};
    if (periph_valid && periph_addr == 32'h10000048) {irq_external, irq_e, irq_used} <= {1'b0, periph_wdata, 1'b1};
  end
  logic [31:0]           periph_addr, periph_wdata;

  // The RTL drives the memory; the netlist only listens
`ifndef CORE_PARAMS
  `define CORE_PARAMS
`endif
  mrv32_core #(`CORE_PARAMS) rtl (
    .clk(clk), .rst_n(rst_n),
`ifdef HAS_READY  // v1.6 and later
    .a_ready(a_ready), .b_ready(b_ready),
`endif
`ifdef HAS_WAKE   // v1.9 and later
    .wake(wake),
`endif
`ifdef HAS_IRQ    // v1.92 and later
    .irq_timer(irq_timer), .irq_external(irq_external),
`endif
    .a_valid(a_valid), .a_addr(a_addr), .a_wdata(a_wdata), .a_wstrb(a_wstrb),
    .a_rdata(a_rdata), .a_rvalid(a_rvalid),
    .b_valid(b_valid), .b_addr(b_addr), .b_wdata(b_wdata), .b_wstrb(b_wstrb),
    .b_rdata(b_rdata), .b_rvalid(b_rvalid),
    .periph_valid(periph_valid), .periph_addr(periph_addr), .periph_wdata(periph_wdata),
    .illegal_instr(illegal_instr)
  );

  logic                  g_a_valid, g_b_valid, g_illegal, g_periph_valid;
  logic [ADDR_WIDTH-1:0] g_a_addr, g_b_addr;
  logic [31:0]           g_a_wdata, g_b_wdata, g_periph_addr, g_periph_wdata;
  logic [3:0]            g_a_wstrb, g_b_wstrb;

  mrv32_core_gates gates (
    .clk(clk), .rst_n(rst_n),
`ifdef HAS_READY
    .a_ready(a_ready), .b_ready(b_ready),
`endif
`ifdef HAS_WAKE   // v1.9 and later
    .wake(wake),
`endif
`ifdef HAS_IRQ    // v1.92 and later
    .irq_timer(irq_timer), .irq_external(irq_external),
`endif
    .a_valid(g_a_valid), .a_addr(g_a_addr), .a_wdata(g_a_wdata), .a_wstrb(g_a_wstrb),
    .a_rdata(a_rdata), .a_rvalid(a_rvalid),
    .b_valid(g_b_valid), .b_addr(g_b_addr), .b_wdata(g_b_wdata), .b_wstrb(g_b_wstrb),
    .b_rdata(b_rdata), .b_rvalid(b_rvalid),
    .periph_valid(g_periph_valid), .periph_addr(g_periph_addr), .periph_wdata(g_periph_wdata),
    .illegal_instr(g_illegal), .probe(probe)
  );

  // Every register, from add_probes.py: PROBES and rtl_probe
  `include "probes.svh"
  logic [PROBES-1:0] probe;
  wire  [PROBES-1:0] differ = rtl_probe ^ probe;  // X where the RTL has no defined value yet


`ifdef HAS_READY  // random delays, so that all reasons to wait occur
  random_mem #(.MEM_BYTES(MEM_BYTES), .ADDR_WIDTH(ADDR_WIDTH), .MAX_LATENCY(4)) mem (
    .a_ready(a_ready), .b_ready(b_ready),
`else
  dual_port_byte_mem #(.MEM_BYTES(MEM_BYTES), .ADDR_WIDTH(ADDR_WIDTH), .RD_LATENCY(2)) mem (
`endif
    .clk(clk), .rst_n(rst_n),
    .a_valid(a_valid), .a_addr(a_addr), .a_wdata(a_wdata), .a_wstrb(a_wstrb),
    .a_rdata(a_rdata), .a_rvalid(a_rvalid),
    .b_valid(b_valid), .b_addr(b_addr), .b_wdata(b_wdata), .b_wstrb(b_wstrb),
    .b_rdata(b_rdata), .b_rvalid(b_rvalid)
  );

  // Payloads only matter while their valid bit is set
  logic [OUT_BITS-1:0] expected, got;
  assign expected = {a_valid, b_valid, periph_valid, illegal_instr,
                     a_valid ? {a_addr, a_wstrb} : {ADDR_WIDTH+4{1'b0}},
                     b_valid ? {b_addr, b_wstrb} : {ADDR_WIDTH+4{1'b0}},
                     b_valid && b_wstrb != 0 ? b_wdata : 32'd0,
                     periph_valid ? {periph_addr, periph_wdata} : 64'd0};
  assign got      = {g_a_valid, g_b_valid, g_periph_valid, g_illegal,
                     g_a_valid ? {g_a_addr, g_a_wstrb} : {ADDR_WIDTH+4{1'b0}},
                     g_b_valid ? {g_b_addr, g_b_wstrb} : {ADDR_WIDTH+4{1'b0}},
                     g_b_valid && g_b_wstrb != 0 ? g_b_wdata : 32'd0,
                     g_periph_valid ? {g_periph_addr, g_periph_wdata} : 64'd0};

  always @(negedge clk) if (rst_n) begin
    cycles = cycles + 1;
    if (expected !== got || |differ === 1'b1) begin
      errors = errors + 1;
      if (errors <= 5) begin
        if (expected !== got) $display("MISMATCH cycle %0d: outputs: rtl %h gates %h", cycles, expected, got);
        for (int i = 0; i < PROBES; i++)
          if (differ[i] === 1'b1) $display("MISMATCH cycle %0d: register probe %0d", cycles, i);
      end
    end
    if (periph_valid && periph_addr == 32'h10000010) begin
      $display("GATES tohost=%0d cycles=%0d mismatches=%0d", periph_wdata, cycles, errors);
      $finish;
    end
    if (errors > 5 || cycles >= max_cycles) begin
      $display("GATES stopped cycles=%0d mismatches=%0d", cycles, errors);
      $finish;
    end
  end
endmodule
