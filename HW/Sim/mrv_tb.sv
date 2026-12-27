//==============================================================================
// Testbench: mrv_tb
//------------------------------------------------------------------------------
// Runs one program and writes a commit log: one line per retired instruction,
// in the same format as `mrv_iss --commit-log`, so the two can be compared
// line by line. Driven by Tests/mrvtest.py.
//
//   <pc> [x<rd>=<value>] [mem<size>[<addr>]=<value>]
//   END <tohost <code> | loop | illegal | limit | hang | timeout>
//   IRQ <cause>   an interrupt; the lines after it, up to its mret, are the handler
//   (hang: nothing retired for HANG_CYCLES cycles)
//
// Plusargs: PROG=<hex> LOG=<file> MAX_INSTRS=<n> MAX_CYCLES=<n> VCD=<file>
//           PIPE=<file>    what is in each pipeline stage in every cycle, for Tests/pipeline.py
//           STOP_ON_ILLEGAL=<0|1|2>  0 lets the core's own trap handler deal with it, 2 only if
//                    there is one (mtvec is not 0)
//
// Works with every core version that keeps the internal signal names used in
// the "Core probes" section.
// CORE_PARAMS (macro) sets core parameters, e.g. -DCORE_PARAMS=.ZICSR(0)
//==============================================================================
module mrv_tb #(
  parameter integer RD_LATENCY = 2   // memory read latency in cycles, at least 1
);
  import mrv32_pkg::*;

  localparam logic [31:0] TOHOST_ADDR = 32'h10000010;
  localparam integer      HANG_CYCLES = 2000;

  // ---------------- Arguments ----------------
  string  prog, log_path, vcd_path;
  integer max_instrs = 20000;
  integer max_cycles = 1000000;
  integer stop_on_illegal = 1;
  integer log_fd;

  logic clk = 0;
  logic rst_n = 0;
  always #5 clk = ~clk;

  initial begin
    if (!$value$plusargs("PROG=%s", prog))    $fatal(1, "missing +PROG");
    if (!$value$plusargs("LOG=%s", log_path)) $fatal(1, "missing +LOG");
    void'($value$plusargs("MAX_INSTRS=%d", max_instrs));
    void'($value$plusargs("MAX_CYCLES=%d", max_cycles));
    void'($value$plusargs("STOP_ON_ILLEGAL=%d", stop_on_illegal));
    if ($value$plusargs("VCD=%s", vcd_path)) begin
      $dumpfile(vcd_path);
      $dumpvars(0, mrv_tb);
    end
    log_fd = $fopen(log_path, "w");
    if (log_fd == 0) $fatal(1, "cannot open log");
    #1 $readmemh(prog, mem.mem);  // after the memory's own zero-fill
    repeat (5) @(posedge clk);
    #1 rst_n = 1;
  end

  // ---------------- DUT ----------------
  logic                  a_valid, a_ready, a_rvalid, b_valid, b_ready, b_rvalid;
  logic [ADDR_WIDTH-1:0] a_addr, b_addr;
  logic [31:0]           a_wdata, a_rdata, b_wdata, b_rdata;
  logic [3:0]            a_wstrb, b_wstrb;
  logic                  illegal_instr, periph_valid, tohost_fired, wake, irq_timer, irq_external, counting;
  logic [31:0]           periph_addr, periph_wdata;

`ifndef CORE_PARAMS
  `define CORE_PARAMS
`endif
  mrv32_core #(`CORE_PARAMS) core (
    .clk(clk), .rst_n(rst_n),
`ifdef HAS_READY  // v1.6 and later
    .a_ready(a_ready), .b_ready(b_ready),
`endif
    .a_valid(a_valid), .a_addr(a_addr), .a_wdata(a_wdata), .a_wstrb(a_wstrb),
    .a_rdata(a_rdata), .a_rvalid(a_rvalid),
    .b_valid(b_valid), .b_addr(b_addr), .b_wdata(b_wdata), .b_wstrb(b_wstrb),
    .b_rdata(b_rdata), .b_rvalid(b_rvalid),
    .periph_valid(periph_valid), .periph_addr(periph_addr), .periph_wdata(periph_wdata),
`ifdef HAS_WAKE   // v1.9 and later
    .wake(wake),
`endif
`ifdef HAS_IRQ    // v1.92 and later
    .irq_timer(irq_timer), .irq_external(irq_external),
`endif
    .illegal_instr(illegal_instr)
  );

  // A request counts when the memory is ready. Older cores do not wait for that
  logic mem_a_ready, mem_b_ready;
`ifdef HAS_READY
  localparam logic WAITS = 1'b1;
`else
  localparam logic WAITS = 1'b0;
`endif

  // Instruction port of the memory, behind the cache if there is one
  localparam integer LINE_BYTES = 16;
  logic                  ma_valid, ma_rvalid, icache_miss;
  logic [ADDR_WIDTH-1:0] ma_addr;
  logic [31:0]           ma_rdata;
`ifdef ICACHE_BYTES
  localparam integer A_WORDS = LINE_BYTES / 4;
  mrv32_cache #(.BYTES(`ICACHE_BYTES), .WAYS(`ICACHE_WAYS), .LINE_BYTES(LINE_BYTES)) icache (
    .clk(clk), .rst_n(rst_n),
`ifdef HAS_BURST
    .flush(1'b0), .dirty(), .m_write(), .m_last(),
`endif
    .valid(a_valid), .ready(a_ready), .addr(a_addr), .wdata(32'd0), .wstrb(4'd0), .rvalid(a_rvalid), .rdata(a_rdata),
    .m_valid(ma_valid), .m_ready(mem_a_ready), .m_addr(ma_addr), .m_wdata(), .m_wstrb(), .m_rvalid(ma_rvalid), .m_rdata(ma_rdata)
  );
  assign icache_miss = icache.miss;
`else
  localparam integer A_WORDS = 1;
  assign a_ready     = mem_a_ready;
  assign ma_valid    = a_valid;
  assign ma_addr     = a_addr;
  assign a_rvalid    = ma_rvalid;
  assign a_rdata     = ma_rdata;
  assign icache_miss = 1'b0;
`endif

  // The same for data
  logic                  mb_valid, mb_rvalid, dcache_miss;
  logic [ADDR_WIDTH-1:0] mb_addr;
  logic [31:0]           mb_wdata, mb_rdata;
  logic [3:0]            mb_wstrb;
  logic                  mb_write, mb_last;
`ifdef DCACHE_BYTES
  localparam integer B_WORDS = LINE_BYTES / 4;
`ifdef HAS_BURST  // v1.7 and later: write buffer and prefetch
  `ifndef DCACHE_PARAMS
    `define DCACHE_PARAMS .WRITE_BUFFER(1), .PREFETCH(1)
  `endif
  mrv32_cache #(.BYTES(`DCACHE_BYTES), .WAYS(`DCACHE_WAYS), .LINE_BYTES(LINE_BYTES), `DCACHE_PARAMS) dcache (
    .flush(periph_valid), .dirty(), .m_write(mb_write), .m_last(mb_last),
`else
  assign {mb_write, mb_last} = {|mb_wstrb, 1'b1};
  mrv32_cache #(.BYTES(`DCACHE_BYTES), .WAYS(`DCACHE_WAYS), .LINE_BYTES(LINE_BYTES)) dcache (
`endif
    .clk(clk), .rst_n(rst_n),
    .valid(b_valid), .ready(b_ready), .addr(b_addr), .wdata(b_wdata), .wstrb(b_wstrb), .rvalid(b_rvalid), .rdata(b_rdata),
    .m_valid(mb_valid), .m_ready(mem_b_ready), .m_addr(mb_addr), .m_wdata(mb_wdata), .m_wstrb(mb_wstrb),
    .m_rvalid(mb_rvalid), .m_rdata(mb_rdata)
  );
  assign dcache_miss = dcache.miss;
`else
  localparam integer B_WORDS = 1;
  assign b_ready     = mem_b_ready;
  assign mb_valid    = b_valid;
  assign mb_addr     = b_addr;
  assign mb_wdata    = b_wdata;
  assign mb_wstrb    = b_wstrb;
  assign {mb_write, mb_last} = {|b_wstrb, 1'b1};
  assign b_rvalid    = mb_rvalid;
  assign b_rdata     = mb_rdata;
  assign dcache_miss = 1'b0;
`endif

`ifdef SLOW_MEM  // one request at a time, RD_LATENCY cycles each, instructions and data together
  slow_mem #(.MEM_BYTES(MEM_BYTES), .ADDR_WIDTH(ADDR_WIDTH), .LATENCY(RD_LATENCY), .A_WORDS(A_WORDS), .B_WORDS(B_WORDS), .B_BURSTS(1)) mem (
`elsif RANDOM_MEM  // answers after a random time, RD_LATENCY cycles at most
  random_mem #(.MEM_BYTES(MEM_BYTES), .ADDR_WIDTH(ADDR_WIDTH), .MAX_LATENCY(RD_LATENCY), .A_WORDS(A_WORDS), .B_WORDS(B_WORDS), .B_BURSTS(1)) mem (
`else
  dual_port_byte_mem #(.MEM_BYTES(MEM_BYTES), .ADDR_WIDTH(ADDR_WIDTH), .RD_LATENCY(RD_LATENCY)) mem (
`endif
    .clk(clk), .rst_n(rst_n),
`ifdef SLOW_MEM
    .b_ready(mem_b_ready), .b_write(mb_write), .b_last(mb_last),
`elsif RANDOM_MEM
    .a_ready(mem_a_ready), .b_ready(mem_b_ready), .b_write(mb_write), .b_last(mb_last),
`endif
    .a_valid(ma_valid & (mem_a_ready | !WAITS)), .a_addr(ma_addr), .a_wdata(a_wdata), .a_wstrb(a_wstrb),
    .a_rdata(ma_rdata), .a_rvalid(ma_rvalid),
    .b_valid(mb_valid & (mem_b_ready | !WAITS)), .b_addr(mb_addr), .b_wdata(mb_wdata), .b_wstrb(mb_wstrb),
    .b_rdata(mb_rdata), .b_rvalid(mb_rvalid)
  );
`ifdef SLOW_MEM
  assign mem_a_ready = 1'b1;
`elsif RANDOM_MEM
`else
  assign {mem_a_ready, mem_b_ready} = 2'b11;
`endif

  sim_peripherals periph (
    .clk(clk), .periph_valid(periph_valid), .periph_addr(periph_addr),
    .periph_wdata(periph_wdata), .tohost_fired(tohost_fired), .wake(wake),
    .irq_timer(irq_timer), .irq_external(irq_external), .counting(counting)
  );

  // ---------------- Core probes ----------------
  wire        retire     = core.instr_accept;
  wire [31:0] retire_pc  = core.pc_wb;
  wire        rd_wen     = core.rf_wen;
  wire [4:0]  rd_addr    = core.rf_waddr;
  wire [31:0] rd_data    = core.rf_wdata;
  // Stores complete in MEM, some stages before they retire
  wire        store_done = core.instr_valid_mem && core.mem_wen_mem && core.lsu_done;
  wire [31:0] store_addr = core.alu_result_mem;
  wire [31:0] store_data = core.rs2_mem;
  wire [3:0]  store_strb = core.mem_wstrb_mem;

  // ---------------- Cycle breakdown ----------------
  // Every cycle either retires an instruction or is lost to one of these. What is left
  // over is lost to refetching after branches, jumps and traps (plus start-up).
  integer load_stalls = 0, store_stalls = 0, use_stalls = 0, div_stalls = 0;
  integer sleeping = 0;  // waiting in wfi; the clock of the core stands still in most of these cycles
`ifdef HAS_WAKE
  always @(posedge clk) if (rst_n && core.wfi_wait) sleeping = sleeping + 1;
`endif
`ifdef HAS_LOAD_WAIT  // v1.6 and later: a load can hold up any instruction behind it
  always @(posedge clk) if (rst_n) begin
    if (core.load_wait || (core.port_wait && core.mem_ren_mem)) load_stalls = load_stalls + 1;
    else if (core.port_wait) store_stalls = store_stalls + 1;
    else if (core.div_wait) div_stalls  = div_stalls + 1;
    else if (core.load_stall && !core.redirect) use_stalls = use_stalls + 1;
  end
`elsif HAS_LOAD_STALL  // pipelined cores (v1.1 and later)
  always @(posedge clk) if (rst_n) begin
    if (core.stall) begin
      if (core.mem_ren_mem)      load_stalls  = load_stalls + 1;
      else if (core.mem_wen_mem) store_stalls = store_stalls + 1;
      else                       div_stalls   = div_stalls + 1;
    end else if (core.load_stall && !`FLUSH_SIGNAL) use_stalls = use_stalls + 1;
  end
`endif

  integer imisses = 0, dmisses = 0;  // instruction and load misses
  always @(posedge clk) if (rst_n) begin
    if (icache_miss) imisses = imisses + 1;
    if (dcache_miss) dmisses = dmisses + 1;
  end

  // ---------------- Timed regions ----------------
  // Programs mark the part worth measuring by writing to BENCH_ADDR (SW/Lib/mrv32_bench.h).
  // Both ends are taken when the marker store retires.
  localparam logic [31:0] BENCH_ADDR = 32'h10000030;
  integer region = 0;
  integer r_cycles, r_retired, r_load, r_store, r_use, r_div, r_imiss, r_dmiss, r_sleep;

  task mark_region(input integer id);
    if (region != 0)
      $display("\nMRV_REGION id=%0d cycles=%0d instret=%0d load=%0d store=%0d load_use=%0d div=%0d imiss=%0d dmiss=%0d sleep=%0d", region,
               cycles - r_cycles, retired - r_retired, load_stalls - r_load, store_stalls - r_store,
               use_stalls - r_use, div_stalls - r_div, imisses - r_imiss, dmisses - r_dmiss, sleeping - r_sleep);
    region    = id;
    r_cycles  = cycles;
    r_retired = retired;
    r_load    = load_stalls;
    r_store   = store_stalls;
    r_use     = use_stalls;
    r_div     = div_stalls;
    r_imiss   = imisses;
    r_dmiss   = dmisses;
    r_sleep   = sleeping;
  endtask

`ifdef HAS_READY  // v1.6 and later
  // ---------------- Pipeline trace ----------------
  // <cycle>|<region>|<address requested>|<PC in ID, EX, MEM, ..., WB>|<signals that decide what moves, data request, misses>
  string  pipe_path;
  integer pipe_fd = 0;
  initial if ($value$plusargs("PIPE=%s", pipe_path)) pipe_fd = $fopen(pipe_path, "w");

  task pipe_cell(input logic there, input logic [31:0] cell_pc);
    if (there) $fwrite(pipe_fd, "%h ", cell_pc);
    else       $fwrite(pipe_fd, "- ");
  endtask

  always @(posedge clk) if (rst_n && pipe_fd != 0) begin
    $fwrite(pipe_fd, "%0d|%0d|", cycles, region);
    pipe_cell(a_valid && a_ready, core.fetch.req_addr);
    $fwrite(pipe_fd, "|");
    pipe_cell(core.iv_if_id, core.pc_id);
    pipe_cell(core.instr_valid_ex || core.illegal_ex, core.pc_ex);
    pipe_cell(core.instr_valid_mem || core.illegal_mem, core.pc_mem);
    for (int k = 1; k <= core.LOAD_STAGES; k++)
      pipe_cell(core.mw_valid[k], core.mw_pc[k]);
    pipe_cell(core.instr_valid_wb, core.pc_wb);
    $fwrite(pipe_fd, "|%b%b%b%b%b%b%b%b%b%b%b\n", core.stall, core.load_stall, core.load_wait, core.redirect,
            core.redirect || core.predict, core.fetch.deliver, core.trap,
            b_valid && b_ready, icache_miss, dcache_miss,
`ifdef HAS_SKIP  // v1.61 and later
            core.drop);
`else
            1'b0);
`endif
  end
`endif

  logic no_handler;
`ifdef HAS_TRAPS
  assign no_handler = (core.trap_vector == 32'd0);
`else
  assign no_handler = 1'b1;
`endif

  // ---------------- Commit log ----------------
  logic [99:0] st_queue [$];     // stores that have not retired yet: pc, address, data, strobes
  logic [31:0] st_pc, st_addr, st_data, last_pc;
  logic [3:0]  st_strb;
  logic        st_pending;
  integer      st_size;
  logic        irq_entered = 0;  // an interrupt was taken, but its handler has not started
  logic [31:0] irq_vector, irq_cause;
  integer      cycles = 0, retired = 0, idle = 0;
  logic        done = 0;

  task finish_run(input string reason);
    if (!done) begin
      done = 1;
      $fdisplay(log_fd, "END %s", reason);
      $fclose(log_fd);
      $display("\nMRV_STATS cycles=%0d instret=%0d load=%0d store=%0d load_use=%0d div=%0d imiss=%0d dmiss=%0d sleep=%0d end=%s", cycles, retired,
               load_stalls, store_stalls, use_stalls, div_stalls, imisses, dmisses, sleeping, reason);
      $finish;
    end
  endtask

  always @(posedge clk) if (rst_n && !done) begin
    cycles = cycles + 1;
    idle   = (retire || counting) ? 0 : idle + 1;  // a running timer ends every sleep

    if (retire) begin
      retired = retired + 1;
      st_pending = 0;
      if (st_queue.size() > 0) begin
        {st_pc, st_addr, st_data, st_strb} = st_queue[0];
        st_pending = (st_pc == retire_pc);
        if (st_pending) void'(st_queue.pop_front());
        case (st_strb)
          WSTRB_B: begin st_size = 1; st_data = {24'd0, st_data[7:0]};  end
          WSTRB_H: begin st_size = 2; st_data = {16'd0, st_data[15:0]}; end
          default: st_size = 4;
        endcase
      end
      if (irq_entered && retire_pc == irq_vector) begin
        $fwrite(log_fd, "IRQ %08x\n", irq_cause);
        irq_entered = 0;
      end
      $fwrite(log_fd, "%08x", retire_pc);
      if (rd_wen)     $fwrite(log_fd, " x%0d=%08x", rd_addr, rd_data);
      if (st_pending) $fwrite(log_fd, " mem%0d[%08x]=%08x", st_size, st_addr, st_data);
      $fwrite(log_fd, "\n");

      if (st_pending && st_addr == BENCH_ADDR && st_size == 4) mark_region(st_data);
      if (st_pending && st_addr == TOHOST_ADDR && st_size == 4)
        finish_run($sformatf("tohost %0d", st_data));
      else if (retired > 1 && retire_pc == last_pc) finish_run("loop");
      else if (retired >= max_instrs) finish_run("limit");
      last_pc = retire_pc;
    end

    if (illegal_instr && (stop_on_illegal == 1 || (stop_on_illegal == 2 && no_handler))) finish_run("illegal");
    else if (idle >= HANG_CYCLES)  finish_run("hang");
    else if (cycles >= max_cycles) finish_run("timeout");

`ifdef HAS_IRQ
    // Older instructions have not retired yet, so the log gets its line with the first one of the handler
    if (core.redirect && core.trap && core.irq_mem) begin
      irq_entered = 1;
      irq_vector  = core.trap_vector;
      irq_cause   = core.trap_cause;
    end
`endif
    if (store_done) st_queue.push_back({core.pc_mem, store_addr, store_data, store_strb});
  end
endmodule
