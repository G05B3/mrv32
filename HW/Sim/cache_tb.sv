//==============================================================================
// Testbench: cache_tb
//------------------------------------------------------------------------------
// Description:
//   Tests mrv32_cache on its own (`make cachetest`): sends random requests, compares every answer
//   with a simple array, and compares the whole memory at the end, after a flush.
//
// Requests:
//   A mix of walks through arrays, which start prefetches, and accesses close to them, so that
//   loads and stores meet lines that are on their way or in the write buffer. All of it is in
//   16 KiB, so that lines replace each other all the time. Between the requests are pauses of
//   random length.
//
// Built with -DSLOW_MEM (one request at a time) or without (random delays), and with the
// parameters of the cache as parameters of this module.
//==============================================================================

module cache_tb #(
  parameter integer BYTES = 2048,
  parameter integer WAYS = 2,
  parameter bit WRITE_BUFFER = 1'b1,
  parameter bit PREFETCH = 1'b1,
  parameter integer LATENCY = 8,
  parameter integer SEED = 1,
  parameter integer REQUESTS = 100000
);
  import mrv32_pkg::*;
  localparam integer SPACE = 16 * 1024;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  logic                  valid = 0, ready, rvalid, flush = 0, dirty;
  logic [ADDR_WIDTH-1:0] addr = 0;
  logic [31:0]           wdata = 0, rdata;
  logic [3:0]            wstrb = 0;
  logic                  m_valid, m_ready, m_rvalid, m_write, m_last;
  logic [ADDR_WIDTH-1:0] m_addr;
  logic [31:0]           m_wdata, m_rdata;
  logic [3:0]            m_wstrb;

  mrv32_cache #(.BYTES(BYTES), .WAYS(WAYS), .WRITE_BUFFER(WRITE_BUFFER), .PREFETCH(PREFETCH)) cache (.*);

`ifdef SLOW_MEM
  slow_mem #(.LATENCY(LATENCY), .B_WORDS(4), .B_BURSTS(1)) mem (
`else
  random_mem #(.MAX_LATENCY(LATENCY), .B_WORDS(4), .B_BURSTS(1)) mem (
    .a_ready(),
`endif
    .clk(clk), .rst_n(rst_n),
    .a_valid(1'b0), .a_addr('0), .a_wdata(32'd0), .a_wstrb(4'd0), .a_rdata(), .a_rvalid(),
    .b_valid(m_valid & m_ready), .b_ready(m_ready), .b_addr(m_addr), .b_wdata(m_wdata), .b_wstrb(m_wstrb),
    .b_write(m_write), .b_last(m_last), .b_rdata(m_rdata), .b_rvalid(m_rvalid)
  );

  logic [31:0] model [0:SPACE/4-1];
  logic [31:0] expected [$];
  logic [31:0] want;
  integer      seed = SEED, sent = 0, errors = 0, idle = 0, loads = 0, misses = 0, caught = 0, r;
  logic        walking;
  logic [ADDR_WIDTH-1:0] walk [0:1], next_addr;

  function automatic integer random(input integer n);
    return $unsigned($random(seed)) % n;
  endfunction

  task automatic new_request();
    r = random(32);
    walking = (sent / 1000) % 3 != 0;          // phases that mostly walk, as the prefetcher expects
    if (r < (walking ? 24 : 12)) begin         // walk through one of two arrays
      walk[r & 1] = (walk[r & 1] + ((walking || r < 9) ? 4 : 16)) % SPACE;
      next_addr   = walk[r & 1];
    end else if (r < 28)                       // near one of them, mostly ahead of it
      next_addr = (walk[r & 1] + SPACE + 4 * random(20) - 16) % SPACE;
    else if (r < 30)
      next_addr = addr;                        // the last address again
    else if (r == 30 && !walking)
      next_addr = 4 * random(SPACE / 4);
    else if (walking)
      next_addr = (walk[r & 1] + 16 + 4 * random(4)) % SPACE;
    else begin
      walk[random(2)] = 4 * random(SPACE / 4);
      next_addr       = 4 * random(SPACE / 4);
    end
    addr  <= next_addr;
    wdata <= $random(seed);
    wstrb <= (random(5) < 3) ? 4'b0000 : (random(3) != 0) ? 4'b1111 : 4'(random(16));
    valid <= 1'b1;
  endtask

  initial begin
    walk[0] = 0;
    walk[1] = SPACE / 2;
    #1 for (int i = 0; i < SPACE / 4; i++) begin
      model[i] = $random(seed);
      for (int b = 0; b < 4; b++) mem.mem[4*i + b] = model[i][8*b +: 8];
    end
    repeat (3) @(posedge clk);
    rst_n <= 1;
    while (sent < REQUESTS) begin
      @(posedge clk);
      if (valid && ready) begin
        sent = sent + 1;
        if (wstrb == 0) expected.push_back(model[addr/4]);
        for (int b = 0; b < 4; b++) if (wstrb[b]) model[addr/4][8*b +: 8] = wdata[8*b +: 8];
      end
      if (!valid || ready) begin
        valid <= 1'b0;
        if (idle > 0) idle = idle - 1;
        else begin
          new_request();
          // Phases with many requests in a row, and phases with few
          r    = random(16);
          idle = (r < (((sent / 500) % 2 == 0) ? 13 : 5)) ? 0 : (r == 15) ? random(40) : random(6);
        end
      end
      flush <= (random(400) == 0);
    end
    valid <= 1'b0;
    flush <= 1'b1;
    repeat (200) @(posedge clk);
    if (dirty || expected.size() != 0) begin
      $display("not finished: dirty=%b, %0d answers missing", dirty, expected.size());
      errors = errors + 1;
    end
    for (int i = 0; i < SPACE / 4; i++)
      if ({mem.mem[4*i+3], mem.mem[4*i+2], mem.mem[4*i+1], mem.mem[4*i]} !== model[i]) errors = errors + 1;
    finish_test();
  end

  always @(posedge clk) if (rst_n) begin
    if (rvalid) begin
      loads = loads + 1;
      want  = expected.pop_front();
      if (rdata !== want) begin
        errors = errors + 1;
        if (errors < 4) $display("wrong answer at %0t: %h instead of %h", $time, rdata, want);
        if (errors > 20) finish_test();
      end
    end
    misses = misses + cache.miss;
    caught = caught + (cache.missed & cache.caught);
  end

  initial #(200 * 10 * REQUESTS) begin
    $display("stuck after %0d requests", sent);
    errors = errors + 1;
    finish_test();
  end

  task finish_test();
    $display("%s  %0d bytes, %0d ways, buffer %0d, prefetch %0d, latency %0d, seed %0d: %0d requests, %0d loads, %0d misses, %0d of them on their way, %0d errors",
             (errors == 0) ? "PASS" : "FAIL", BYTES, WAYS, WRITE_BUFFER, PREFETCH, LATENCY, SEED, sent, loads, misses, caught, errors);
    $finish;
  endtask
endmodule
