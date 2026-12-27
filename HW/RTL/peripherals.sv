module sim_peripherals (
    input  logic        clk,
    input  logic        periph_valid,
    input  logic [31:0] periph_addr,
    input  logic [31:0] periph_wdata,
    output logic        tohost_fired,
    output logic        wake,          // for wfi: low while the timer runs
    output logic        irq_timer,     // interrupts, from two countdowns
    output logic        irq_external,
    output logic        counting       // one of the three is running
);

  localparam logic [31:0] UART_ADDR   = 32'h10000000;
  localparam logic [31:0] TOHOST_ADDR = 32'h10000010;
  localparam logic [31:0] BENCH_ADDR  = 32'h10000030; // timing markers, read by mrv_tb
  localparam logic [31:0] TIMER_ADDR  = 32'h10000040; // a write of N: `wake` goes low, and high again after N cycles.
                                                       // Stands in for a device that works on its own

  // A write of N > 0: the interrupt goes low, and high after N cycles, until the next write. 0 only makes it low
  localparam logic [31:0] IRQ_TIMER_ADDR    = 32'h10000044;
  localparam logic [31:0] IRQ_EXTERNAL_ADDR = 32'h10000048;

  integer timer = 0, irq_timer_left = 0, irq_external_left = 0;
  logic   irq_used = 1'b0;  // from the first use of an interrupt on, only TIMER_ADDR and interrupts end wfi
  assign wake     = (timer == 0) && !irq_used;
  assign counting = (timer != 0) || (irq_timer_left != 0) || (irq_external_left != 0);
  initial {irq_timer, irq_external} = 2'b00;

  initial tohost_fired = 1'b0;

  always @(posedge clk) begin
    if (timer != 0) timer <= timer - 1;
    if (irq_timer_left != 0)    irq_timer_left    <= irq_timer_left - 1;
    if (irq_external_left != 0) irq_external_left <= irq_external_left - 1;
    if (irq_timer_left == 1)    irq_timer    <= 1'b1;
    if (irq_external_left == 1) irq_external <= 1'b1;
    if (periph_valid) begin
        //$display("periph @ %h called with data: %h", periph_addr, periph_wdata);
      case (periph_addr)

        UART_ADDR: begin
          $write("%c", periph_wdata[7:0]);
        end

        TOHOST_ADDR: begin
            $display("\n[TOHOST] exit code: %0d", periph_wdata);
            tohost_fired <= 1'b1;
        end

        BENCH_ADDR: ;

        TIMER_ADDR: timer <= periph_wdata;

        IRQ_TIMER_ADDR: begin
          irq_timer      <= 1'b0;
          irq_timer_left <= periph_wdata;
          irq_used       <= 1'b1;
        end

        IRQ_EXTERNAL_ADDR: begin
          irq_external      <= 1'b0;
          irq_external_left <= periph_wdata;
          irq_used          <= 1'b1;
        end

        default: begin
          $display("[PERIPH] unhandled write: addr=0x%08x data=0x%08x",
                   periph_addr, periph_wdata);
        end

      endcase
    end
  end

endmodule