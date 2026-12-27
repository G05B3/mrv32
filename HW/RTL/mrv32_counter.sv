//==============================================================================
// Module: mrv32_counter
//------------------------------------------------------------------------------
// Description:
//   64-bit event counter for mcycle and minstret (see mrv32_csr).
//
// Operation:
//   - Parts of 4, 28 and 32 bits. A part only changes, and only gets a clock, when all bits
//     below it are 1. `value` is always exact
//   - A write replaces one half. As the whole counter counts or is written, a write to either
//     half also replaces the increment of that cycle
//
// Author: Martim Bento
// Date  : 27/12/2026
//==============================================================================

module mrv32_counter (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        count,
    input  logic        write_low,
    input  logic        write_high,
    input  logic [31:0] wdata,
    output logic [63:0] value
);
  logic step, carry_4, carry_32;
  assign step     = count & !write_low & !write_high;
  assign carry_4  = step & (value[3:0] == '1);
  assign carry_32 = carry_4 & (value[31:4] == '1);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      value <= 64'd0;
    end else begin
      if (step | write_low)        value[3:0]   <= write_low  ? wdata[3:0]  : value[3:0] + 4'd1;
      if (carry_4 | write_low)     value[31:4]  <= write_low  ? wdata[31:4] : value[31:4] + 28'd1;
      if (carry_32 | write_high)   value[63:32] <= write_high ? wdata       : value[63:32] + 32'd1;
    end
  end

endmodule
