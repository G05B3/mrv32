//==============================================================================
// Module: mrv32_clock_gate
//------------------------------------------------------------------------------
// Description:
//   Lets the clock through in the cycles after `en` was 1 at the rising edge.
//   The latch only follows `en` while the clock is low, so that a change of `en` during the
//   high half cannot make a short false pulse.
//
//   Synthesis uses the ready-made cell of the library instead (HW/Synth/cells_sky130.sv).
//==============================================================================

module mrv32_clock_gate (
    input  logic clk,
    input  logic en,
    output logic gclk
);

logic on;
always_latch if (!clk) on = en;
assign gclk = clk & on;

endmodule
