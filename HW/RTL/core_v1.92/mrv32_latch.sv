//==============================================================================
// Module: mrv32_latch
//------------------------------------------------------------------------------
// Description:
//   Latches with a reset: `q` follows `d` while `en` is 1 and keeps its value otherwise.
//   `en` must not have false pulses, so it should come from a mrv32_clock_gate.
//
//   Synthesis uses the ready-made cells of the library instead (HW/Synth/cells_sky130.sv).
//==============================================================================

module mrv32_latch #(
    parameter integer WIDTH = 32
) (
    input  logic             rst_n,
    input  logic             en,
    input  logic [WIDTH-1:0] d,
    output logic [WIDTH-1:0] q
);

always_latch begin
    if (!rst_n)  q = '0;
    else if (en) q = d;
end

endmodule
