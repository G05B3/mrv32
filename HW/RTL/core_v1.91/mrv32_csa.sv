//==============================================================================
// Module: mrv32_csa
//------------------------------------------------------------------------------
// Description:
//   One layer of carry-save adders: every three rows become two with the same sum. Rows
//   that are left over pass through. Used by the multipliers.
//==============================================================================

module mrv32_csa #(
    parameter integer ROWS = 3,
    parameter integer WIDTH = 64
) (
    input  logic [ROWS-1:0][WIDTH-1:0]        in,
    output logic [ROWS-ROWS/3-1:0][WIDTH-1:0] out
);
    localparam integer GROUPS = ROWS / 3;
    logic [WIDTH-1:0] a, b, c;
    always_comb begin
        for (int g = 0; g < GROUPS; g++) begin
            a = in[3*g];
            b = in[3*g+1];
            c = in[3*g+2];
            out[2*g]   = a ^ b ^ c;
            out[2*g+1] = ((a & b) | (a & c) | (b & c)) << 1;
        end
        for (int r = 3*GROUPS; r < ROWS; r++)
            out[r-GROUPS] = in[r];
    end
endmodule
