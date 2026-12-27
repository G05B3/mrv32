//==============================================================================
// Module: mrv32_bru v1.0
//------------------------------------------------------------------------------
// Description:
//   Branch resolution unit.
//
// Function:
//   - Evaluates branch conditions from a comparison made in EX
//   - Generates take_branch signal
//
// Supported Branches:
//   - BEQ, BNE
//   - BLT, BGE
//   - BLTU, BGEU
//
//   - JAL, JALR (Unconditional Branches)
//
// Notes:
//   Branch resolution currently occurs in MEM stage.
//
// Author: Martim Bento
// Date  : 01/03/2026
//==============================================================================

module mrv32_bru (

    input logic [1:0] br_sel,
    input logic zero, // result of the comparison: 1 if equal, or if not less
    output logic take_branch

);


    always_comb begin
        case (br_sel)
            2'b00: take_branch = 1'b0; // not a branch
            2'b01: take_branch = 1'b1; // unconditional jump (JAL/JALR)
            2'b10: take_branch = zero; // branch (BEQ, BGE, BGEU)
            2'b11: take_branch = !zero; // branch (BNE, BLT, BLTU)
            default: take_branch = 1'b0;
        endcase
    end

endmodule