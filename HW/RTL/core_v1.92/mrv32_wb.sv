//==============================================================================
// Module: mrv32_wb v1.1
//------------------------------------------------------------------------------
// Description:
//   Writeback stage of the RV32I core.
//
// Responsibilities:
//   - Select final writeback data (result from MEM or load data)
//   - Generate register file write enable and data
//   - Compute next PC value
//   - Assert instr_accept to allow next instruction fetch
//
// Notes:
//   PC update occurs in this stage.
//   Only one instruction is retired at a time in bring-up mode.
//   Designed to support future pipelined execution.
//
// Author: Martim Bento
// Date  : 08/03/2026
//==============================================================================

module mrv32_wb (
    // WB-stage valid token
    input  logic        wb_valid,

    // Decoded/latched control for this instruction
    input  logic        reg_wen_in,

    input  logic [4:0]  rd_addr_in,

    // Result: load data or anything else, already chosen
    input  logic [31:0] result_in,

    // Outputs to register file write port
    output logic        rf_wen,
    output logic [4:0]  rf_waddr,
    output logic [31:0] rf_wdata,

    // Outputs to fetch / core control
    output logic        instr_accept   // commit pulse
);

  // default outputs
  always_comb begin
    rf_wen      = 1'b0;
    rf_waddr    = rd_addr_in;
    rf_wdata    = result_in;

    instr_accept = 1'b0;

    if (wb_valid) begin
      // Commit this instruction (blocking core)
      instr_accept = 1'b1;

      // Register write enable gating
      rf_wen = reg_wen_in && (rd_addr_in != 5'd0);
    end
  end

endmodule