//==============================================================================
// Module: mrv32_mul v1.5
//------------------------------------------------------------------------------
// Description:
//   Pipelined 32x32 multiplier for MUL, MULH, MULHSU and MULHU.
//
// Operation:
//   - EX: four products of 16-bit halves (synthesis builds the adder trees)
//   - MEM: add them up, each shifted to its place, and select the upper or lower half
//   - A new multiplication can start every cycle. The result is ready for WB.
//   - The upper halves get a 17th bit: a copy of the sign, or 0 if the operand is
//     unsigned. That way one signed multiplier covers all four instructions.
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

module mrv32_mul (
    input  logic        clk,
    input  logic        advance,   // the instruction in EX moves to MEM

    // EX
    input  logic [2:0]  funct3,
    input  logic [31:0] op1,
    input  logic [31:0] op2,

    // MEM
    output logic [31:0] result
);
    localparam logic [2:0] MUL = 3'b000, MULH = 3'b001, MULHSU = 3'b010; // MULHU = 3'b011

    // ---------------- EX: products of the halves ----------------
    logic signed [16:0] lo1, hi1, lo2, hi2;
    assign lo1 = {1'b0, op1[15:0]};
    assign lo2 = {1'b0, op2[15:0]};
    assign hi1 = {op1[31] & (funct3 == MULH || funct3 == MULHSU), op1[31:16]};
    assign hi2 = {op2[31] & (funct3 == MULH), op2[31:16]};

    logic signed [33:0] lo_lo, lo_hi, hi_lo, hi_hi;
    logic               upper;
    always_ff @(posedge clk) begin
        if (advance) begin
            lo_lo <= lo1 * lo2;
            lo_hi <= lo1 * hi2;
            hi_lo <= hi1 * lo2;
            hi_hi <= hi1 * hi2;
            upper <= (funct3 != MUL);
        end
    end

    // ---------------- MEM: sum ----------------
    logic signed [34:0] middle;
    logic        [63:0] product;
    assign middle  = lo_hi + hi_lo;
    assign product = {hi_hi[31:0], lo_lo[31:0]} + {{13{middle[34]}}, middle, 16'd0};
    assign result  = upper ? product[63:32] : product[31:0];
endmodule
