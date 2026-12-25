//==============================================================================
// Module: mrv32_mul v1.5
//------------------------------------------------------------------------------
// Description:
//   Pipelined 32x32 multiplier for MUL, MULH, MULHSU and MULHU.
//
// Operation:
//   - Long multiplication in binary: one row per bit of op2, which is op1 shifted to that
//     position, or 0. The product is the sum of all rows.
//   - Adding them one by one would be slow, because every addition waits for its carries.
//     A row of full adders instead turns three numbers into two with the same sum, and no
//     carry travels further than one bit (mrv32_csa). Eight such layers reduce the 34 rows
//     to 2, and only those need a real addition.
//   - The layers are split over EX and MEM. A new multiplication can start every cycle,
//     and the result is ready for WB.
//
// Signed operands:
//   - Read as unsigned, a negative x is x + 2^32. The product is then too large by the
//     other operand times 2^32, so two extra rows subtract that where needed:
//     -y * 2^32 is ~y * 2^32 + 2^32. The final + 2^32 fits in the unused bits of row 0.
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

module mrv32_mul (
    input  logic        clk,

    // EX
    input  logic        active,    // a multiplication is in EX
    input  logic [2:0]  funct3,
    input  logic [31:0] op1,
    input  logic [31:0] op2,

    // MEM
    output logic [31:0] result
);
    localparam logic [2:0] MUL = 3'b000, MULH = 3'b001, MULHSU = 3'b010; // MULHU = 3'b011

    // ---------------- EX: rows ----------------
    // Without a multiplication all rows are 0, so that the tree does not switch for nothing
    logic [31:0] op2_used;
    assign op2_used = active ? op2 : 32'd0;

    logic negative1, negative2;
    assign negative1 = active & op1[31] & (funct3 == MULH || funct3 == MULHSU);
    assign negative2 = op2_used[31] & (funct3 == MULH);

    logic [33:0][63:0] rows;
    always_comb begin
        for (int i = 0; i < 32; i++)
            rows[i] = op2_used[i] ? {32'd0, op1} << i : 64'd0;
        rows[0][33:32] = {negative1 & negative2, negative1 ^ negative2}; // how many are negative
        rows[32]       = {negative1 ? ~op2 : 32'd0, 32'd0};
        rows[33]       = {negative2 ? ~op1 : 32'd0, 32'd0};
    end

    // ---------------- EX: 34 rows to 8 ----------------
    logic [22:0][63:0] layer1;
    logic [15:0][63:0] layer2;
    logic [10:0][63:0] layer3;
    logic [7:0][63:0]  layer4, saved;
    mrv32_csa #(.ROWS(34)) csa1(.in(rows),   .out(layer1));
    mrv32_csa #(.ROWS(23)) csa2(.in(layer1), .out(layer2));
    mrv32_csa #(.ROWS(16)) csa3(.in(layer2), .out(layer3));
    mrv32_csa #(.ROWS(11)) csa4(.in(layer3), .out(layer4));

    // No enable: while the multiplication waits in EX, this is simply recalculated
    logic upper;
    always_ff @(posedge clk) begin
        saved <= layer4;
        upper <= (funct3 != MUL);
    end

    // ---------------- MEM: 8 rows to 2, then add ----------------
    logic [5:0][63:0] layer5;
    logic [3:0][63:0] layer6;
    logic [2:0][63:0] layer7;
    logic [1:0][63:0] layer8;
    mrv32_csa #(.ROWS(8)) csa5(.in(saved),  .out(layer5));
    mrv32_csa #(.ROWS(6)) csa6(.in(layer5), .out(layer6));
    mrv32_csa #(.ROWS(4)) csa7(.in(layer6), .out(layer7));
    mrv32_csa #(.ROWS(3)) csa8(.in(layer7), .out(layer8));

    logic [63:0] product;
    assign product = layer8[0] + layer8[1];
    assign result  = upper ? product[63:32] : product[31:0];
endmodule


// One layer of carry-save adders: every three rows become two with the same sum.
// Rows that are left over pass through.
module mrv32_csa #(
    parameter integer ROWS = 3
) (
    input  logic [ROWS-1:0][63:0]        in,
    output logic [ROWS-ROWS/3-1:0][63:0] out
);
    localparam integer GROUPS = ROWS / 3;
    logic [63:0] a, b, c;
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
