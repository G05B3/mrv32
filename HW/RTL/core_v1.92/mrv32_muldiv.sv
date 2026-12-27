//==============================================================================
// Module: mrv32_muldiv v1.9
//------------------------------------------------------------------------------
// Description:
//   Sequential unit for DIV, DIVU, REM and REMU (one quotient bit per cycle) and, with
//   MUL = 1, also for MUL, MULH, MULHSU and MULHU (8 bits of op2 per cycle).
//   Both use the same registers, since only one instruction is in MEM.
//
// Division:
//   - Works like long division. Each step shifts the next bit of the dividend into the
//     remainder and subtracts the divisor if it fits; that gives one quotient bit.
//     `low` starts as the dividend: its bits move out on the left as the quotient
//     moves in on the right.
//   - Signed operands are made positive first, and the result gets its sign at the end.
//   - Special cases required by the ISA need no extra steps. Division by zero: the divisor
//     always fits, so the quotient is all ones and the remainder is the dividend. Only the
//     sign change of the quotient must be skipped. -2^31 / -1: the quotient is 2^31, which
//     reads as -2^31, and the remainder is 0.
//
// Multiplication:
//   - Long multiplication, 8 rows (op1 times one bit of op2) per cycle, starting with the
//     lowest byte. A step takes two cycles, but the next one starts after the first:
//     1. Carry-save adders reduce the 8 rows to 2, which are stored.
//     2. Those are added to what is left of the previous steps, `high`. The lowest 8 bits of
//        that sum are final and move into `low` from the left.
//   - op1 gets a 33rd bit that is its sign, or 0 if it is unsigned. If op2 is signed, its
//     top bit counts as -2^31, so the last row is subtracted: inverted, plus 1.
//
// `request` stays high until `done`: 34 cycles for a division, 6 for a multiplication,
// whatever the operands are.
//
// Author: Martim Bento
// Date  : 26/12/2026
//==============================================================================

module mrv32_muldiv #(
    parameter bit MUL = 1'b1       // 0: divisions only
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        request,
    input  logic        hold,      // the result cannot leave yet: keep it
    input  logic [2:0]  funct3,
    input  logic [31:0] op1,       // operands: stay the same until `done`
    input  logic [31:0] op2,

    output logic        done,
    output logic [31:0] result
);
    typedef enum logic [1:0] {IDLE, DIVIDE, MULTIPLY, FINISHED} state_t;
    state_t state;

    logic [4:0]  count;
    logic [32:0] high;                   // remainder, or upper part of the product
    logic [31:0] low;                    // quotient, or lower part of the product
    logic [31:0] divisor_abs;
    logic        negate;                 // the result needs its sign changed

    logic is_mul, is_signed, is_rem;     // DIV = 100, DIVU = 101, REM = 110, REMU = 111
    assign is_mul    = MUL && !funct3[2];
    assign is_signed = !funct3[0];
    assign is_rem    = funct3[1];

    // ---------------- Division step ----------------
    logic [32:0] shifted, difference;
    logic        fits;
    assign shifted    = {high[31:0], low[31]};
    assign difference = shifted - {1'b0, divisor_abs};
    assign fits       = !difference[32];

    // ---------------- Multiplication step ----------------
    logic [40:0] sum;
    if (MUL) begin : gen_mul
        localparam logic [2:0] MULH = 3'b001, MULHSU = 3'b010; // MUL = 000, MULHU = 011
        logic        active, subtract;
        logic [32:0] multiplicand;
        logic [7:0]  bits;
        // Without a multiplication everything is 0, so that the adders do not switch for nothing
        assign active       = request && is_mul;
        assign multiplicand = active ? {op1[31] && (funct3 == MULH || funct3 == MULHSU), op1} : 33'd0;
        assign bits         = op2[8*count[1:0] +: 8];
        assign subtract     = active && bits[7] && (count[1:0] == 2'd3) && (funct3 == MULH);

        logic [40:0] row;                // op1 with its sign repeated on the left
        assign row = {{8{multiplicand[32]}}, multiplicand};

        logic [7:0][40:0] rows;
        always_comb begin
            for (int i = 0; i < 8; i++)
                rows[i] = bits[i] ? row << i : 41'd0;
            if (subtract)
                rows[7] = ~(row << 7);
        end

        // Carry-save adders turn three numbers into two without waiting for carries (see mrv32_csa)
        logic [5:0][40:0] layer1;
        logic [3:0][40:0] layer2;
        logic [2:0][40:0] layer3;
        logic [1:0][40:0] layer4;
        mrv32_csa #(.ROWS(8), .WIDTH(41)) csa1(.in(rows),   .out(layer1));
        mrv32_csa #(.ROWS(6), .WIDTH(41)) csa2(.in(layer1), .out(layer2));
        mrv32_csa #(.ROWS(4), .WIDTH(41)) csa3(.in(layer2), .out(layer3));
        mrv32_csa #(.ROWS(3), .WIDTH(41)) csa4(.in(layer3), .out(layer4));

        logic [40:0] saved0, saved1;
        always_ff @(posedge clk) if (active) begin
            saved0 <= layer4[0];
            saved1 <= {layer4[1][40:1], subtract}; // carries: the lowest bit is free for the + 1 of the subtraction
        end

        logic [2:0][40:0] parts;
        logic [1:0][40:0] total;
        assign parts = {(count == 5'd1) ? 41'd0 : {{8{high[32]}}, high}, saved1, saved0};
        mrv32_csa #(.ROWS(3), .WIDTH(41)) csa5(.in(parts), .out(total));
        assign sum = total[0] + total[1];
    end else begin : gen_no_mul
        assign sum = 41'd0;
    end

    // ---------------- Result ----------------
    logic [31:0] magnitude;
    assign magnitude = (is_mul ? (funct3 != 3'b000) : is_rem) ? high[31:0] : low;
    assign result    = negate ? -magnitude : magnitude;
    assign done      = (state == FINISHED);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= IDLE;
            count       <= 5'd0;
            high        <= 33'd0;
            low         <= 32'd0;
            divisor_abs <= 32'd0;
            negate      <= 1'b0;
        end else begin
            case (state)
                IDLE: if (request) begin
                    if (is_mul) begin                 // the first 8 rows are being added already
                        negate      <= 1'b0;
                        count       <= 5'd1;
                        state       <= MULTIPLY;
                    end else begin
                        high        <= 33'd0;
                        low         <= (is_signed && op1[31]) ? -op1 : op1;
                        divisor_abs <= (is_signed && op2[31]) ? -op2 : op2;
                        negate      <= is_signed && (is_rem ? op1[31] : (op1[31] != op2[31]) && (op2 != 32'd0));
                        count       <= 5'd31;
                        state       <= DIVIDE;
                    end
                end
                DIVIDE: begin
                    high  <= fits ? {1'b0, difference[31:0]} : {1'b0, shifted[31:0]};
                    low   <= {low[30:0], fits};
                    count <= count - 5'd1;
                    if (count == 5'd0) state <= FINISHED;
                end
                MULTIPLY: begin
                    {high, low} <= {sum, low[31:8]};
                    count       <= count + 5'd1;
                    if (count[2]) state <= FINISHED;
                end
                default: if (!hold) begin
                    count <= 5'd0;
                    state <= IDLE;
                end
            endcase
        end
    end
endmodule
