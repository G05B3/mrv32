//==============================================================================
// Module: mrv32_div v1.5
//------------------------------------------------------------------------------
// Description:
//   Sequential divider for DIV, DIVU, REM and REMU: one quotient bit per cycle.
//
// Operation:
//   - Works like long division. Each step shifts the next bit of the dividend into the
//     remainder and subtracts the divisor if it fits; that gives one quotient bit.
//     `quotient` starts as the dividend: its bits move out on the left as the quotient
//     moves in on the right.
//   - Signed operands are made positive first, and the result gets its sign at the end.
//   - `request` stays high until `done`, which is high for one cycle (34 cycles in total).
//
// Special cases required by the ISA need no extra steps:
//   - Division by zero: the divisor always fits, so the quotient is all ones and the
//     remainder is the dividend. Only the sign change of the quotient must be skipped.
//   - -2^31 / -1: the quotient is 2^31, which reads as -2^31, and the remainder is 0.
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

module mrv32_div (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        request,
    input  logic        hold,      // the result cannot leave yet: keep it
    input  logic [2:0]  funct3,
    input  logic [31:0] dividend,
    input  logic [31:0] divisor,

    output logic        done,
    output logic [31:0] result
);
    typedef enum logic [1:0] {IDLE, BUSY, FINISHED} state_t;
    state_t state;

    logic        is_signed, is_rem;      // DIV = 100, DIVU = 101, REM = 110, REMU = 111
    assign is_signed = !funct3[0];
    assign is_rem    = funct3[1];

    logic [4:0]  count;
    logic [31:0] remainder, quotient, divisor_abs;
    logic        negate;                 // the result needs its sign changed

    logic [32:0] shifted, difference;
    logic        fits;
    assign shifted    = {remainder, quotient[31]};
    assign difference = shifted - {1'b0, divisor_abs};
    assign fits       = !difference[32];

    logic [31:0] magnitude;
    assign magnitude = is_rem ? remainder : quotient;
    assign result    = negate ? -magnitude : magnitude;
    assign done      = (state == FINISHED);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= IDLE;
            count       <= 5'd0;
            remainder   <= 32'd0;
            quotient    <= 32'd0;
            divisor_abs <= 32'd0;
            negate      <= 1'b0;
        end else begin
            case (state)
                IDLE: if (request) begin
                    remainder   <= 32'd0;
                    quotient    <= (is_signed && dividend[31]) ? -dividend : dividend;
                    divisor_abs <= (is_signed && divisor[31])  ? -divisor  : divisor;
                    negate      <= is_signed && (is_rem ? dividend[31]
                                                        : (dividend[31] != divisor[31]) && (divisor != 32'd0));
                    count       <= 5'd31;
                    state       <= BUSY;
                end
                BUSY: begin
                    remainder <= fits ? difference[31:0] : shifted[31:0];
                    quotient  <= {quotient[30:0], fits};
                    count     <= count - 5'd1;
                    if (count == 5'd0) state <= FINISHED;
                end
                default: if (!hold) state <= IDLE;
            endcase
        end
    end
endmodule
