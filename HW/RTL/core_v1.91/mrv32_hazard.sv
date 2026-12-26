//==============================================================================
// Module: mrv32_hzdu v1.6
//------------------------------------------------------------------------------
// Description:
//   Finds the newest value of one source register, for the instruction in ID.
//   The core has one of these per operand.
//
// Operation:
//   - Looks for the youngest older instruction that writes the register, in EX, MEM, the
//     stages between MEM and WB, and WB. Without one, the register file has the value
//   - If its result is already in a register, takes it now: `value`
//   - If it will be in a register when this instruction is in EX, says where: from_mem,
//     from_mw (first stage after MEM) or from_wb (load data)
//   - Otherwise the instruction must wait in ID: `not_ready`
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

module mrv32_hzdu #(
    parameter integer LOAD_STAGES = 2
) (
    input  logic [4:0]  rs,
    input  logic        used,       // the instruction reads this register

    // Older instructions, youngest first
    input  logic        ex_wen,
    input  logic [4:0]  ex_rd,
    input  logic        ex_late,    // no result yet at the end of EX (load, CSR, multiply, divide)
    input  logic        mem_wen,
    input  logic [4:0]  mem_rd,
    input  logic        mem_load,   // no result yet at the end of MEM
    input  logic [LOAD_STAGES:1]       mw_wen,
    input  logic [LOAD_STAGES:1]       mw_load,
    input  logic [LOAD_STAGES:1][4:0]  mw_rd,
    input  logic [LOAD_STAGES:1][31:0] mw_result,
    input  logic        wb_wen,
    input  logic [4:0]  wb_rd,
    input  logic [31:0] wb_data,
    input  logic [31:0] rf_data,

    output logic [31:0] value,
    output logic        from_mem,
    output logic        from_mw,
    output logic        from_wb,
    output logic        not_ready
);
    always_comb begin
        value = rf_data;
        {from_mem, from_mw, from_wb, not_ready} = 4'b0000;

        // From the oldest to the youngest, so that the youngest one wins
        if (used && rs != 5'd0) begin
            if (wb_wen && wb_rd == rs) value = wb_data;
            for (int k = LOAD_STAGES; k >= 1; k--)
                if (mw_wen[k] && mw_rd[k] == rs) begin
                    value     = mw_result[k];
                    from_wb   = mw_load[k] && (k == LOAD_STAGES);
                    not_ready = mw_load[k] && (k != LOAD_STAGES);
                end
            if (mem_wen && mem_rd == rs)
                {from_mem, from_mw, from_wb, not_ready} = {1'b0, !mem_load, 1'b0, mem_load};
            if (ex_wen && ex_rd == rs)
                {from_mem, from_mw, from_wb, not_ready} = {!ex_late, 1'b0, 1'b0, ex_late};
            // Then EX can simply OR all sources
            if (from_mem || from_mw || from_wb) value = 32'd0;
        end
    end
endmodule
