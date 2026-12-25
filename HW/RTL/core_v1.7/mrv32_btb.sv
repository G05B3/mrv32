//==============================================================================
// Module: mrv32_btb v1.4
//------------------------------------------------------------------------------
// Description:
//   Branch target buffer: a small direct-mapped table that remembers where recent
//   branches and jumps went, so that fetch can follow them before they are decoded.
//
// Operation:
//   - Lookup is combinational. A hit predicts taken if the 2-bit counter is 2 or 3.
//   - Only taken branches and jumps get an entry. It starts at 2 (weakly taken).
//   - Tags are partial, so another instruction can hit by accident. This only costs
//     cycles: MEM checks the direction and the target of every prediction.
//   - ENTRIES = 0 leaves out the table; nothing is ever predicted.
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

import mrv32_pkg::*;

module mrv32_btb #(
    parameter integer ENTRIES  = 16,  // power of two, at least 2 (or 0)
    parameter integer TAG_BITS = 8
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic [31:0] pc,
    output pred_t       pred,

    // Outcome of an instruction, with the prediction that was made for it
    input  logic        update,
    input  logic [31:0] update_pc,
    input  logic        update_taken,
    input  logic [31:0] update_target,
    input  pred_t       update_pred
);
generate
if (ENTRIES == 0) begin : gen_none
    assign pred = '0;
end else begin : gen_table
    localparam integer IW = $clog2(ENTRIES);

    logic [ENTRIES-1:0]    valid;
    logic [TAG_BITS-1:0]   tags     [0:ENTRIES-1];
    logic [ADDR_WIDTH-1:2] targets  [0:ENTRIES-1];
    logic [1:0]            counters [0:ENTRIES-1];

    logic [IW-1:0] rd, wr;
    logic          hit;
    assign rd  = pc[2 +: IW];
    assign wr  = update_pc[2 +: IW];
    assign hit = valid[rd] && (tags[rd] == pc[2+IW +: TAG_BITS]);

    assign pred.hit     = hit;
    assign pred.taken   = hit && counters[rd][1];
    assign pred.counter = counters[rd];
    assign pred.target  = targets[rd];

    logic [1:0] counter_next;
    always_comb begin
        if (!update_pred.hit)  counter_next = 2'd2;
        else if (update_taken) counter_next = (update_pred.counter == 2'd3) ? 2'd3 : update_pred.counter + 2'd1;
        else                   counter_next = (update_pred.counter == 2'd0) ? 2'd0 : update_pred.counter - 2'd1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                      valid     <= '0;
        else if (update && update_taken) valid[wr] <= 1'b1;
    end

    always_ff @(posedge clk) begin
        if (update && update_taken) begin
            tags[wr]    <= update_pc[2+IW +: TAG_BITS];
            targets[wr] <= update_target[ADDR_WIDTH-1:2];
        end
        if (update && (update_taken || update_pred.hit)) counters[wr] <= counter_next;
    end
end
endgenerate
endmodule
