//==============================================================================
// Module: mrv32_fetch v1.91
//------------------------------------------------------------------------------
// Description:
//   Instruction fetch unit for MRV32.
//
// Responsibilities:
//   - Request instructions along the predicted path, one per cycle
//   - Buffer responses while the pipeline is stalled
//   - Restart immediately at a new address on a flush
//
// Operation:
//   - Each request is looked up in the BTB one cycle later, just in time to choose the
//     next request: a branch that is predicted correctly costs no cycles.
//   - A request takes the next slot of a circular buffer. The slot gets its prediction
//     one cycle later and its instruction when the memory responds.
//   - A flush empties the buffer and requests the new target in the same cycle.
//     Requests already in the memory cannot be recalled, so their responses are
//     counted in `drop` and thrown away when they arrive.
//   - The PC of the next delivered instruction (`pc_head`) follows the predictions.
//   - An instruction (or prediction) that arrives for the slot being delivered goes
//     straight to the pipeline. It is only stored if the pipeline does not take it.
//
// Memory assumptions:
//   - A request counts only while a_ready is high. It may change until then.
//   - Responses come back in order, at least one cycle after the request.
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

import mrv32_pkg::*;

module mrv32_fetch #(
    parameter integer DEPTH = 4,  // power of two
    parameter integer BTB_ENTRIES = 16,
    parameter bit     BTB_LATCHES = 1'b1
) (
    input  logic                  clk,
    input  logic                  rst_n,

    output logic                  a_valid,
    input  logic                  a_ready,
    output logic [ADDR_WIDTH-1:0] a_addr,
    output logic [31:0]           a_wdata,
    output logic [3:0]            a_wstrb,
    input  logic [31:0]           a_rdata,
    input  logic                  a_rvalid,

    input  logic                  flush,
    input  logic [31:0]           flush_target,
    input  logic                  stall,       // the pipeline cannot take an instruction

    // Branch outcomes, for the BTB
    input  logic                  update,
    input  logic [31:0]           update_pc,
    input  logic                  update_taken,
    input  logic [31:0]           update_target,
    input  pred_t                 update_pred,
    input  logic                  update_known,

    output logic [31:0]           instr,
    output logic [31:0]           pc,          // of the next instruction, even if it is not here yet
    output pred_t                 pred,
    output logic                  instr_valid,
    output logic                  idle         // buffer full and no answer on its way: the clock may stop
);
    localparam integer PW = $clog2(DEPTH);

    logic [31:0]   buffer [0:DEPTH-1];
    pred_t         preds  [0:DEPTH-1];
    logic [ADDR_WIDTH-1:2] targets [0:DEPTH-1]; // of those predicted taken
    logic [PW-1:0] req_ptr, last_ptr, wr_ptr, rd_ptr; // next request, previous request, next response, next delivery
    logic [PW:0]   used, filled;         // slots taken; slots that have their instruction
    logic [PW+1:0] inflight, drop;       // requests without a response; how many of those are stale

    // ---------------- Prediction ----------------
    logic          looking_up;           // the last request has not been predicted yet
    logic [31:0]   pc_last, pc_next;     // last request; the one after it, if not predicted taken
    logic [31:0]   next_addr;
    pred_t         btb_pred;
    logic [ADDR_WIDTH-1:2] btb_target;

    mrv32_btb #(.ENTRIES(BTB_ENTRIES), .LATCHES(BTB_LATCHES)) btb(.clk(clk), .rst_n(rst_n), .pc(pc_last), .pred(btb_pred), .target(btb_target),
        .update(update), .update_pc(update_pc), .update_taken(update_taken), .update_target(update_target),
        .update_pred(update_pred), .update_known(update_known));

    assign next_addr = (looking_up && btb_pred.taken) ? {pc_last[31:ADDR_WIDTH], btb_target, 2'b00} : pc_next;

    // ---------------- Request ----------------
    logic [31:0] req_addr;
    logic        accepted;
    assign req_addr = flush ? flush_target : next_addr;
    assign a_valid  = rst_n && (flush || (used < DEPTH));
    assign accepted = a_valid && a_ready;
    assign a_addr   = req_addr[ADDR_WIDTH-1:0];
    assign idle     = (used == DEPTH) && (inflight == 0);
    assign a_wdata  = 32'd0;
    assign a_wstrb  = WSTRB_NONE;

    // ---------------- Response / delivery ----------------
    logic [31:0] pc_head;                // next delivery
    logic response, deliver;
    assign response    = a_rvalid && (drop == 0);
    assign instr_valid = ((filled != 0) || response) && !flush;
    assign deliver     = instr_valid && !stall;
    // Bubbles must be real NOPs: hazard logic looks at the decoded fields, not at instr_valid
    assign instr       = !instr_valid ? 32'h00000013 : (filled != 0) ? buffer[rd_ptr] : a_rdata;
    assign pc          = pc_head;

    logic                  slot_new;      // the prediction for the next delivery is only being made now
    pred_t                 slot_pred;
    logic [ADDR_WIDTH-1:2] slot_target;
    assign slot_new    = looking_up && (rd_ptr == last_ptr);
    assign slot_pred   = slot_new ? btb_pred   : preds[rd_ptr];
    assign slot_target = slot_new ? btb_target : targets[rd_ptr];
    assign pred      = instr_valid ? slot_pred : '0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            req_ptr    <= '0;
            last_ptr   <= '0;
            wr_ptr     <= '0;
            rd_ptr     <= '0;
            used       <= '0;
            filled     <= '0;
            inflight   <= '0;
            drop       <= '0;
            looking_up <= 1'b0;
            pc_last    <= 32'd0;
            pc_next    <= 32'd0;
            pc_head    <= 32'd0;
        end else begin
            looking_up <= accepted;
            if (accepted) begin
                pc_last  <= req_addr;
                pc_next  <= req_addr + 32'd4;
                last_ptr <= flush ? '0 : req_ptr;
            end else begin
                pc_next  <= req_addr;    // remember the prediction or flush until there is room
            end
            inflight <= inflight + (accepted ? 1'b1 : 1'b0) - (a_rvalid ? 1'b1 : 1'b0);

            if (flush) begin
                req_ptr <= accepted ? 1'b1 : 1'b0; // the target takes slot 0
                wr_ptr  <= '0;
                rd_ptr  <= '0;
                used    <= accepted ? 1'b1 : 1'b0;
                filled  <= '0;
                drop    <= inflight - (a_rvalid ? 1'b1 : 1'b0);
                pc_head <= flush_target;
            end else begin
                if (accepted)                req_ptr <= req_ptr + 1'b1;
                if (a_rvalid && (drop != 0)) drop    <= drop - 1'b1;
                if (response)                wr_ptr  <= wr_ptr + 1'b1;
                if (deliver) begin
                    rd_ptr  <= rd_ptr + 1'b1;
                    pc_head <= slot_pred.taken ? {pc_head[31:ADDR_WIDTH], slot_target, 2'b00} : pc_head + 32'd4;
                end
                used   <= used   + (accepted ? 1'b1 : 1'b0) - (deliver ? 1'b1 : 1'b0);
                filled <= filled + (response ? 1'b1 : 1'b0) - (deliver ? 1'b1 : 1'b0);
            end
        end
    end

    always_ff @(posedge clk) begin
        if (response && !(deliver && (filled == 0))) buffer[wr_ptr] <= a_rdata;
        if (looking_up && !(deliver && slot_new)) begin
            preds[last_ptr] <= btb_pred;
            if (btb_pred.taken) targets[last_ptr] <= btb_target;
        end
    end
endmodule
