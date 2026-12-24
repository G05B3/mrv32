//==============================================================================
// Module: mrv32_fetch v1.3
//------------------------------------------------------------------------------
// Description:
//   Instruction fetch unit for MRV32.
//
// Responsibilities:
//   - Request sequential instructions, one per cycle
//   - Buffer responses while the pipeline is stalled
//   - Restart immediately at a new address on a flush
//
// Operation:
//   - A flush empties the buffer and requests the new target in the same cycle.
//     Requests already in the memory cannot be recalled, so their responses are
//     counted in `drop` and thrown away when they arrive.
//   - After a flush everything is sequential, so the PC of the next delivered
//     instruction is a simple counter (`pc_head`).
//   - A response goes straight to the pipeline if the buffer is empty.
//
// Memory assumptions:
//   - Requests are always accepted; responses come back in order, at least one
//     cycle after the request.
//
// Author: Martim Bento
// Date  : 24/12/2026
//==============================================================================

import mrv32_pkg::*;

module mrv32_fetch #(
    parameter integer DEPTH = 8   // power of two
) (
    input  logic                  clk,
    input  logic                  rst_n,

    output logic                  a_valid,
    output logic [ADDR_WIDTH-1:0] a_addr,
    output logic [31:0]           a_wdata,
    output logic [3:0]            a_wstrb,
    input  logic [31:0]           a_rdata,
    input  logic                  a_rvalid,

    input  logic                  flush,
    input  logic [31:0]           flush_target,
    input  logic                  stall,       // the pipeline cannot take an instruction

    output logic [31:0]           instr,
    output logic [31:0]           pc,
    output logic                  instr_valid
);
    localparam integer PW = $clog2(DEPTH);

    logic [31:0]   buffer [0:DEPTH-1];
    logic [PW-1:0] rd_ptr, wr_ptr;
    logic [PW:0]   count;                // buffered instructions
    logic [PW+1:0] inflight, drop;       // requests without a response; how many of those are stale
    logic [31:0]   pc_req, pc_head;      // next request; next delivery

    // ---------------- Request ----------------
    logic [PW+2:0] reserved;             // buffer slots in use or promised
    assign reserved = {2'b00, count} + {1'b0, inflight} - {1'b0, drop};

    logic [31:0] req_addr;
    assign req_addr = flush ? flush_target : pc_req;
    assign a_valid  = rst_n && (flush || (reserved < DEPTH));
    assign a_addr   = req_addr[ADDR_WIDTH-1:0];
    assign a_wdata  = 32'd0;
    assign a_wstrb  = WSTRB_NONE;

    // ---------------- Response / delivery ----------------
    logic response, deliver, push, pop;
    assign response    = a_rvalid && (drop == 0);
    // Bubbles must be real NOPs: hazard logic looks at the decoded fields, not at instr_valid
    assign instr       = !instr_valid ? 32'h00000013 : (count != 0) ? buffer[rd_ptr] : a_rdata;
    assign pc          = pc_head;
    assign instr_valid = ((count != 0) || response) && !flush;

    assign deliver = instr_valid && !stall;
    assign pop     = deliver && (count != 0);
    assign push    = response && !flush && !(deliver && (count == 0));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_ptr   <= '0;
            wr_ptr   <= '0;
            count    <= '0;
            inflight <= '0;
            drop     <= '0;
            pc_req   <= 32'd0;
            pc_head  <= 32'd0;
        end else begin
            if (a_valid) pc_req <= req_addr + 32'd4;
            inflight <= inflight + (a_valid ? 1'b1 : 1'b0) - (a_rvalid ? 1'b1 : 1'b0);

            if (flush) begin
                rd_ptr  <= '0;
                wr_ptr  <= '0;
                count   <= '0;
                drop    <= inflight - (a_rvalid ? 1'b1 : 1'b0);
                pc_head <= flush_target;
            end else begin
                if (a_rvalid && (drop != 0)) drop <= drop - 1'b1;
                if (push) begin
                    buffer[wr_ptr] <= a_rdata;
                    wr_ptr         <= wr_ptr + 1'b1;
                end
                if (pop)     rd_ptr  <= rd_ptr + 1'b1;
                if (deliver) pc_head <= pc_head + 32'd4;
                count <= count + (push ? 1'b1 : 1'b0) - (pop ? 1'b1 : 1'b0);
            end
        end
    end
endmodule
