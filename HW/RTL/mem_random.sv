//==============================================================================
// Module: random_mem
//------------------------------------------------------------------------------
// Description:
//   Simulation memory for finding bugs. Has the same ports as dual_port_byte_mem and also
//   accepts a request on each port in every cycle, but each answer takes a random time
//   between 2 and MAX_LATENCY cycles, and about half of them the shortest. Answers stay in order.
//   The delays are the same in every run.
//==============================================================================

import mrv32_pkg::*;

module random_mem #(
    parameter integer MAX_LATENCY = 8,
    parameter int MEM_BYTES = 1024*1024,
    parameter int ADDR_WIDTH = $clog2(MEM_BYTES)
) (
    input  logic                  clk,
    input  logic                  rst_n,

    input  logic                  a_valid,
    input  logic [ADDR_WIDTH-1:0] a_addr,
    input  logic [31:0]           a_wdata,   // the instruction port only reads
    input  logic [3:0]            a_wstrb,
    output logic [31:0]           a_rdata,
    output logic                  a_rvalid,

    input  logic                  b_valid,
    input  logic [ADDR_WIDTH-1:0] b_addr,
    input  logic [31:0]           b_wdata,
    input  logic [3:0]            b_wstrb,
    output logic [31:0]           b_rdata,
    output logic                  b_rvalid
);
    logic [7:0] mem [0:MEM_BYTES-1];
    initial for (int k = 0; k < MEM_BYTES; k++) mem[k] = 8'h00;

    logic [63:0] a_queue [$], b_queue [$];   // earliest cycle for the answer, data
    logic [31:0] now = 0, a_due, b_due, a_word, b_word;
    integer      a_seed = 1, b_seed = 2;

    function automatic logic [31:0] delay(input logic [31:0] r);
        return r[0] ? 32'd2 : 32'd2 + (r[31:8] % (MAX_LATENCY - 1));
    endfunction

    always @(posedge clk) begin
        now = now + 1;
        a_rvalid <= 1'b0;
        b_rvalid <= 1'b0;
        if (rst_n) begin
            if (a_valid) begin
                a_due = now + delay($random(a_seed)) - 1;
                a_queue.push_back({a_due, mem[a_addr+3], mem[a_addr+2], mem[a_addr+1], mem[a_addr]});
            end
            if (b_valid && b_wstrb == 4'b0000) begin
                b_due = now + delay($random(b_seed)) - 1;
                b_queue.push_back({b_due, mem[b_addr+3], mem[b_addr+2], mem[b_addr+1], mem[b_addr]});
            end
            if (b_valid)
                for (int i = 0; i < 4; i++)
                    if (b_wstrb[i]) mem[b_addr + i] = b_wdata[8*i +: 8];

            // One answer per port and cycle, never ahead of an older one
            if (a_queue.size() > 0) begin
                {a_due, a_word} = a_queue[0];
                if (a_due <= now) begin
                    a_rdata <= a_word; a_rvalid <= 1'b1;
                    void'(a_queue.pop_front());
                end
            end
            if (b_queue.size() > 0) begin
                {b_due, b_word} = b_queue[0];
                if (b_due <= now) begin
                    b_rdata <= b_word; b_rvalid <= 1'b1;
                    void'(b_queue.pop_front());
                end
            end
        end
    end
endmodule
