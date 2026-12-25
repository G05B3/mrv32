//==============================================================================
// Module: slow_mem
//------------------------------------------------------------------------------
// Description:
//   Simulation memory that behaves like a chip outside the processor. Has the same ports
//   as dual_port_byte_mem, which is an ideal memory, so either can be used.
//
// Differences from dual_port_byte_mem:
//   - Instructions and data share one memory, which serves one request at a time.
//     Data goes first
//   - Every request, read or write, keeps it busy for LATENCY cycles
//   - With A_WORDS or B_WORDS > 1, a read on that port returns that many words in a row
//     (a cache line). The others follow the first one cycle apart
//   - With B_BURSTS = 1, a write is one or more words at consecutive addresses: b_write is high
//     for each and b_last for the last one, and b_wstrb may be 0. It takes LATENCY cycles for
//     the first word and one for each of the others, like a read. With B_BURSTS = 0, a request
//     with b_wstrb != 0 writes one word
//
// Notes:
//   Requests that must wait are queued here. For data there is room for B_QUEUE of them, and
//   b_ready is low when it is full. Cores before v1.6 have no such input and just send more,
//   which is accepted. The fetch unit and the cache limit instruction requests themselves.
//==============================================================================

import mrv32_pkg::*;

module slow_mem #(
    parameter integer LATENCY = 10,
    parameter integer A_WORDS = 1,
    parameter integer B_WORDS = 1,
    parameter integer B_QUEUE = 4,
    parameter bit B_BURSTS = 1'b0,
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
    output logic                  b_ready,
    input  logic [ADDR_WIDTH-1:0] b_addr,
    input  logic [31:0]           b_wdata,
    input  logic [3:0]            b_wstrb,
    input  logic                  b_write,
    input  logic                  b_last,
    output logic [31:0]           b_rdata,
    output logic                  b_rvalid
);
    logic [7:0] mem [0:MEM_BYTES-1];
    initial for (int k = 0; k < MEM_BYTES; k++) mem[k] = 8'h00;

    logic [ADDR_WIDTH-1:0]    a_queue [$];
    logic [ADDR_WIDTH+37-1:0] b_queue [$];   // is a write, address, data, strobes: one entry per word
    integer                   burst_queue [$]; // words of every request in b_queue
    integer                   sent = 0;      // words so far of the burst that is coming in
    logic                     b_is_write, is_write;
    assign b_is_write = B_BURSTS ? b_write : (b_wstrb != 4'b0000);

    initial b_ready = 1'b1;
    logic                  busy = 1'b0, is_data;
    integer                left;             // cycles until the next word
    integer                words;            // words after that one
    logic [ADDR_WIDTH-1:0] addr;
    logic [31:0]           wdata;
    logic [3:0]            wstrb;

    always @(posedge clk) begin
        a_rvalid <= 1'b0;
        b_rvalid <= 1'b0;
        if (rst_n) begin
            if (a_valid) a_queue.push_back(a_addr);
            if (b_valid) begin
                b_queue.push_back({b_is_write, b_addr, b_wdata, b_wstrb});
                sent = sent + 1;
                if (!b_is_write || !B_BURSTS || b_last) begin
                    burst_queue.push_back(sent);
                    sent = 0;
                end
            end

            if (!busy && burst_queue.size() > 0) begin
                {is_write, addr, wdata, wstrb} = b_queue.pop_front();
                busy = 1'b1; is_data = 1'b1; left = LATENCY;
                words = burst_queue.pop_front() - 1;
                if (!is_write) words = B_WORDS - 1;
            end else if (!busy && a_queue.size() > 0) begin
                addr = a_queue.pop_front();
                wstrb = 4'b0000; is_write = 1'b0;
                busy = 1'b1; is_data = 1'b0; left = LATENCY; words = A_WORDS - 1;
            end

            if (busy) begin
                left = left - 1;
                if (left == 0) begin
                    busy = (words != 0);
                    for (int i = 0; i < 4; i++)
                        if (wstrb[i]) mem[addr + i] = wdata[8*i +: 8];
                    if (is_data) begin
                        b_rdata  <= {mem[addr+3], mem[addr+2], mem[addr+1], mem[addr]};
                        b_rvalid <= !is_write;
                    end else begin
                        a_rdata  <= {mem[addr+3], mem[addr+2], mem[addr+1], mem[addr]};
                        a_rvalid <= 1'b1;
                    end
                    addr  = addr + 4;
                    if (is_write && words != 0) {is_write, addr, wdata, wstrb} = b_queue.pop_front();
                    words = words - 1;
                    left  = 1;
                end
            end
            b_ready <= (burst_queue.size() < B_QUEUE);
        end
    end
endmodule
