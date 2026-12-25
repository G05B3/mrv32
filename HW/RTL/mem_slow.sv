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
//
// Notes:
//   The ports have no way to refuse a request, so requests that must wait are queued here.
//   The core limits the reads it has open, but the queue for writes has no limit: this is
//   kinder to a core without a cache than real hardware would be.
//==============================================================================

import mrv32_pkg::*;

module slow_mem #(
    parameter integer LATENCY = 10,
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

    logic [ADDR_WIDTH-1:0]    a_queue [$];
    logic [ADDR_WIDTH+36-1:0] b_queue [$];   // address, data, strobes

    logic                  busy = 1'b0, is_data;
    integer                left;             // cycles until the current request is done
    logic [ADDR_WIDTH-1:0] addr;
    logic [31:0]           wdata;
    logic [3:0]            wstrb;

    always @(posedge clk) begin
        a_rvalid <= 1'b0;
        b_rvalid <= 1'b0;
        if (rst_n) begin
            if (a_valid) a_queue.push_back(a_addr);
            if (b_valid) b_queue.push_back({b_addr, b_wdata, b_wstrb});

            if (!busy && b_queue.size() > 0) begin
                {addr, wdata, wstrb} = b_queue.pop_front();
                busy = 1'b1; is_data = 1'b1; left = LATENCY;
            end else if (!busy && a_queue.size() > 0) begin
                addr = a_queue.pop_front();
                wstrb = 4'b0000;
                busy = 1'b1; is_data = 1'b0; left = LATENCY;
            end

            if (busy) begin
                left = left - 1;
                if (left == 0) begin
                    busy = 1'b0;
                    for (int i = 0; i < 4; i++)
                        if (wstrb[i]) mem[addr + i] = wdata[8*i +: 8];
                    if (is_data) begin
                        b_rdata  <= {mem[addr+3], mem[addr+2], mem[addr+1], mem[addr]};
                        b_rvalid <= (wstrb == 4'b0000);
                    end else begin
                        a_rdata  <= {mem[addr+3], mem[addr+2], mem[addr+1], mem[addr]};
                        a_rvalid <= 1'b1;
                    end
                end
            end
        end
    end
endmodule
