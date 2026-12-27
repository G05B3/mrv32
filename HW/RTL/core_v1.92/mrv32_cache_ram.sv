//==============================================================================
// Module: mrv32_cache_ram v1.6
//------------------------------------------------------------------------------
// Description:
//   The data memory of mrv32_cache: one read and one write per cycle, data one cycle after
//   the address. A module of its own so that a chip can use an SRAM block instead: for
//   SKY130 that is HW/Synth/cache_ram_sky130.sv.
//
// Notes:
//   - The cache uses `rdata` only in the cycle after `read`, and never uses bytes that were
//     written in the same cycle as they were read
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

module mrv32_cache_ram #(
    parameter integer WIDTH = 64,        // bits
    parameter integer WORDS = 256
) (
    input  logic                     clk,
    input  logic                     read,
    input  logic [$clog2(WORDS)-1:0] raddr,
    output logic [WIDTH-1:0]         rdata,
    input  logic [WIDTH/8-1:0]       wstrb,  // one bit per byte
    input  logic [$clog2(WORDS)-1:0] waddr,
    input  logic [WIDTH-1:0]         wdata
);
    logic [WIDTH-1:0] mem [0:WORDS-1];

    always_ff @(posedge clk) begin
        if (read) rdata <= mem[raddr];
        for (int i = 0; i < WIDTH/8; i++)
            if (wstrb[i]) mem[waddr][8*i +: 8] <= wdata[8*i +: 8];
    end
endmodule
