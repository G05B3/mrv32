//==============================================================================
// Module: mrv32_lsu v1.6
//------------------------------------------------------------------------------
// Description:
//   Load-Store Unit for RV32I.
//
// Operation:
//   - Request (MEM): sends every load and store in its first cycle in MEM. Several loads
//     can be on their way at the same time
//   - Response (last stage before WB): picks the byte, halfword or word out of the data
//     that arrives, and extends it. The core keeps what this needs next to each load
//
// Notes:
//   - Misaligned accesses trap in the core and never get here
//   - Only RAM is accessed: loads from other addresses return 0 without a request
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

module mrv32_lsu (
    // Request
    input  logic                  valid,
    input  logic                  is_store,
    input  logic [3:0]            size,          // WSTRB_B, WSTRB_H or WSTRB_W
    input  logic [31:0]           addr,
    input  logic [31:0]           store_data,

    output logic                  b_valid,
    output logic [ADDR_WIDTH-1:0] b_addr,
    output logic [31:0]           b_wdata,
    output logic [3:0]            b_wstrb,

    // Response
    input  logic                  rsp_expected,  // 0: the load sent no request
    input  logic [3:0]            rsp_size,
    input  logic                  rsp_unsigned,  // 1 = zero-extend, 0 = sign-extend
    input  logic [1:0]            rsp_offset,    // lowest address bits
    input  logic [31:0]           b_rdata,
    output logic [31:0]           load_data
);
    import mrv32_pkg::*;

    assign b_valid = valid & (addr < MEM_BYTES);
    assign b_addr  = {addr[ADDR_WIDTH-1:2], 2'b00}; // whole words

    // Stores: the data goes to every position it may have, the strobes pick one
    always_comb begin
        case (size)
            WSTRB_B: b_wdata = {4{store_data[7:0]}};
            WSTRB_H: b_wdata = {2{store_data[15:0]}};
            default: b_wdata = store_data;
        endcase
        b_wstrb = is_store ? (size << addr[1:0]) : WSTRB_NONE;
    end

    logic [7:0]  ld_byte;
    logic [15:0] ld_half;
    assign ld_half = rsp_offset[1] ? b_rdata[31:16] : b_rdata[15:0];
    assign ld_byte = rsp_offset[0] ? ld_half[15:8]  : ld_half[7:0];

    always_comb begin
        case (rsp_size)
            WSTRB_B: load_data = {{24{ld_byte[7]  & !rsp_unsigned}}, ld_byte};
            WSTRB_H: load_data = {{16{ld_half[15] & !rsp_unsigned}}, ld_half};
            default: load_data = b_rdata;
        endcase
        if (!rsp_expected) load_data = 32'd0;
    end
endmodule
