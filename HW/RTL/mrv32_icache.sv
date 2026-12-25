//==============================================================================
// Module: mrv32_icache v1.6
//------------------------------------------------------------------------------
// Description:
//   Direct-mapped instruction cache, between the instruction port of mrv32_core and a
//   slow memory. The core works the same with or without it.
//
// Operation:
//   - Hits: one per cycle, answered two cycles after the request. The first cycle reads
//     the data and tag arrays, the second compares the tag
//   - Miss: `ready` goes low, the whole line is requested, and the instruction the core is
//     waiting for is passed on as soon as it arrives. The request that came in while the
//     miss was detected is remembered and looked up afterwards
//   - Answers are always in order
//
// Notes:
//   - Never written by stores: programs that change their own code are not supported
//   - The arrays are read and written like SRAM blocks: one access per cycle, data one
//     cycle later. Only the valid bits need a reset
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

module mrv32_icache
    import mrv32_pkg::*;
#(
    parameter integer BYTES = 2048,      // powers of two
    parameter integer LINE_BYTES = 16
) (
    input  logic                  clk,
    input  logic                  rst_n,

    // Core
    input  logic                  valid,
    output logic                  ready,     // a request counts only while this is high
    input  logic [ADDR_WIDTH-1:0] addr,
    output logic                  rvalid,
    output logic [31:0]           rdata,

    // Memory: one request per line, answered with its words in order
    output logic                  m_valid,
    input  logic                  m_ready,
    output logic [ADDR_WIDTH-1:0] m_addr,
    input  logic                  m_rvalid,
    input  logic [31:0]           m_rdata
);
    localparam integer LINES  = BYTES / LINE_BYTES;
    localparam integer OFFSET = $clog2(LINE_BYTES);
    localparam integer INDEX  = $clog2(LINES);
    localparam integer TAG    = ADDR_WIDTH - INDEX - OFFSET;

    logic [31:0]      data_array [0:BYTES/4-1];
    logic [TAG-1:0]   tag_array  [0:LINES-1];
    logic [LINES-1:0] line_valid;

    typedef enum logic [1:0] {RUN, REQUEST, REFILL, RESUME} state_t;
    state_t state;

    // Second cycle of a lookup, and what the arrays returned for it
    logic                  check;
    logic [ADDR_WIDTH-1:0] check_addr;
    logic [31:0]           read_data;
    logic [TAG-1:0]        read_tag;
    logic                  read_valid;

    // The request accepted while a miss was detected
    logic                  waiting;
    logic [ADDR_WIDTH-1:0] waiting_addr;

    logic [OFFSET-3:0]     beat;             // word of the line that arrives next

    logic accept, hit, lookup;
    logic [ADDR_WIDTH-1:0] lookup_addr;
    assign ready       = (state == RUN);
    assign accept      = valid & ready;
    assign hit         = read_valid & (read_tag == check_addr[ADDR_WIDTH-1 -: TAG]);
    assign lookup      = accept | ((state == RESUME) & waiting);
    assign lookup_addr = (state == RESUME) ? waiting_addr : addr;

    assign m_valid = (state == REQUEST);
    assign m_addr  = {check_addr[ADDR_WIDTH-1:OFFSET], {OFFSET{1'b0}}};

    logic [INDEX-1:0] check_index;
    logic last_beat, wanted, miss;
    assign check_index = check_addr[OFFSET +: INDEX];
    assign last_beat   = &beat;
    assign wanted      = (beat == check_addr[OFFSET-1:2]);
    assign miss        = (state == RUN) & check & !hit;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= RUN;
            check      <= 1'b0;
            waiting    <= 1'b0;
            rvalid     <= 1'b0;
            line_valid <= '0;
            beat       <= '0;
        end else begin
            rvalid <= 1'b0;
            case (state)
                RUN: if (miss) begin
                    state   <= REQUEST;
                    waiting <= accept;
                end else begin
                    rvalid <= check;
                    check  <= accept;
                end
                REQUEST: if (m_ready) begin
                    state <= REFILL;
                    beat  <= '0;
                end
                REFILL: if (m_rvalid) begin
                    rvalid <= wanted;
                    beat   <= beat + 1'b1;
                    if (last_beat) begin
                        line_valid[check_index] <= 1'b1;
                        state <= RESUME;
                    end
                end
                RESUME: begin
                    check <= waiting;
                    state <= RUN;
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (state == RUN)          rdata <= read_data;
        else if (wanted)           rdata <= m_rdata;
        if (state == RUN)          waiting_addr <= addr;
        if (lookup & !miss)        check_addr <= lookup_addr;
    end

    // Arrays
    always_ff @(posedge clk) begin
        if (lookup) begin
            read_data  <= data_array[lookup_addr[OFFSET+INDEX-1:2]];
            read_tag   <= tag_array[lookup_addr[OFFSET +: INDEX]];
            read_valid <= line_valid[lookup_addr[OFFSET +: INDEX]];
        end
        if ((state == REFILL) & m_rvalid) begin
            data_array[{check_index, beat}] <= m_rdata;
            if (last_beat) tag_array[check_index] <= check_addr[ADDR_WIDTH-1 -: TAG];
        end
    end
endmodule
