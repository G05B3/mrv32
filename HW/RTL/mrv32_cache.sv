//==============================================================================
// Module: mrv32_cache v1.6
//------------------------------------------------------------------------------
// Description:
//   Direct-mapped cache between one memory port of mrv32_core and a slow memory. Used for
//   instructions (wstrb tied to 0) and for data. The core works the same with or without it.
//
// Operation:
//   - One request per cycle. The first cycle reads the data and tag arrays, the second
//     compares the tag, and the answer follows: two cycles after the request
//   - Load miss: `ready` goes low, the whole line is requested, and the word the core is
//     waiting for is passed on as soon as it arrives
//   - Store: always written to the memory (write-through), and also to the cache if the
//     line is there. A store miss does not load the line. If the memory is not ready,
//     `ready` goes low until it is
//   - The request that comes in just before `ready` goes low is remembered and looked up
//     afterwards. Everything stays in order
//
// Notes:
//   - The memory always has the latest data. The other way round, the cache does not notice
//     when something else writes to the memory: the instruction cache does not see stores,
//     so programs that change their own code are not supported
//   - The arrays are used like SRAM blocks with a read and a write port, data one cycle
//     after the address. Only the valid bits need a reset
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

module mrv32_cache
    import mrv32_pkg::*;
#(
    parameter integer BYTES = 1024,      // powers of two
    parameter integer LINE_BYTES = 16
) (
    input  logic                  clk,
    input  logic                  rst_n,

    // Core
    input  logic                  valid,
    output logic                  ready,     // a request counts only while this is high
    input  logic [ADDR_WIDTH-1:0] addr,
    input  logic [31:0]           wdata,
    input  logic [3:0]            wstrb,     // 0 for a load
    output logic                  rvalid,
    output logic [31:0]           rdata,

    // Memory. A load is answered with all words of the line in order, a store is not answered
    output logic                  m_valid,
    input  logic                  m_ready,
    output logic [ADDR_WIDTH-1:0] m_addr,
    output logic [31:0]           m_wdata,
    output logic [3:0]            m_wstrb,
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

    typedef enum logic [2:0] {RUN, STORE, REQUEST, REFILL, RESUME} state_t;
    state_t state;

    typedef struct packed {
        logic [ADDR_WIDTH-1:0] addr;
        logic [31:0]           wdata;
        logic [3:0]            wstrb;
    } request_t;

    // ---------------- First cycle: look up ----------------
    request_t incoming, waiting, looked_up;  // waiting: accepted just before `ready` went low
    logic     is_waiting, accept, lookup;
    assign incoming  = {addr, wdata, wstrb};
    assign ready     = (state == RUN);
    assign accept    = valid & ready;
    assign lookup    = accept | ((state == RESUME) & is_waiting);
    assign looked_up = (state == RESUME) ? waiting : incoming;

    // Parts of an address: tag | index | word in the line | byte
    logic [TAG-1:0]    check_tag,  next_tag;
    logic [INDEX-1:0]  check_index, next_index;
    logic [OFFSET-3:0] check_word, next_word;
    logic [1:0]        check_byte, next_byte;
    assign {next_tag, next_index, next_word, next_byte} = looked_up.addr;

    // ---------------- Second cycle: compare ----------------
    request_t         check;
    logic             checking, is_store;
    logic [31:0]      read_data;
    logic [TAG-1:0]   read_tag;
    logic             read_valid;
    logic hit, miss, store_blocked;
    assign is_store      = (check.wstrb != 4'b0000);
    assign {check_tag, check_index, check_word, check_byte} = check.addr;
    assign hit           = read_valid & (read_tag == check_tag);
    assign miss          = (state == RUN) & checking & !is_store & !hit;
    assign store_blocked = (state == RUN) & checking & is_store & !m_ready;

    // ---------------- Memory ----------------
    assign m_valid = ((state == RUN) & checking & is_store) | (state == STORE) | (state == REQUEST);
    assign m_addr  = is_store ? check.addr : {check_tag, check_index, {OFFSET{1'b0}}};
    assign m_wdata = check.wdata;
    assign m_wstrb = check.wstrb;

    logic [OFFSET-3:0] beat;                 // word of the line that arrives next
    logic refill, last_beat, wanted;
    assign refill    = (state == REFILL) & m_rvalid;
    assign last_beat = &beat;
    assign wanted    = (beat == check_word);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= RUN;
            checking   <= 1'b0;
            is_waiting <= 1'b0;
            rvalid     <= 1'b0;
            line_valid <= '0;
            beat       <= '0;
        end else begin
            rvalid <= 1'b0;
            case (state)
                RUN: begin
                    is_waiting <= accept;
                    if (miss)               state <= REQUEST;
                    else if (store_blocked) state <= STORE;
                    else begin
                        rvalid   <= checking & !is_store;
                        checking <= accept;
                    end
                end
                STORE:   if (m_ready) state <= RESUME;
                REQUEST: if (m_ready) state <= REFILL;
                REFILL: if (m_rvalid) begin
                    rvalid <= wanted;
                    beat   <= beat + 1'b1;   // back at 0 after the last one
                    if (last_beat) begin
                        line_valid[check_index] <= 1'b1;
                        state <= RESUME;
                    end
                end
                default: begin               // RESUME
                    checking <= is_waiting;
                    state    <= RUN;
                end
            endcase
        end
    end

    // ---------------- Arrays ----------------
    logic store_hit;
    assign store_hit = m_valid & m_ready & is_store & hit;

    // Written by a refill or by a store
    logic [OFFSET-3:0] write_word;
    logic [31:0]       write_data;
    logic [3:0]        write_strb;
    assign write_word = refill ? beat    : check_word;
    assign write_data = refill ? m_rdata : check.wdata;
    assign write_strb = refill ? 4'b1111 : store_hit ? check.wstrb : 4'b0000;

    // A store writes the array while the next request reads it: pass its bytes on
    logic [3:0]  bypass;
    logic [31:0] bypass_data, newest_data;
    always_comb
        for (int i = 0; i < 4; i++)
            newest_data[8*i +: 8] = bypass[i] ? bypass_data[8*i +: 8] : read_data[8*i +: 8];

    always_ff @(posedge clk) begin
        if (state == RUN)                      rdata   <= newest_data;
        else if (wanted)                       rdata   <= m_rdata;
        if (state == RUN)                      waiting <= incoming;
        if (lookup & !miss & !store_blocked)   check   <= looked_up;

        if (lookup & !miss & !store_blocked) begin
            read_data   <= data_array[{next_index, next_word}];
            read_tag    <= tag_array[next_index];
            read_valid  <= line_valid[next_index];
            bypass      <= (store_hit && {next_tag, next_index, next_word} == {check_tag, check_index, check_word}) ? check.wstrb : 4'b0000;
            bypass_data <= check.wdata;
        end

        for (int i = 0; i < 4; i++)
            if (write_strb[i]) data_array[{check_index, write_word}][8*i +: 8] <= write_data[8*i +: 8];
        if (refill & last_beat) tag_array[check_index] <= check_tag;
    end
endmodule
