//==============================================================================
// Module: mrv32_cache v1.6
//------------------------------------------------------------------------------
// Description:
//   Cache with 1, 2 or 4 ways between one memory port of mrv32_core and a slow memory. Used for
//   instructions (wstrb tied to 0) and for data. The core works the same with or without it.
//
// Operation:
//   - One request per cycle. The first cycle only takes the address, which comes late from
//     the core. The second reads the arrays and compares the tag, and the answer follows:
//     two cycles after the request
//   - Each address belongs to one set and can be in any way of it. All ways are read and
//     compared at once. With one way this is a direct-mapped cache
//   - Load miss: `ready` goes low, the whole line is requested, and the word the core is
//     waiting for is passed on as soon as it arrives. The line replaces one that has not
//     been used for long (exactly the least recently used one with 2 ways, roughly with 4)
//   - Store: always written to the memory (write-through), and also to the cache if the
//     line is there. A store miss does not load the line. If the memory is not ready,
//     `ready` goes low until it is
//   - The request that comes in just before `ready` goes low waits and is looked up again
//     afterwards. Everything stays in order
//
// Notes:
//   - The memory always has the latest data. The other way round, the cache does not notice
//     when something else writes to the memory: the instruction cache does not see stores,
//     so programs that change their own code are not supported
//   - The data is in mrv32_cache_ram, which can be an SRAM block. Such a block takes the
//     address at the clock edge and has the data about half a cycle later. The tags are in
//     flip-flops, so there is time to look them up and compare them before that
//
// Author: Martim Bento
// Date  : 25/12/2026
//==============================================================================

module mrv32_cache
    import mrv32_pkg::*;
#(
    parameter integer BYTES = 2048,      // all three are powers of two
    parameter integer WAYS = 2,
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
    localparam integer SETS   = BYTES / LINE_BYTES / WAYS;
    localparam integer LEVELS = $clog2(WAYS);
    localparam integer WAY    = (WAYS > 1) ? LEVELS : 1;   // bits of a way number
    localparam integer OFFSET = $clog2(LINE_BYTES);
    localparam integer INDEX  = $clog2(SETS);
    localparam integer TAG    = ADDR_WIDTH - INDEX - OFFSET;

    typedef enum logic [2:0] {RUN, STORE, REQUEST, REFILL, RESUME} state_t;
    state_t state;

    typedef struct packed {
        logic [ADDR_WIDTH-1:0] addr;
        logic [31:0]           wdata;
        logic [3:0]            wstrb;
    } request_t;

    // ---------------- Requests ----------------
    // `check` is the request in its second cycle, `held` the one before it. Whether `check`
    // misses is known late in the cycle, so they always move on. After a miss the missed
    // request is therefore in `held`, and the one that came after it waits in `check`
    request_t incoming, check, held;
    logic     running, accept, lookup;
    assign running  = (state == RUN);
    assign incoming = {addr, wdata, wstrb};
    assign ready    = running;
    assign accept   = valid & ready;
    assign lookup   = accept | (state == RESUME);

    always_ff @(posedge clk)
        if (running) begin
            check <= incoming;
            held  <= check;
        end

    // The request that uses the memory and writes the arrays
    request_t current;
    logic     is_store;
    assign current  = running ? check : held;
    assign is_store = (current.wstrb != 4'b0000);

    // Parts of an address: tag | set | word in the line | byte
    logic [TAG-1:0]    check_tag,  current_tag;
    logic [INDEX-1:0]  check_set,  current_set,  read_set;
    logic [OFFSET-3:0] check_word, current_word, read_word;
    logic [1:0]        check_byte, current_byte;
    assign {check_tag, check_set, check_word, check_byte}         = check.addr;
    assign {current_tag, current_set, current_word, current_byte} = current.addr;
    assign {read_set, read_word} = running ? incoming.addr[OFFSET+INDEX-1:2] : {check_set, check_word};

    // ---------------- Second cycle: compare ----------------
    logic                  checking;         // there is a request in `check`
    logic [WAYS-1:0]       way_hit, held_hit;
    logic [WAYS-1:0][31:0] way_data;
    logic hit, miss, store_blocked, touched;
    assign hit           = |way_hit;
    assign miss          = running & checking & !is_store & !hit;
    assign store_blocked = running & checking & is_store & !m_ready;

    // ---------------- Memory ----------------
    assign m_valid = (running & checking & is_store) | (state == STORE) | (state == REQUEST);
    assign m_addr  = is_store ? current.addr : {current_tag, current_set, {OFFSET{1'b0}}};
    assign m_wdata = current.wdata;
    assign m_wstrb = current.wstrb;

    logic [OFFSET-3:0] beat;                 // word of the line that arrives next
    logic refill, last_beat, wanted;
    assign refill    = (state == REFILL) & m_rvalid;
    assign last_beat = &beat;
    assign wanted    = (beat == current_word);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= RUN;
            checking <= 1'b0;
            rvalid   <= 1'b0;
            touched  <= 1'b0;
            beat     <= '0;
        end else begin
            rvalid  <= 1'b0;
            touched <= running & checking & hit;
            case (state)
                RUN: begin
                    checking <= accept;
                    rvalid   <= checking & !is_store & hit;
                    if (miss)               state <= REQUEST;
                    else if (store_blocked) state <= STORE;
                end
                STORE:   if (m_ready) state <= RESUME;
                REQUEST: if (m_ready) state <= REFILL;
                REFILL: if (m_rvalid) begin
                    rvalid <= wanted;
                    beat   <= beat + 1'b1;   // back at 0 after the last one
                    if (last_beat) state <= RESUME;
                end
                default: state <= RUN;       // RESUME: read the arrays again for `check`
            endcase
        end
    end

    // ---------------- Which way to replace ----------------
    // A binary tree per set: every bit points to the half that was not used last. Following
    // the bits from node 1 leads to the way to replace; node n continues at 2n and 2n + 1.
    // A hit updates it one cycle later, when the request is in `held`
    logic [WAYS-1:0]  tree [0:SETS-1];       // bit 0 is not used
    logic [WAYS-1:0]  old_tree, new_tree;
    logic [WAY-1:0]   victim, hit_way, used_way;
    logic [INDEX-1:0] held_set;
    integer           victim_node, used_node;
    assign held_set = held.addr[OFFSET +: INDEX];
    assign old_tree = tree[held_set];

    always_comb begin
        hit_way = '0;
        for (int w = 0; w < WAYS; w++) if (held_hit[w]) hit_way = hit_way | WAY'(w);

        victim      = '0;
        victim_node = 1;
        for (int l = LEVELS - 1; l >= 0; l--) begin
            victim[l]   = old_tree[victim_node];
            victim_node = 2 * victim_node + (old_tree[victim_node] ? 1 : 0);
        end

        used_way  = touched ? hit_way : victim;
        new_tree  = old_tree;
        used_node = 1;
        for (int l = LEVELS - 1; l >= 0; l--) begin
            new_tree[used_node] = !used_way[l];
            used_node           = 2 * used_node + (used_way[l] ? 1 : 0);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            for (int i = 0; i < SETS; i++) tree[i] <= '0;
        else if (touched | (refill & last_beat))
            tree[held_set] <= new_tree;
    end

    // ---------------- Arrays ----------------
    // Written by a refill or by a store that hits. The ways are next to each other, so that
    // one SRAM block can hold all of them
    logic              store_done;
    logic [OFFSET-3:0] write_word;
    logic [31:0]       write_data;
    logic [WAYS-1:0]   written;
    logic [4*WAYS-1:0] way_strb;
    assign store_done = m_valid & m_ready & is_store;
    assign write_word = refill ? beat    : current_word;
    assign write_data = refill ? m_rdata : current.wdata;
    always_comb
        for (int w = 0; w < WAYS; w++) begin
            written[w]         = refill ? (victim == WAY'(w)) : store_done & (running ? way_hit[w] : held_hit[w]);
            way_strb[4*w +: 4] = written[w] ? (refill ? 4'b1111 : current.wstrb) : 4'b0000;
        end

    // Read for every request, even if the one before it misses and this one has to be
    // repeated: waiting to know that would be too slow
    mrv32_cache_ram #(.WIDTH(32 * WAYS), .WORDS(SETS * LINE_BYTES / 4)) data_ram (
        .clk(clk), .read(lookup), .raddr({read_set, read_word}), .rdata(way_data),
        .wstrb(way_strb), .waddr({current_set, write_word}), .wdata({WAYS{write_data}})
    );

    // A store writes the array while the next request reads it: pass its bytes on from `held`
    logic        just_stored;
    logic [3:0]  bypass;
    logic [31:0] hit_data, newest_data, held_data;
    assign held_data = held.wdata;
    assign bypass    = (just_stored && held.addr[ADDR_WIDTH-1:2] == check.addr[ADDR_WIDTH-1:2]) ? held.wstrb : 4'b0000;
    always_comb begin
        hit_data = 32'd0;
        for (int w = 0; w < WAYS; w++)
            if (way_hit[w]) hit_data = hit_data | way_data[w];
        for (int i = 0; i < 4; i++)
            newest_data[8*i +: 8] = bypass[i] ? held_data[8*i +: 8] : hit_data[8*i +: 8];
    end

    always_ff @(posedge clk) begin
        just_stored <= running & store_done;
        if (running) held_hit <= way_hit;
        if (running)     rdata <= newest_data;
        else if (wanted) rdata <= m_rdata;
    end

    generate
    for (genvar w = 0; w < WAYS; w++) begin : gen_way
        logic [TAG-1:0]  tag_array  [0:SETS-1];
        logic [SETS-1:0] line_valid;

        assign way_hit[w] = line_valid[check_set] & (tag_array[check_set] == check_tag);

        always_ff @(posedge clk) begin
            if (written[w] & refill & last_beat) tag_array[held_set] <= current_tag;
        end

        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n)                               line_valid <= '0;
            else if (written[w] & refill & last_beat) line_valid[held_set] <= 1'b1;
        end
    end
    endgenerate
endmodule
