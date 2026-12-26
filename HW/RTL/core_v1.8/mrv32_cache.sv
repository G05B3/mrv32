//==============================================================================
// Module: mrv32_cache v1.7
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
//   - Store: written to the cache if the line is there, and always to the write buffer. A
//     store miss does not load the line
//   - Write buffer (WRITE_BUFFER = 1): collects stores to one line. It goes to the memory as
//     one burst when all of it was written, when a store to another line needs the buffer,
//     before a load gets that line from the memory, or on `flush`
//   - Prefetch (PREFETCH = 1): a load miss also fetches the next line, and so does the first
//     load that uses a prefetched line, so a loop over an array keeps going. Prefetches only
//     use the memory port when nothing else does
//   - Useless prefetches keep the memory busy. `confidence` goes up when a prefetched line is
//     used and down when one is replaced unused. If it is low, only every 16th miss tries
//   - The request that comes in just before `ready` goes low waits and is looked up again
//     afterwards. Everything stays in order
//
// Notes:
//   - The memory has the latest data once `dirty` is low. Whatever else reads the memory must
//     raise `flush` and wait for that. The other way round, the cache does not notice when
//     something else writes to the memory: the instruction cache does not see stores,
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
    parameter integer LINE_BYTES = 16,
    parameter bit WRITE_BUFFER = 1'b1,   // 0: every store goes to the memory on its own
    parameter bit PREFETCH = 1'b0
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

    input  logic                  flush,     // write the buffer to the memory
    output logic                  dirty,     // the buffer holds stores the memory does not have yet

    // Memory. A read is answered with all words of the line in order. A write is a burst of one
    // or more words at consecutive addresses, up to m_last, and is not answered
    output logic                  m_valid,
    input  logic                  m_ready,
    output logic [ADDR_WIDTH-1:0] m_addr,
    output logic [31:0]           m_wdata,
    output logic [3:0]            m_wstrb,   // can be 0 in the middle of a burst
    output logic                  m_write,
    output logic                  m_last,
    input  logic                  m_rvalid,
    input  logic [31:0]           m_rdata
);
    localparam integer SETS   = BYTES / LINE_BYTES / WAYS;
    localparam integer LEVELS = $clog2(WAYS);
    localparam integer WAY    = (WAYS > 1) ? LEVELS : 1;   // bits of a way number
    localparam integer OFFSET = $clog2(LINE_BYTES);
    localparam integer INDEX  = $clog2(SETS);
    localparam integer TAG    = ADDR_WIDTH - INDEX - OFFSET;
    localparam integer LINE   = ADDR_WIDTH - OFFSET;       // bits of a line number: tag and set
    localparam integer WORDS  = LINE_BYTES / 4;

    typedef enum logic [2:0] {RUN, STORE, REQUEST, REFILL, CATCH, REREAD, GIVE, RESUME} state_t;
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
    request_t check, held;
    logic     running, accept, lookup;
    // `check` also looks up lines to prefetch: in a cycle without a request, or while the
    // memory is busy. Then the request that waits in `check` trades places with that line
    logic            probe, swap, swapped;
    logic [LINE-1:0] next_line;              // to prefetch
    assign running  = (state == RUN);
    assign ready    = running;
    assign accept   = valid & ready;
    assign lookup   = accept | (state == REREAD) | (state == GIVE) | (state == RESUME);

    // `valid` comes late, so it only makes one choice here: without a request, `check` always
    // takes the line, whether it is going to be looked up or not
    always_ff @(posedge clk) begin
        if (running) begin
            check.addr[OFFSET-1:0] <= addr[OFFSET-1:0];
            check.wdata            <= wdata;
            check.wstrb            <= wstrb;
            held                   <= check;
        end
        if (running | swap | swapped)
            check.addr[ADDR_WIDTH-1:OFFSET] <= (running & valid) ? addr[ADDR_WIDTH-1:OFFSET] : next_line;
    end

    // The request that uses the memory and writes the arrays
    request_t current;
    logic     is_store;
    assign current  = running ? check : held;
    assign is_store = (current.wstrb != 4'b0000);

    // Parts of an address: tag | set | word in the line | byte
    logic [TAG-1:0]    check_tag;
    logic [INDEX-1:0]  check_set,  current_set,  held_set, read_set;
    logic [OFFSET-3:0] check_word, current_word, held_word, read_word;
    logic [1:0]        check_byte;
    logic [LINE-1:0]   check_line, current_line, held_line;
    assign {check_tag, check_set, check_word, check_byte} = check.addr;
    assign check_line   = check.addr[ADDR_WIDTH-1:OFFSET];
    assign current_line = current.addr[ADDR_WIDTH-1:OFFSET];
    assign held_line    = held.addr[ADDR_WIDTH-1:OFFSET];
    assign current_set  = current_line[INDEX-1:0];
    assign held_set     = held_line[INDEX-1:0];
    assign current_word = current.addr[OFFSET-1:2];
    assign held_word    = held.addr[OFFSET-1:2];
    assign {read_set, read_word} = running           ? addr[OFFSET+INDEX-1:2] :
                                   (state == REREAD) ? {held_set, held_word}           :
                                                       {check_set, check_word};

    // ---------------- Second cycle: compare ----------------
    logic                  checking;         // there is a request in `check`
    logic [WAYS-1:0]       way_hit, held_hit;
    logic [WAYS-1:0][31:0] way_data;
    logic hit, miss, touched, missed;        // the last two: one cycle later, for `held`
    assign hit  = |way_hit;
    assign miss = running & checking & !is_store & !hit;

    // ---------------- Lines from the memory ----------------
    // Lines arrive one after the other, in the order of the requests, so one word counter is
    // enough: a prefetch comes before the missed line, or after it if it was requested later
    logic [OFFSET-3:0] beat;                 // word of the line that arrives next
    logic              pf_inflight, pf_behind, pf_cancelled; // requested; after a miss; must not be used
    logic              pf_turn;              // the next word belongs to the prefetch
    logic [LINE-1:0]   pf_line;
    logic              refill, pf_fill, last_beat, first_beat;
    logic [WAY-1:0]    victim, pf_way, fill_way;
    logic [LINE-1:0]   fill_line;
    logic [INDEX-1:0]  fill_set;
    assign pf_turn    = pf_inflight & !(pf_behind & (state == REFILL));
    assign refill     = m_rvalid & !pf_turn & (state == REFILL);
    assign pf_fill    = m_rvalid & pf_turn;
    assign last_beat  = &beat;
    assign first_beat = (beat == '0);
    assign fill_way   = pf_turn ? pf_way  : victim;
    assign fill_line  = pf_turn ? pf_line : held_line;
    assign fill_set   = fill_line[INDEX-1:0];

    // The missed load wants a line that is already being prefetched
    logic caught, given, wanted;
    assign wanted = (beat == held_word) & (refill | (pf_fill & caught & !given & ((state == REQUEST) | (state == CATCH))));

    // ---------------- Write buffer ----------------
    logic                    wb_valid, draining, flushing;
    logic [LINE-1:0]         wb_line;
    logic [31:0]             wb_data [0:WORDS-1];
    logic [LINE_BYTES-1:0]   wb_strb;        // one bit per byte that was written
    logic [LINE_BYTES-1:0]   new_strb;
    logic [OFFSET-3:0]       wb_first, wb_last, drain_next, drain_word;
    logic wb_same, wb_leave, wb_merge, drain, drained, store_waits, store_done, load_waits;

    always_comb begin
        wb_first = '0;
        wb_last  = '0;
        for (int i = WORDS - 1; i >= 0; i--) if (|wb_strb[4*i +: 4]) wb_first = (OFFSET-2)'(i);
        for (int i = 0; i < WORDS; i++)      if (|wb_strb[4*i +: 4]) wb_last  = (OFFSET-2)'(i);
    end

    assign store_waits = is_store & ((running & checking) | (state == STORE));
    assign load_waits  = (state == REQUEST) & !caught & wb_valid & (wb_line == held_line);
    assign wb_same     = (wb_line == current_line);
    assign wb_leave    = draining | flushing | (&wb_strb) | !WRITE_BUFFER;    // takes no more stores
    assign wb_merge    = wb_valid & wb_same & !wb_leave;
    assign drain       = wb_valid & (wb_leave | (store_waits & !wb_same) | load_waits);
    assign drain_word  = draining ? drain_next : wb_first;
    assign drained     = drain & m_ready & (drain_word == wb_last);
    // The arrays have one write port, and words from the memory cannot wait
    assign store_done  = store_waits & !pf_fill & (!wb_valid | wb_merge | drained);
    assign dirty       = wb_valid;

    logic [3:0]  new_bytes;
    logic [31:0] new_word;
    assign new_bytes = current.wstrb;
    assign new_word  = current.wdata;
    assign new_strb  = LINE_BYTES'(new_bytes) << {current_word, 2'b00};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb_valid <= 1'b0;
            draining <= 1'b0;
            flushing <= 1'b0;
        end else begin
            if (store_done)   wb_valid <= 1'b1;
            else if (drained) wb_valid <= 1'b0;
            draining <= drain & !drained;
            flushing <= (flush | flushing) & wb_valid & !drained;
        end
    end

    always_ff @(posedge clk) begin
        if (drain & m_ready) drain_next <= drain_word + 1'b1;
        else if (drain)      drain_next <= drain_word;
        if (store_done) begin
            wb_line <= current_line;
            wb_strb <= (wb_merge ? wb_strb : '0) | new_strb;
            for (int i = 0; i < 4; i++)
                if (new_bytes[i]) wb_data[current_word][8*i +: 8] <= new_word[8*i +: 8];
        end
    end

    // ---------------- Memory port ----------------
    // The write buffer goes first, then a miss, then a prefetch
    logic pf_wanted, pf_blocked, pf_request;
    assign pf_blocked = wb_valid & (wb_line == next_line);  // the memory does not have the latest data
    assign pf_request = pf_wanted & !pf_inflight & !drain & !pf_blocked &
                        (running | (state == RESUME) | (state == REFILL));
    assign m_valid    = drain | pf_request | ((state == REQUEST) & !caught & !load_waits);
    assign m_write    = drain;
    assign m_last     = drain & (drain_word == wb_last);
    assign m_addr     = drain              ? {wb_line, drain_word, 2'b00} :
                        (state == REQUEST) ? {held_line, {OFFSET{1'b0}}} :
                                             {next_line, {OFFSET{1'b0}}};
    assign m_wdata    = wb_data[drain_word];
    assign m_wstrb    = drain ? wb_strb[4*drain_word +: 4] : 4'b0000;

    // ---------------- Control ----------------
    logic catch_done;                        // the prefetched line that `held` waits for is complete
    assign catch_done = !pf_inflight | (pf_fill & last_beat);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= RUN;
            checking <= 1'b0;
            rvalid   <= 1'b0;
            touched  <= 1'b0;
            missed   <= 1'b0;
            given    <= 1'b0;
            beat     <= '0;
        end else begin
            rvalid  <= wanted;
            touched <= running & checking & hit;
            missed  <= miss;
            if (refill | pf_fill) beat <= beat + 1'b1;   // back at 0 after the last one
            if (running)     given <= 1'b0;
            else if (wanted) given <= 1'b1;
            case (state)
                RUN: begin
                    checking <= accept;
                    rvalid   <= checking & !is_store & hit;
                    if (miss)                            state <= REQUEST;
                    else if (store_waits & !store_done)  state <= STORE;
                end
                STORE:   if (store_done) state <= RESUME;
                REQUEST: if (caught)     state <= !catch_done ? CATCH : (given | wanted) ? RESUME : REREAD;
                         else if (!drain & m_ready) state <= REFILL;
                CATCH:   if (catch_done) state <= (given | wanted) ? RESUME : REREAD;
                REFILL:  if (refill & last_beat) state <= RESUME;
                REREAD:  state <= GIVE;      // read the arrays again for `held`
                GIVE: begin                  // answer it, and read them for `check`
                    rvalid <= 1'b1;
                    state  <= RUN;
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
    logic [WAYS-1:0]  held_tree, pf_tree;
    logic [WAY-1:0]   hit_way;
    logic [INDEX-1:0] pf_set;
    assign pf_set    = pf_line[INDEX-1:0];
    assign held_tree = tree[held_set];
    assign pf_tree   = tree[pf_set];
    assign victim    = oldest(held_tree);

    function automatic logic [WAY-1:0] oldest(input logic [WAYS-1:0] bits);
        integer node;
        oldest = '0;
        node   = 1;
        for (int l = LEVELS - 1; l >= 0; l--) begin
            oldest[l] = bits[node];
            node      = 2 * node + (bits[node] ? 1 : 0);
        end
    endfunction

    function automatic logic [WAYS-1:0] use_way(input logic [WAYS-1:0] bits, input logic [WAY-1:0] way);
        integer node;
        use_way = bits;
        node    = 1;
        for (int l = LEVELS - 1; l >= 0; l--) begin
            use_way[node] = !way[l];
            node          = 2 * node + (way[l] ? 1 : 0);
        end
    endfunction

    always_comb begin
        hit_way = '0;
        for (int w = 0; w < WAYS; w++) if (held_hit[w]) hit_way = hit_way | WAY'(w);
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            for (int i = 0; i < SETS; i++) tree[i] <= '0;
        else begin
            if (touched | (refill & last_beat)) tree[held_set] <= use_way(held_tree, touched ? hit_way : victim);
            if (pf_fill & last_beat)            tree[pf_set]   <= use_way(pf_tree, pf_way);
        end
    end

    // ---------------- Prefetch ----------------
    logic            cancel_now;             // a store to the prefetched line makes its data stale
    logic [WAYS-1:0] valid_there;            // the line that is about to be replaced
    logic            lost_line;
    assign cancel_now = running & checking & is_store & (check_line == pf_line);
    logic held_fresh;                        // the line `held` hits was prefetched and not used yet
    logic lost_fresh;                        // a line like that is replaced
    generate
    if (PREFETCH) begin : gen_prefetch
        logic [SETS-1:0] fresh [0:WAYS-1];
        logic            next_valid, next_absent; // there is a line to prefetch; it is not in the cache
        logic            after_valid;             // and one more after that
        logic [LINE-1:0] after_line, new_line;
        logic            probing, present, dropped, issued, used, trigger, load_match, cancel_next;
        logic [2:0]      confidence;
        logic [3:0]      skipped;

        // ---- When ----
        assign held_fresh = touched & (held.wstrb == 4'b0000) & fresh[hit_way][held_set];
        assign used       = held_fresh | (missed & caught);
        assign trigger    = used | (missed & (confidence[2] | (&skipped)));
        assign new_line   = held_line + 1'b1;

        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                confidence <= 3'd7;
                skipped    <= 4'd0;
            end else begin
                if (missed & !caught & !confidence[2]) skipped <= skipped + 1'b1;
                if (used & !lost_fresh & (confidence != 3'd7)) confidence <= confidence + 1'b1;
                else if (lost_fresh & !used)                   confidence <= (confidence < 3'd2) ? 3'd0 : confidence - 3'd2;
            end
        end

        // ---- Is it in the cache already? ----
        // The answer is there one cycle later (`probing`). It comes late, so a line that is in
        // the cache (`present`) is only dropped in the cycle after that. A swap must be over
        // before the line that the memory is sending is complete, so it only starts before its
        // first word
        logic look;
        assign look  = next_valid & !next_absent & !probing & !present;
        assign probe = running & !valid & look;
        assign swap  = ((state == REFILL) | (state == CATCH)) & first_beat & !m_rvalid & look;

        // ---- Request ----
        assign pf_wanted = next_valid & next_absent;
        assign issued    = pf_request & m_ready;
        assign dropped   = issued | present | (pf_wanted & pf_blocked) |
                           (missed & next_valid & (held_line == next_line));
        assign cancel_next = running & checking & is_store & (check_line == next_line);
        // A load that misses waits for a line that is on its way
        assign load_match = issued ? (check_line == next_line) :
                                     (check_line == pf_line) & pf_inflight & !pf_cancelled;

        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                probing      <= 1'b0;
                present      <= 1'b0;
                swapped      <= 1'b0;
                next_valid   <= 1'b0;
                next_absent  <= 1'b0;
                after_valid  <= 1'b0;
                pf_inflight  <= 1'b0;
                pf_behind    <= 1'b0;
                pf_cancelled <= 1'b0;
                caught       <= 1'b0;
            end else begin
                probing     <= probe | swap;
                present     <= probing & hit & !dropped;
                swapped     <= swap;
                next_absent <= !dropped & (next_absent | (probing & !hit));
                next_valid  <= (next_valid & !dropped) | after_valid | trigger;
                after_valid <= (after_valid & !dropped) | (trigger & next_valid & (!dropped | after_valid));

                if (running) caught <= miss & load_match;

                if (issued)                   pf_inflight <= 1'b1;
                else if (pf_fill & last_beat) pf_inflight <= 1'b0;
                if (issued)                   pf_behind <= (state == REFILL);
                else if (state == RESUME)     pf_behind <= 1'b0;
                if (issued)                   pf_cancelled <= cancel_next;
                else if (cancel_now)          pf_cancelled <= 1'b1;
            end
        end

        always_ff @(posedge clk) begin
            if (issued) pf_line <= next_line;
            // Until the first word arrives, so that it is the way that is oldest by then
            if (pf_inflight & (!pf_turn | (first_beat & !m_rvalid))) pf_way <= oldest(pf_tree);

            // A third line replaces the second
            if (!next_valid | dropped) next_line <= after_valid ? after_line : new_line;
            else if (swap | swapped)   next_line <= check_line;
            if (trigger)               after_line <= new_line;
        end

        for (genvar w = 0; w < WAYS; w++) begin : gen_fresh
            always_ff @(posedge clk) begin
                if (held_fresh & held_hit[w])                              fresh[w][held_set] <= 1'b0;
                if ((refill | pf_fill) & last_beat & (fill_way == WAY'(w))) fresh[w][fill_set] <= pf_fill & !caught;
            end
        end
        assign lost_fresh = lost_line & fresh[fill_way][fill_set];
    end else begin : gen_no_prefetch
        assign {probe, swap, swapped, pf_wanted, pf_inflight, pf_behind, pf_cancelled} = '0;
        assign {caught, held_fresh, lost_fresh} = '0;
        assign next_line = '0;
        assign pf_line   = '0;
        assign pf_way    = '0;
    end
    endgenerate

    // ---------------- Arrays ----------------
    // Written by words from the memory or by a store that hits. The ways are next to each
    // other, so that one SRAM block can hold all of them
    logic              fill;
    logic [31:0]       write_data;
    logic [WAYS-1:0]   written;
    logic [4*WAYS-1:0] way_strb;
    assign fill       = refill | pf_fill;
    assign write_data = fill ? m_rdata : current.wdata;
    always_comb
        for (int w = 0; w < WAYS; w++) begin
            written[w]         = fill ? (fill_way == WAY'(w)) : store_done & (running ? way_hit[w] : held_hit[w]);
            way_strb[4*w +: 4] = written[w] ? (fill ? 4'b1111 : current.wstrb) : 4'b0000;
        end

    // Read for every request, even if the one before it misses and this one has to be
    // repeated: waiting to know that would be too slow
    mrv32_cache_ram #(.WIDTH(32 * WAYS), .WORDS(SETS * LINE_BYTES / 4)) data_ram (
        .clk(clk), .read(lookup), .raddr({read_set, read_word}), .rdata(way_data),
        .wstrb(way_strb), .waddr(fill ? {fill_set, beat} : {current_set, current_word}), .wdata({WAYS{write_data}})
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

    // The same for the last word of a prefetched line: the line is valid in the next cycle, but
    // the arrays were read before the word was written
    logic        just_filled;
    logic [31:0] filled_word;
    always_ff @(posedge clk) begin
        just_filled <= pf_fill & last_beat;
        if (pf_fill) filled_word <= m_rdata;
    end

    // The first word of a prefetched line takes the place of an old one, also for a waiting store
    logic replaces_held;
    assign replaces_held = pf_fill & first_beat & (pf_set == current_set);

    always_ff @(posedge clk) begin
        just_stored <= running & store_done;
        for (int w = 0; w < WAYS; w++)
            if (replaces_held & (pf_way == WAY'(w))) held_hit[w] <= 1'b0;
            else if (running)                        held_hit[w] <= way_hit[w];
        if (running)              rdata <= (just_filled & (check_line == pf_line) & (&check_word)) ? filled_word : newest_data;
        else if (wanted)          rdata <= m_rdata;
        else if (state == GIVE)   rdata <= way_data[pf_way];
    end

    assign lost_line = (refill | pf_fill) & first_beat & valid_there[fill_way];

    generate
    for (genvar w = 0; w < WAYS; w++) begin : gen_way
        logic [TAG-1:0]  tag_array  [0:SETS-1];
        logic [SETS-1:0] line_valid;
        logic            filled;
        assign filled = fill & (fill_way == WAY'(w));

        assign way_hit[w]     = line_valid[check_set] & (tag_array[check_set] == check_tag);
        assign valid_there[w] = line_valid[fill_set];

        always_ff @(posedge clk) begin
            if (filled & last_beat) tag_array[fill_set] <= fill_line[LINE-1:INDEX];
        end

        // Not valid while its words are being replaced
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n)                   line_valid <= '0;
            else if (filled & last_beat)  line_valid[fill_set] <= !(pf_fill & (pf_cancelled | cancel_now));
            else if (filled & first_beat) line_valid[fill_set] <= 1'b0;
        end
    end
    endgenerate
endmodule
