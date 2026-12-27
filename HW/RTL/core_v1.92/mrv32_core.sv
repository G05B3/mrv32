//==============================================================================
// Module: mrv32_core v1.92
//------------------------------------------------------------------------------
// Description:
//   In-order pipelined RV32I core. Zicsr with machine-mode traps, and M, are options.
//
// Architecture:
//   - Stages: IF, ID, EX, MEM, LOAD_STAGES stages in which loads wait for their data, WB
//   - Machine mode only. Interrupts (with Zicsr) from a timer and one external line: a marker takes
//     the place of the next instruction in ID and traps in MEM (see "Interrupts")
//   - Fetch predicts branches and jumps it has seen before with a BTB (see mrv32_btb)
//   - Optional static prediction in ID for those without an entry: JAL and backward
//     branches are predicted taken and restart fetch right away
//   - Mispredictions, traps and mret restart fetch from MEM: `redirect` flushes the
//     younger instructions
//   - Registers are read in ID, which also picks where EX takes each operand from:
//     the value read, a later stage, or nowhere yet, and then the instruction waits in ID
//   - Loads do not stop the pipeline: they send a request in MEM and pick up the data in the
//     last stage before WB. The pipeline only waits there if the memory is slower than that.
//     Everything still completes in order
//   - CSR, multiply and divide results are available one stage later than ALU results
//   - Multiplications stall in MEM, 8 bits per cycle, and so do divisions, one bit per
//     cycle (see mrv32_muldiv)
//   - wfi waits in MEM for `wake` and stops the clock of the core meanwhile
//   - CSRs are read and written in MEM (see mrv32_csr)
//   - Control signals of a flushed instruction become 0. Its data (PC, operands, ...) just stays:
//     data registers are only clocked for instructions that will use them, to save energy
//
// Configuration:
//   - ZICSR = 1 adds CSRs, counters, interrupts, and exceptions that jump to a handler
//   - ZICSR = 0 (default): no CSR unit. There is nowhere to jump to, so on any
//     exception (including every SYSTEM instruction) the core raises illegal_instr and stays
//     on that instruction. Nothing after it takes effect.
//   - RV32M = 1 adds multiplications and divisions (default 0: unsupported)
//   - FAST_MUL = 1 uses a large multiplier that takes EX and MEM and does not stall (see mrv32_mul)
//   - WFI = 0 leaves out the sleep: wfi is then a no-op with Zicsr, and unsupported without
//   - LOAD_STAGES: at least 1. The memory must never answer in fewer cycles than this
//   - BTB_ENTRIES: size of the BTB, a power of two, or 0 for none
//   - STATIC_PREDICT = 1 adds the static prediction in ID
//   - SKIP = 1: a taken branch over exactly one instruction drops that instruction
//     instead of refetching, and is not predicted
//   - FETCH_DEPTH: instructions the fetch unit can buffer, a power of two. 4 is enough for
//     memory latencies up to 3 cycles
//   - RF_LATCHES = 1 (default) makes the register file and the BTB of latches, which are smaller than
//     flip-flops. 0 is for FPGAs, which have no use for that
//
// Author: Martim Bento
// Date  : 27/12/2026
//==============================================================================

import mrv32_pkg::*;

module mrv32_core #(
    parameter bit ZICSR = 1'b0,
    parameter bit RV32M = 1'b0,
    parameter integer LOAD_STAGES = 2,
    parameter integer BTB_ENTRIES = 16,
    parameter bit STATIC_PREDICT = 1'b0,
    parameter bit SKIP = 1'b1,
    parameter integer FETCH_DEPTH = 4,
    parameter bit RF_LATCHES = 1'b1,
    parameter bit FAST_MUL = 1'b0,
    parameter bit WFI = 1'b1,
    parameter logic [31:0] PERIPH_BASE = 32'h10000000,
    parameter logic [31:0] PERIPH_END = 32'h10001000
) (
    input logic clk,
    input logic rst_n,

    output logic                  a_valid,
    input  logic                  a_ready,  // the request is accepted; tie to 1 for a memory that always does
    output logic [ADDR_WIDTH-1:0] a_addr,
    output logic [31:0]           a_wdata,
    output logic [3:0]            a_wstrb,
    input  logic [31:0]           a_rdata,
    input  logic                  a_rvalid,
    
    output logic                  b_valid,
    input  logic                  b_ready,  // same for loads and stores
    output logic [ADDR_WIDTH-1:0] b_addr,
    output logic [31:0]           b_wdata,
    output logic [3:0]            b_wstrb,
    input  logic [31:0]           b_rdata,
    input  logic                  b_rvalid,

    // Peripherals
    output logic periph_valid,
    output logic [31:0] periph_addr,
    output logic [31:0] periph_wdata,
    
    // All in step with clk, and high until the program has served the device
    input  logic irq_timer,    // interrupts, only with Zicsr; an enabled one also ends wfi
    input  logic irq_external,
    input  logic wake,         // ends wfi without an interrupt
    output logic illegal_instr
);

logic clk_run;          // the clock of the whole core: stops while it sleeps (see "Sleep")

logic [31:0] instr_if, instr;
logic [31:0] pc_if, pc_id, pc_ex, pc_mem, pc_wb;
logic instr_valid_fetch, iv_if_id, instr_valid_decode;
logic instr_accept;

// From WB back to RF
logic rf_wen;
logic [4:0] rf_waddr;
logic [31:0] rf_wdata;

// Misprediction, trap or mret in MEM: flush younger instructions, refetch
logic        redirect;
logic [31:0] redirect_target;

// Branch or JAL in ID that is predicted taken there: refetch, nothing in the pipeline to flush
logic        predict;
logic [31:0] predict_target;

logic load_wait;        // the oldest load has no data yet: everything up to it waits
logic port_wait;        // the memory does not accept the load or store in MEM yet
logic div_wait;         // a division or slow multiplication in MEM is not finished: MEM and earlier wait
logic wfi_wait;         // a wfi in MEM waits for `wake`: MEM and earlier wait
logic stall;            // any of them
logic load_stall;       // an operand is not ready yet: hold IF/ID, bubble into EX
logic load_unsigned;
logic true_instr_valid; // the instruction in MEM completes this cycle without trapping

// Prediction made for the instruction in each stage
pred_t pred_if, pred_id, pred_id_next, pred_ex, pred_mem;
logic btb_update, take_branch;
logic drop;             // the branch in MEM jumps over the instruction in EX (see "Conditional skip")
logic target_ok_mem;    // fetch went on where the branch or jump in MEM goes if taken
logic [31:0] target_mem, pc_kept_mem;

/** Fetch **/
logic fetch_idle;
mrv32_fetch #(.DEPTH(FETCH_DEPTH), .BTB_ENTRIES(BTB_ENTRIES), .BTB_LATCHES(RF_LATCHES)) fetch(.clk(clk_run), .rst_n(rst_n), .a_rvalid(a_rvalid), .a_valid(a_valid), .a_ready(a_ready), .a_addr(a_addr),
                .a_wdata(a_wdata), .a_wstrb(a_wstrb), .a_rdata(a_rdata), .instr(instr_if), .pc(pc_if),
                .instr_valid(instr_valid_fetch), .flush(redirect | predict), .flush_target(redirect ? redirect_target : predict_target), .stall(stall | load_stall),
                .pred(pred_if), .update(btb_update), .update_pc(pc_kept_mem), .update_taken(take_branch), .update_target(target_mem), .update_pred(pred_mem),
                .update_known(pred_mem.hit & pred_mem.taken & target_ok_mem),
                .idle(fetch_idle));

/** Interrupts **/
// While one is pending (irq), instructions on their way into ID are replaced by a marker: all zeros, which
// is an illegal instruction, and irq_id. The marker reaches MEM once everything before it has completed and
// traps there, with the PC of the instruction it replaced. If the interrupt is gone or disabled by then,
// that instruction is fetched again. So nothing else in the pipeline has to know about interrupts.
logic irq, irq_id, irq_ex, irq_mem;
logic irq_wake, irq_recheck;
logic [31:0] irq_cause;

// Stage Register between IF and ID. It holds during a load_stall, to decode the instruction again
always_ff @(posedge clk_run) begin
    if (!rst_n || redirect)
        {instr, iv_if_id, irq_id} <= '0;
    else if (!stall && !load_stall)
        {instr, iv_if_id, irq_id} <= {irq ? 32'd0 : instr_if, instr_valid_fetch, irq & instr_valid_fetch};
end

always_ff @(posedge clk_run) begin
    if (!rst_n || redirect || (load_stall && !stall))
        irq_ex <= 1'b0;
    else if (!stall)
        irq_ex <= irq_id;
end

always_ff @(posedge clk_run) begin
    if (!rst_n || redirect || drop)
        irq_mem <= 1'b0;
    else if (!stall)
        irq_mem <= irq_ex;
end

always_ff @(posedge clk_run) begin
    if (!rst_n)
        pc_id <= 32'd0;
    else if (!stall && !load_stall)
        pc_id <= pc_if;
end

always_ff @(posedge clk_run) begin
    if (!rst_n || redirect)
        pred_id <= '0;
    else if (!stall && !load_stall)
        pred_id <= pred_if;
end

logic [4:0] rs1_addr;
logic [4:0] rs2_addr;
logic [4:0] rd_addr;
logic [3:0] aluop;
logic alusrc; // 1 => use immediate for op2

logic mem_ren, mem_wen, mem_valid;
logic [3:0] mem_wstrb;
logic reg_wen;
logic is_lui, is_auipc, is_jalr, unsupported;
logic [1:0] br_sel, br_sel_ex, br_sel_mem;

logic [2:0] sys_op, sys_op_ex, sys_op_mem;
logic csr_imm, csr_imm_ex;
logic csr_wen, csr_wen_ex, csr_wen_mem;
logic [1:0] md_op, md_op_ex, md_op_mem; // multiply/divide
logic [31:0] instr_ex, instr_mem;

logic [31:0] imm;

/** Decode **/
mrv32_decode #(.ZICSR(ZICSR), .RV32M(RV32M), .WFI(WFI)) decode(.instr(instr), .rs1_addr(rs1_addr), .rs2_addr(rs2_addr), .rd_addr(rd_addr), .load_unsigned(load_unsigned),
                    .aluop(aluop), .alusrc(alusrc), .mem_ren(mem_ren), .mem_wen(mem_wen), .mem_wstrb(mem_wstrb), .br_sel(br_sel),
                    .reg_wen(reg_wen), .is_lui(is_lui), .is_auipc(is_auipc), .is_jalr(is_jalr), .imm(imm), .unsupported_instr(unsupported),
                    .sys_op(sys_op), .csr_imm(csr_imm), .csr_wen(csr_wen), .md_op(md_op));

assign instr_valid_decode = iv_if_id & ~unsupported;
assign mem_valid = mem_ren | mem_wen; // if either load or store then it's a mem op

/** Static branch prediction (ID) **/
// For branches without a BTB entry. Backward branches are usually loops. Misaligned targets are left for MEM, which traps.
logic predict_taken;
assign predict_target = pc_id + imm;
assign predict_taken  = STATIC_PREDICT & instr_valid_decode & !pred_id.hit & !predict_target[1] &
                        (((br_sel == BR_ALWAYS) & !is_jalr) | (br_sel[1] & imm[31]));
assign predict        = predict_taken & !stall & !load_stall; // once, as it moves to EX

always_comb begin
    pred_id_next = pred_id;
    if (predict_taken) pred_id_next.taken = 1'b1;
end

// Which data the instruction needs later
logic is_jump, uses_imm, uses_pc, uses_instr;
assign is_jump    = (br_sel == BR_ALWAYS);
assign uses_imm   = alusrc | is_lui | is_auipc | (br_sel != BR_NONE);
assign uses_pc    = is_auipc | (br_sel != BR_NONE) | pred_id.hit |            // to compute or correct an address, or ...
                    mem_valid | (sys_op != SYS_NONE) | unsupported;           // ... because it may trap
assign uses_instr = (sys_op != SYS_NONE) | (md_op != MD_NONE) | unsupported;  // CSR address, funct3, trap value

logic load_unsigned_ex, is_jalr_ex;
logic [4:0] rs1_addr_ex, rd_addr_ex, rd_addr_mem;
logic reg_wen_mem, mem_ren_mem;
logic [3:0] aluop_ex;
logic [3:0] mem_wstrb_ex;
logic op1_pc_ex, op2_imm_ex; // operands of the ALU that are not registers
logic mem_ren_ex, mem_wen_ex, reg_wen_ex, is_lui_ex, mem_valid_ex, instr_valid_ex;
logic uses_pc_ex, uses_instr_ex;
logic illegal_ex;
// Stage Register between ID and EX
always_ff @(posedge clk_run) begin
    if (!rst_n || redirect || (load_stall && !stall))
        {sys_op_ex, csr_imm_ex, csr_wen_ex, illegal_ex, br_sel_ex, is_jalr_ex, instr_valid_ex, load_unsigned_ex,
         rs1_addr_ex, rd_addr_ex, aluop_ex, op1_pc_ex, op2_imm_ex, mem_ren_ex, mem_wen_ex, mem_wstrb_ex, reg_wen_ex,
         is_lui_ex, mem_valid_ex, uses_pc_ex, uses_instr_ex} <= '0;
    else if (!stall)
        {sys_op_ex, csr_imm_ex, csr_wen_ex, illegal_ex, br_sel_ex, is_jalr_ex, instr_valid_ex, load_unsigned_ex,
         rs1_addr_ex, rd_addr_ex, aluop_ex, op1_pc_ex, op2_imm_ex, mem_ren_ex, mem_wen_ex, mem_wstrb_ex, reg_wen_ex,
         is_lui_ex, mem_valid_ex, uses_pc_ex, uses_instr_ex} <=
        {sys_op, csr_imm, csr_wen, unsupported & iv_if_id, br_sel, is_jalr, instr_valid_decode, load_unsigned,
         rs1_addr, rd_addr, aluop, is_auipc | is_jump, (alusrc | is_lui | is_auipc) & !is_jump, mem_ren, mem_wen, mem_wstrb, reg_wen,
         is_lui, mem_valid, uses_pc, uses_instr};
end

// Its data. pc_kept_* is the PC for instructions that need it. pc_ex and the ones after it always have
// it, but only for the testbench: synthesis leaves them out.
logic [31:0] imm_ex, pc_kept_ex;
always_ff @(posedge clk_run) begin
    if (!rst_n) begin
        imm_ex     <= 32'd0;
        pc_kept_ex <= 32'd0;
        instr_ex   <= 32'd0;
        pc_ex      <= 32'd0;
    end else if (!stall) begin
        if (uses_imm)   imm_ex     <= imm;
        if (uses_pc)    pc_kept_ex <= pc_id;
        if (uses_instr) instr_ex   <= instr;
        pc_ex <= pc_id;
    end
end

always_ff @(posedge clk_run) begin
    if (!rst_n || redirect)
        pred_ex <= '0;
    else if (!stall)
        pred_ex <= load_stall ? '0 : pred_id_next;
end

always_ff @(posedge clk_run) begin
    if (!rst_n || redirect)
        md_op_ex <= MD_NONE;
    else if (!stall)
        md_op_ex <= load_stall ? MD_NONE : md_op;
end


/** Register read and hazard detection (ID) **/
// The operands are collected here, so that EX only has to pick between a few registers.
logic [31:0] rs1_data, rs2_data;
logic late_ex; // no result at the end of EX
logic skip_mem; // the branch in MEM jumps over one instruction (see "Conditional skip")
assign late_ex = mem_ren_ex | (sys_op_ex != SYS_NONE) | (md_op_ex != MD_NONE) |
                 skip_mem;           // the instruction in EX may still be dropped

if (RF_LATCHES) begin : gen_rf_latch
    mrv32_regfile_latch rf(.clk(clk_run), .rst_n(rst_n), .rs1_addr(rs1_addr), .rs2_addr(rs2_addr),
                    .next_wen(mw_valid[LOAD_STAGES] & mw_reg_wen[LOAD_STAGES] & !load_wait), .next_addr(mw_rd[LOAD_STAGES]),
                    .rd_data(rf_wdata), .rs1_data(rs1_data), .rs2_data(rs2_data));
end else begin : gen_rf
    mrv32_regfile mrv_rf(.clk(clk_run), .rst_n(rst_n), .rs1_addr(rs1_addr), .rs2_addr(rs2_addr), .rd_addr(rf_waddr),
                    .rd_data(rf_wdata), .reg_wen(rf_wen), .rs1_data(rs1_data), .rs2_data(rs2_data));
end

// Stages between MEM and WB: 1 follows MEM, LOAD_STAGES comes before WB
logic [LOAD_STAGES:1]       mw_valid, mw_illegal, mw_reg_wen;
logic [LOAD_STAGES:1]       mw_load, mw_unsigned;
logic [LOAD_STAGES:1]       mw_request;  // the load is waiting for data from memory
logic [LOAD_STAGES:1][3:0]  mw_size;
logic [LOAD_STAGES:1][4:0]  mw_rd;
logic [LOAD_STAGES:1][31:0] mw_pc, mw_result;

logic no_rs, rs1_used, rs2_used;
assign no_rs    = is_lui | is_auipc | ((br_sel == BR_ALWAYS) & !is_jalr);
assign rs1_used = !no_rs & !csr_imm;
assign rs2_used = !no_rs & (!alusrc | mem_wen);

logic [31:0] rs1_val, rs2_val;
logic rs1_from_mem, rs1_from_mw, rs1_from_wb, rs1_not_ready;
logic rs2_from_mem, rs2_from_mw, rs2_from_wb, rs2_not_ready;

mrv32_hzdu #(.LOAD_STAGES(LOAD_STAGES)) hz_rs1(.rs(rs1_addr), .used(rs1_used),
    .ex_wen(reg_wen_ex), .ex_rd(rd_addr_ex), .ex_late(late_ex), .mem_wen(reg_wen_mem), .mem_rd(rd_addr_mem), .mem_load(mem_ren_mem),
    .mw_wen(mw_reg_wen), .mw_load(mw_load), .mw_rd(mw_rd), .mw_result(mw_result),
    .wb_wen(rf_wen), .wb_rd(rf_waddr), .wb_data(rf_wdata), .rf_data(rs1_data),
    .value(rs1_val), .from_mem(rs1_from_mem), .from_mw(rs1_from_mw), .from_wb(rs1_from_wb), .not_ready(rs1_not_ready));

mrv32_hzdu #(.LOAD_STAGES(LOAD_STAGES)) hz_rs2(.rs(rs2_addr), .used(rs2_used),
    .ex_wen(reg_wen_ex), .ex_rd(rd_addr_ex), .ex_late(late_ex), .mem_wen(reg_wen_mem), .mem_rd(rd_addr_mem), .mem_load(mem_ren_mem),
    .mw_wen(mw_reg_wen), .mw_load(mw_load), .mw_rd(mw_rd), .mw_result(mw_result),
    .wb_wen(rf_wen), .wb_rd(rf_waddr), .wb_data(rf_wdata), .rf_data(rs2_data),
    .value(rs2_val), .from_mem(rs2_from_mem), .from_mw(rs2_from_mw), .from_wb(rs2_from_wb), .not_ready(rs2_not_ready));

assign load_stall = rs1_not_ready | rs2_not_ready;

// Operands of the instruction in EX
logic [31:0] rs1_val_ex, rs2_val_ex, result_wb;
logic rs1_in_mem_ex, rs2_in_mem_ex, rs1_in_mw_ex, rs2_in_mw_ex, rs1_in_wb_ex, rs2_in_wb_ex;
always_ff @(posedge clk_run) begin
    if (!rst_n) begin
        {rs1_in_mem_ex, rs2_in_mem_ex, rs1_in_mw_ex, rs2_in_mw_ex, rs1_in_wb_ex, rs2_in_wb_ex} <= 6'b000000;
        rs1_val_ex <= 32'd0;
        rs2_val_ex <= 32'd0;
    end else if (stall) begin
        // EX and MEM stay, but WB always moves on, and so do the stages before it unless a load
        // waits there: keep the value of a producer that leaves
        if (rs1_in_wb_ex) rs1_val_ex <= result_wb;
        if (rs2_in_wb_ex) rs2_val_ex <= result_wb;
        rs1_in_wb_ex <= 1'b0;
        rs2_in_wb_ex <= 1'b0;
        if (!load_wait) begin
            if (rs1_in_mw_ex) rs1_val_ex <= mw_result[1];
            if (rs2_in_mw_ex) rs2_val_ex <= mw_result[1];
            rs1_in_mw_ex <= 1'b0;
            rs2_in_mw_ex <= 1'b0;
        end
    end else begin
        {rs1_in_mem_ex, rs1_in_mw_ex, rs1_in_wb_ex} <= {rs1_from_mem, rs1_from_mw, rs1_from_wb};
        {rs2_in_mem_ex, rs2_in_mw_ex, rs2_in_wb_ex} <= {rs2_from_mem, rs2_from_mw, rs2_from_wb};
        if (rs1_used) rs1_val_ex <= rs1_val;
        if (rs2_used) rs2_val_ex <= rs2_val;
    end
end

logic [31:0] op2, op1, alu_result, rs1_fwd, rs2_fwd;

// RS1 may be forwarded from a later stage
assign op1 = is_lui_ex  ? 32'd0   :
             op1_pc_ex   ? pc_kept_ex :
             csr_imm_ex  ? {27'd0, rs1_addr_ex} :
                           rs1_fwd;

// RS2 may be forwarded from a later stage. Jumps compute their return address, PC + 4
assign op2 = op2_imm_ex                ? imm_ex :
             (br_sel_ex == BR_ALWAYS)  ? 32'd4  :
                                         rs2_fwd;

/** ALU (EX) **/
mrv32_alu mrv_alu(.op1(op1), .op2(op2), .aluop(aluop_ex), .result(alu_result));

/** Branch target (EX) **/
// Added here so that MEM can use it right away
logic [31:0] target_base, target_ex;
assign target_base = is_jalr_ex ? rs1_fwd : pc_kept_ex;
assign target_ex   = target_base + imm_ex;

// Did fetch go on at that address? The PC of the next instruction tells: it is in ID, or still being fetched.
// The sum is compared without waiting for its carries: at each position, base ^ imm ^ next is the carry that
// must come in if the sum is right, and the position below tells which one goes out in that case.
logic [31:0] next_pc;
logic [31:2] carry_needed, carry_out;
logic [2:0]  low_sum;
logic        target_ok_ex;
assign next_pc      = iv_if_id ? pc_id : pc_if;
assign low_sum      = target_base[1:0] + imm_ex[1:0];
assign carry_needed = target_base[31:2] ^ imm_ex[31:2] ^ next_pc[31:2];
assign carry_out    = (target_base[31:2] & imm_ex[31:2]) | ((target_base[31:2] | imm_ex[31:2]) & ~next_pc[31:2]);
assign target_ok_ex = (carry_needed == {carry_out[30:2], low_sum[2]});


/** Conditional skip (EX, MEM) **/
// A taken branch over one instruction would flush the whole pipeline only to come back to the
// instruction after that one, which is already on its way. Instead, `drop` removes the one
// instruction, which is in EX while the branch is in MEM. Any instruction can still be dropped
// there: memory requests, CSR writes, divisions and jumps only happen in MEM. It must have
// arrived, though, and fetch must not have followed a prediction made for it.
logic skip_possible;
generate
if (SKIP) begin : gen_skip
    always_ff @(posedge clk_run) begin
        if (!rst_n || redirect)
            skip_mem <= 1'b0;
        else if (!stall)
            skip_mem <= instr_valid_ex & br_sel_ex[1] & (imm_ex == 32'd8) & !pred_ex.taken;
    end
    assign skip_possible = skip_mem & instr_valid_ex & !pred_ex.taken;
end else begin : gen_no_skip
    assign skip_mem      = 1'b0;
    assign skip_possible = 1'b0;
end
endgenerate

logic mem_wen_mem, mem_valid_mem, instr_valid_mem;
logic [3:0] mem_wstrb_mem;
logic [31:0] alu_result_mem, rs2_mem;
logic load_unsigned_mem;
logic illegal_mem;
logic equal_mem, br_less_mem; // for branches: rs1 == rs2; the comparison is "less than" instead (in alu_result)
// Stage Register between EX and MEM
always_ff @(posedge clk_run) begin
    if (!rst_n || redirect || drop)
        {sys_op_mem, csr_wen_mem, illegal_mem, br_sel_mem, instr_valid_mem, load_unsigned_mem, rd_addr_mem,
         mem_ren_mem, mem_wen_mem, mem_wstrb_mem, reg_wen_mem, mem_valid_mem} <= '0;
    else if (!stall)
        {sys_op_mem, csr_wen_mem, illegal_mem, br_sel_mem, instr_valid_mem, load_unsigned_mem, rd_addr_mem,
         mem_ren_mem, mem_wen_mem, mem_wstrb_mem, reg_wen_mem, mem_valid_mem} <=
        {sys_op_ex, csr_wen_ex, illegal_ex, br_sel_ex, instr_valid_ex, load_unsigned_ex, rd_addr_ex,
         mem_ren_ex, mem_wen_ex, mem_wstrb_ex, reg_wen_ex, mem_valid_ex};
end

// Its data
always_ff @(posedge clk_run) begin
    if (!rst_n) begin
        alu_result_mem <= 32'd0;
        rs2_mem        <= 32'd0;
        target_mem     <= 32'd0;
        target_ok_mem  <= 1'b0;
        equal_mem      <= 1'b0;
        br_less_mem    <= 1'b0;
        pc_kept_mem    <= 32'd0;
        instr_mem      <= 32'd0;
        pc_mem         <= 32'd0;
    end else if (!stall) begin
        if (instr_valid_ex)                        alu_result_mem <= alu_result;
        if (mem_wen_ex | (md_op_ex != MD_NONE))    rs2_mem        <= rs2_fwd;
        if (br_sel_ex != BR_NONE) begin
            target_mem    <= {target_ex[31:1], 1'b0};
            target_ok_mem <= target_ok_ex;
            equal_mem     <= (rs1_fwd == rs2_fwd); // sooner known than whether the result of the ALU is 0
            br_less_mem   <= (aluop_ex != ALU_SUB);
        end
        if (uses_pc_ex)                            pc_kept_mem    <= pc_kept_ex;
        if (uses_instr_ex)                         instr_mem      <= instr_ex;
        pc_mem <= pc_ex;
    end
end

always_ff @(posedge clk_run) begin
    if (!rst_n || redirect || drop)
        pred_mem <= '0;
    else if (!stall)
        pred_mem <= pred_ex;
end

always_ff @(posedge clk_run) begin
    if (!rst_n || redirect || drop)
        md_op_mem <= MD_NONE;
    else if (!stall)
        md_op_mem <= md_op_ex;
end

logic bru_taken;
mrv32_bru mrv_bru(.br_sel(br_sel_mem), .zero(br_less_mem ? !alu_result_mem[0] : equal_mem), .take_branch(bru_taken));
assign take_branch = bru_taken & instr_valid_mem;


/** Exceptions (MEM) **/
logic        mem_misaligned, csr_illegal, trap, mret_mem;
logic [31:0] trap_cause, trap_val, trap_vector, mepc, csr_rdata;

assign mem_misaligned = mem_valid_mem & ((mem_wstrb_mem == WSTRB_H & alu_result_mem[0]) |
                                         (mem_wstrb_mem == WSTRB_W & (alu_result_mem[1:0] != 2'b00)));

always_comb begin
    trap       = 1'b1;
    trap_cause = CAUSE_ILLEGAL_INSTR;
    trap_val   = 32'd0;
    if (irq_mem) begin
        trap       = irq;
        trap_cause = irq_cause;
    end else if (illegal_mem | (instr_valid_mem & csr_illegal)) begin
        trap_val = instr_mem;
    end else if (instr_valid_mem & mem_misaligned) begin
        trap_cause = mem_wen_mem ? CAUSE_STORE_MISALIGNED : CAUSE_LOAD_MISALIGNED;
        trap_val   = alu_result_mem;
    end else if (take_branch & target_mem[1]) begin
        trap_cause = CAUSE_FETCH_MISALIGNED;
        trap_val   = target_mem;
    end else if (instr_valid_mem & (sys_op_mem == SYS_ECALL)) begin
        trap_cause = CAUSE_ECALL_M;
    end else if (instr_valid_mem & (sys_op_mem == SYS_EBREAK)) begin
        trap_cause = CAUSE_BREAKPOINT;
        trap_val   = pc_kept_mem;
    end else begin
        trap       = 1'b0;
    end
end

assign mret_mem = instr_valid_mem & (sys_op_mem == SYS_MRET);

// The BTB can hit on any instruction, even one that is not a branch.
logic mispredict;
assign mispredict = (take_branch != pred_mem.taken) |
                    (take_branch & !target_ok_mem);
assign btb_update = true_instr_valid & ((br_sel_mem != BR_NONE) | pred_mem.hit) &
                    !(skip_mem & (skip_possible | !instr_valid_ex)); // a branch that can skip stays out of the BTB

// Once, when the instruction leaves MEM
assign drop            = !stall & skip_possible & take_branch;
assign redirect        = !stall & (trap | mret_mem | irq_mem | irq_recheck | (mispredict & !skip_possible));
assign redirect_target = trap        ? trap_vector :
                         mret_mem    ? mepc        :
                         take_branch ? target_mem  :
                                       pc_kept_mem + (irq_mem ? 32'd0 : 32'd4); // predicted taken, but was not, or irq_recheck.
                                                                                // Or an interrupt that is gone

/** CSR file (MEM) **/
logic [2:0] csr_sys_op;
assign csr_sys_op = instr_valid_mem ? sys_op_mem : SYS_NONE;

generate
if (ZICSR) begin : gen_csr
    mrv32_csr #(.RV32M(RV32M)) csr(.clk(clk_run), .rst_n(rst_n), .sys_op(csr_sys_op), .csr_wen(csr_wen_mem),
                  .csr_addr(instr_mem[31:20]), .csr_operand(alu_result_mem), .csr_rdata(csr_rdata), .csr_illegal(csr_illegal),
                  .trap(trap), .trap_cause(trap_cause), .trap_val(trap_val), .trap_pc(pc_kept_mem), .trap_irq(irq_mem), .mret(mret_mem),
                  .irq_timer(irq_timer), .irq_external(irq_external), .irq(irq), .irq_cause(irq_cause), .irq_wake(irq_wake), .irq_recheck(irq_recheck),
                  .trap_vector(trap_vector), .mepc(mepc), .advance(!stall), .retire(true_instr_valid));
end else begin : gen_no_csr
    assign csr_rdata   = 32'd0;
    assign csr_illegal = 1'b0;
    assign mepc        = 32'd0;
    assign {irq, irq_wake, irq_recheck} = 3'b000;
    assign irq_cause   = 32'd0;
    assign trap_vector = pc_kept_mem; // fetch the faulting instruction again: it traps forever
end
endgenerate

/** Multiplication and division (MEM; the fast multiplier starts in EX) **/
logic [31:0] mul_result, div_result;
logic mul_active;            // a multiplication is in EX
assign mul_active  = (md_op_ex == MD_MUL);
logic div_request, div_done; // of the sequential unit, which also multiplies unless FAST_MUL
assign div_request = instr_valid_mem & ((md_op_mem == MD_DIV) | (!FAST_MUL & (md_op_mem == MD_MUL)));

generate
if (RV32M) begin : gen_m
    mrv32_muldiv #(.MUL(!FAST_MUL)) muldiv(.clk(clk_run), .rst_n(rst_n), .request(div_request), .hold(load_wait), .funct3(instr_mem[14:12]),
                  .op1(alu_result_mem), .op2(rs2_mem), .done(div_done), .result(div_result));
end else begin : gen_no_m
    assign div_result = 32'd0;
    assign div_done   = 1'b1;
end
if (RV32M && FAST_MUL) begin : gen_fast_mul
    mrv32_mul mul(.clk(clk_run), .hold(stall), .active(mul_active), .funct3(instr_ex[14:12]), .op1(rs1_fwd), .op2(rs2_fwd), .result(mul_result));
end else begin : gen_no_fast_mul
    assign mul_result = 32'd0;
end
endgenerate

// What a non-load instruction writes to rd. For a load: its address
logic [31:0] result_mem;
assign result_mem = (sys_op_mem != SYS_NONE)  ? csr_rdata  : // old CSR value
                    (FAST_MUL & (md_op_mem == MD_MUL)) ? mul_result :
                    (md_op_mem != MD_NONE)    ? div_result :
                                                alu_result_mem;

logic lsu_done;       // a load or store leaves MEM
logic [31:0] load_data;
assign lsu_done = mem_valid_mem & !mem_misaligned & !stall;

/** LSU (request in MEM, response in the last stage before WB) **/
mrv32_lsu lsu(.valid(mem_valid_mem & !mem_misaligned & !load_wait), .is_store(mem_wen_mem), .size(mem_wstrb_mem), .addr(alu_result_mem), .store_data(rs2_mem),
              .b_valid(b_valid), .b_addr(b_addr), .b_wdata(b_wdata), .b_wstrb(b_wstrb),
              .rsp_expected(mw_request[LOAD_STAGES]), .rsp_size(mw_size[LOAD_STAGES]), .rsp_unsigned(mw_unsigned[LOAD_STAGES]),
              .rsp_offset(mw_result[LOAD_STAGES][1:0]), .b_rdata(b_rdata), .load_data(load_data));

/** Peripheral Decoder (within MEM stage) **/
mrv32_periph_decoder #(
    .PERIPH_BASE(PERIPH_BASE),
    .PERIPH_END (PERIPH_END)
) periph_dec (
    .mem_wen    (mem_wen_mem & lsu_done),
    .eff_addr   (alu_result_mem),
    .store_data (rs2_mem),
    .periph_valid(periph_valid),
    .periph_addr (periph_addr),
    .periph_wdata(periph_wdata)
);


assign load_wait = mw_request[LOAD_STAGES] & !b_rvalid;
assign port_wait = b_valid & !b_ready;
assign div_wait  = div_request & !div_done;
assign stall     = load_wait | port_wait | div_wait | wfi_wait;

logic [4:0] rd_addr_wb;
logic instr_valid_wb, reg_wen_wb;
logic illegal_wb;

assign true_instr_valid = instr_valid_mem & !trap & !stall;

// Stages between MEM and WB. Each assignment shifts by one stage: MEM enters at 1 and what
// was in the last one drops out. If the instruction in MEM has to wait there, a bubble enters.
always_ff @(posedge clk_run) begin
    if (!rst_n) begin
        mw_valid   <= '0;
        mw_illegal <= '0;
        mw_reg_wen <= '0;
        mw_load    <= '0;
        mw_request <= '0;
    end else if (!load_wait) begin
        mw_valid   <= {mw_valid,   true_instr_valid};
        mw_illegal <= {mw_illegal, trap & (!ZICSR | (trap_cause == CAUSE_ILLEGAL_INSTR))};
        mw_reg_wen <= {mw_reg_wen, true_instr_valid & reg_wen_mem};
        mw_load    <= {mw_load,    true_instr_valid & mem_ren_mem};
        mw_request <= {mw_request, b_valid & b_ready & mem_ren_mem};
    end
    if (!load_wait) begin
        mw_unsigned <= {mw_unsigned, load_unsigned_mem};
        mw_size     <= {mw_size,     mem_wstrb_mem};
        mw_rd       <= {mw_rd,       rd_addr_mem};
        mw_pc       <= {mw_pc,       pc_mem};
    end
end

// Results only move along for instructions that write a register
always_ff @(posedge clk_run) begin
    if (reg_wen_mem & !stall) mw_result[1] <= result_mem;
    for (int k = 2; k <= LOAD_STAGES; k++)
        if (mw_reg_wen[k-1] & !load_wait) mw_result[k] <= mw_result[k-1];
end

// Stage Register before WB
always_ff @(posedge clk_run) begin
    if (!rst_n || load_wait)
        {illegal_wb, instr_valid_wb, reg_wen_wb, rd_addr_wb} <= '0;
    else
        {illegal_wb, instr_valid_wb, reg_wen_wb, rd_addr_wb} <=
        {mw_illegal[LOAD_STAGES], mw_valid[LOAD_STAGES], mw_reg_wen[LOAD_STAGES], mw_rd[LOAD_STAGES]};
end

always_ff @(posedge clk_run) begin
    if (!rst_n) begin
        result_wb <= 32'd0;
        pc_wb     <= 32'd0;
    end else if (!load_wait) begin
        if (mw_reg_wen[LOAD_STAGES]) result_wb <= mw_load[LOAD_STAGES] ? load_data : mw_result[LOAD_STAGES];
        pc_wb <= mw_pc[LOAD_STAGES];
    end
end

// instr_accept: debug signal, one pulse per retired instruction (the architectural counter is minstret in mrv32_csr)

/** Write Back **/
mrv32_wb wb(.wb_valid(instr_valid_wb), .reg_wen_in(reg_wen_wb), .rd_addr_in(rd_addr_wb), .result_in(result_wb),
            .instr_accept(instr_accept), .rf_wen(rf_wen), .rf_waddr(rf_waddr), .rf_wdata(rf_wdata));

// Pulses when an illegal instruction has trapped; without Zicsr, on every exception
assign illegal_instr = illegal_wb;

/** Forwarding Connections (EX) **/
// Load, CSR, multiply and divide results never come from MEM: producing them and using the ALU in one
// cycle would be too slow, so their users wait in ID (load_stall).
// At most one source is selected, and rs*_val_ex is 0 while one is.
assign rs1_fwd = (alu_result_mem & {32{rs1_in_mem_ex}}) | (mw_result[1] & {32{rs1_in_mw_ex}}) |
                 (result_wb      & {32{rs1_in_wb_ex}})  | rs1_val_ex;

assign rs2_fwd = (alu_result_mem & {32{rs2_in_mem_ex}}) | (mw_result[1] & {32{rs2_in_mw_ex}}) |
                 (result_wb      & {32{rs2_in_wb_ex}})  | rs2_val_ex;

/** Sleep **/
// The clock stops once nothing needs it: older instructions have left the pipeline (loads have
// their data), and fetch has filled its buffer. Everything then keeps its value until `wake` or an interrupt.
assign wfi_wait = WFI & instr_valid_mem & (sys_op_mem == SYS_WFI) & !wake & !irq_wake;

generate
if (WFI) begin : gen_sleep
    logic asleep;
    assign asleep = wfi_wait & fetch_idle & (mw_valid == '0) & !instr_valid_wb & rst_n;
    mrv32_clock_gate gate(.clk(clk), .en(!asleep), .gclk(clk_run));
end else begin : gen_no_sleep
    assign clk_run = clk;
end
endgenerate

endmodule;
