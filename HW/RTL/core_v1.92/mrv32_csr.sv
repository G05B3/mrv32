//==============================================================================
// Module: mrv32_csr v1.92
//------------------------------------------------------------------------------
// Description:
//   Machine-mode CSR file for MRV32 (Zicsr, machine mode only).
//
// Responsibilities:
//   - CSR reads (combinational) and writes (end of the MEM cycle)
//   - Trap entry (mepc, mcause, mtval, mstatus) and return (mret)
//   - Which interrupt is pending, and whether it may be taken
//   - 64-bit mcycle and minstret counters
//
// Notes:
//   - Everything happens in MEM. Older instructions have already left MEM and
//     younger ones are flushed on a trap, so state changes are precise and
//     back-to-back CSR instructions need no forwarding.
//   - minstret counts instructions leaving MEM, so a read sees exactly the
//     instructions before it. A write to a counter replaces its increment.
//   - Interrupts: one timer and one external line, which stay high until the device is served.
//     The external one goes first. `irq` tells the core to take one at the next instruction.
//     The lines pass through a register, so the instruction right behind the store that serves a device
//     can still be interrupted. Handlers are not affected: interrupts are off until their mret is done
//   - mtvec: exceptions jump to BASE. With MODE = 1 interrupts jump to BASE + 4 * cause, and BASE
//     must be a multiple of 64 (its lower bits become 0), so that no adder is needed
//   - The counters are split in parts of 4, 28 and 32 bits. Each part is only clocked when all bits
//     below it are 1, which saves most of the energy
//
// Author: Martim Bento
// Date  : 27/12/2026
//==============================================================================

module mrv32_csr #(
    parameter bit RV32M = 1'b1         // shown in misa
) (
    input  logic        clk,
    input  logic        rst_n,

    // CSR instruction in MEM
    input  logic [2:0]  sys_op,
    input  logic        csr_wen,       // 0 for CSRRS/CSRRC with rs1 = x0 / uimm = 0
    input  logic [11:0] csr_addr,
    input  logic [31:0] csr_operand,   // rs1 or zero-extended uimm
    output logic [31:0] csr_rdata,
    output logic        csr_illegal,   // unknown CSR, or write to a read-only one

    // Trap entry / return
    input  logic        trap,
    input  logic [31:0] trap_cause,
    input  logic [31:0] trap_val,
    input  logic [31:0] trap_pc,
    input  logic        trap_irq,      // the trap is the interrupt in irq_cause
    input  logic        mret,
    output logic [31:0] trap_vector,
    output logic [31:0] mepc,

    // Interrupts
    input  logic        irq_timer,
    input  logic        irq_external,
    output logic        irq,           // pending and enabled
    output logic [31:0] irq_cause,
    output logic        irq_wake,      // ends wfi: a line enabled in mie is high, whatever mstatus.MIE says
    output logic        irq_recheck,   // this instruction may have enabled a waiting interrupt

    input  logic        advance,       // the instruction in MEM leaves it: change state now, not before
    input  logic        retire         // an instruction leaves MEM without trapping
);
  import mrv32_pkg::*;

  logic        mie, mpie;              // mstatus.MIE / MPIE (MPP is always M)
  logic [31:0] mtvec, mscratch, mcause, mtval;
  logic [63:0] mcycle, minstret;

  // Interrupt lines, one cycle late, and their enable bits
  logic mtip, meip, mtie, meie;
  logic mtip_on, meip_on;
  assign mtip_on     = mtip & mtie;
  assign meip_on     = meip & meie;
  assign irq         = mie & (mtip_on | meip_on);
  assign irq_cause   = meip_on ? CAUSE_IRQ_EXTERNAL : CAUSE_IRQ_TIMER;
  assign irq_wake    = (irq_timer & mtie) | (irq_external & meie); // the clock may be off: not from mtip and meip
  assign irq_recheck = (write & (mtip | meip) & ((csr_addr == CSR_MSTATUS) | (csr_addr == CSR_MIE))) |
                       ((sys_op == SYS_WFI) & (mtie | meie));

  assign trap_vector = {mtvec[31:6], mtvec[5:2] | (irq_cause[3:0] & {4{trap_irq & mtvec[0]}}), 2'b00};

  logic is_csr, known, write;
  logic [31:0] wdata;

  assign is_csr      = (sys_op == SYS_CSRRW) | (sys_op == SYS_CSRRS) | (sys_op == SYS_CSRRC);
  assign csr_illegal = is_csr & (!known | (csr_wen & (csr_addr[11:10] == 2'b11)));
  assign write       = is_csr & csr_wen & !csr_illegal;

  always_comb begin
    known     = 1'b1;
    csr_rdata = 32'd0;
    case (csr_addr)
      CSR_MSTATUS:                csr_rdata = {19'd0, 2'b11, 3'd0, mpie, 3'd0, mie, 3'd0};
      CSR_MISA:                   csr_rdata = RV32M ? 32'h40001100 : 32'h40000100; // RV32IM, RV32I
      CSR_MTVEC:                  csr_rdata = mtvec;
      CSR_MSCRATCH:               csr_rdata = mscratch;
      CSR_MEPC:                   csr_rdata = mepc;
      CSR_MCAUSE:                 csr_rdata = mcause;
      CSR_MTVAL:                  csr_rdata = mtval;
      CSR_MIE:                    csr_rdata = {20'd0, meie, 3'd0, mtie, 7'd0};
      CSR_MIP:                    csr_rdata = {20'd0, meip, 3'd0, mtip, 7'd0};
      CSR_MCYCLE,    CSR_CYCLE:    csr_rdata = mcycle[31:0];
      CSR_MCYCLEH,   CSR_CYCLEH:   csr_rdata = mcycle[63:32];
      CSR_MINSTRET,  CSR_INSTRET:  csr_rdata = minstret[31:0];
      CSR_MINSTRETH, CSR_INSTRETH: csr_rdata = minstret[63:32];
      // Present but always zero
      CSR_MSTATUSH, CSR_MCOUNTINHIBIT,
      CSR_MVENDORID, CSR_MARCHID, CSR_MIMPID, CSR_MHARTID, CSR_MCONFIGPTR: ;
      default: known = 1'b0;
    endcase
  end

  always_comb begin
    case (sys_op)
      SYS_CSRRS: wdata = csr_rdata |  csr_operand;
      SYS_CSRRC: wdata = csr_rdata & ~csr_operand;
      default:   wdata = csr_operand;
    endcase
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mie      <= 1'b0;
      mpie     <= 1'b0;
      mtvec    <= 32'd0;
      mscratch <= 32'd0;
      mepc     <= 32'd0;
      mcause   <= 32'd0;
      mtval    <= 32'd0;
      {mtie, meie, mtip, meip} <= 4'b0000;
    end else begin
      {mtip, meip} <= {irq_timer, irq_external};

      if (!advance) begin
        // wait
      end else if (trap) begin
        mepc   <= {trap_pc[31:2], 2'b00};
        mcause <= trap_cause;
        mtval  <= trap_val;
        mpie   <= mie;
        mie    <= 1'b0;
      end else if (mret) begin
        mie    <= mpie;
        mpie   <= 1'b1;
      end else if (write) begin
        case (csr_addr)
          CSR_MSTATUS:   begin mie <= wdata[3]; mpie <= wdata[7]; end
          CSR_MIE:       begin mtie <= wdata[7]; meie <= wdata[11]; end
          CSR_MTVEC:     mtvec    <= {wdata[31:6], wdata[5:2] & {4{!wdata[0]}}, 1'b0, wdata[0]};
          CSR_MSCRATCH:  mscratch <= wdata;
          CSR_MEPC:      mepc     <= {wdata[31:2], 2'b00};
          CSR_MCAUSE:    mcause   <= wdata;
          CSR_MTVAL:     mtval    <= wdata;
          default: ; // the counters are below; writes to the always-zero CSRs are ignored
        endcase
      end
    end
  end

  // Counters
  logic write_now, write_cycle, write_cycleh, write_instret, write_instreth;
  assign write_now      = write & advance;
  assign write_cycle    = write_now & (csr_addr == CSR_MCYCLE);
  assign write_cycleh   = write_now & (csr_addr == CSR_MCYCLEH);
  assign write_instret  = write_now & (csr_addr == CSR_MINSTRET);
  assign write_instreth = write_now & (csr_addr == CSR_MINSTRETH);

  mrv32_counter cycles(.clk(clk), .rst_n(rst_n), .count(1'b1), .write_low(write_cycle), .write_high(write_cycleh),
                       .wdata(wdata), .value(mcycle));
  mrv32_counter instrs(.clk(clk), .rst_n(rst_n), .count(retire), .write_low(write_instret), .write_high(write_instreth),
                       .wdata(wdata), .value(minstret));

endmodule
