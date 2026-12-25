//==============================================================================
// Module: mrv32_csr v1.2
//------------------------------------------------------------------------------
// Description:
//   Machine-mode CSR file for MRV32 (Zicsr, machine mode only).
//
// Responsibilities:
//   - CSR reads (combinational) and writes (end of the MEM cycle)
//   - Trap entry (mepc, mcause, mtval, mstatus) and return (mret)
//   - 64-bit mcycle and minstret counters
//
// Notes:
//   - Everything happens in MEM. Older instructions have already left MEM and
//     younger ones are flushed on a trap, so state changes are precise and
//     back-to-back CSR instructions need no forwarding.
//   - minstret counts instructions leaving MEM, so a read sees exactly the
//     instructions before it. A write to a counter replaces its increment.
//   - There are no interrupts: mie and mip read as zero. mtvec keeps its MODE
//     bit, but exceptions always jump to BASE.
//
// Author: Martim Bento
// Date  : 24/12/2026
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
    input  logic        mret,
    output logic [31:0] trap_vector,
    output logic [31:0] mepc,

    input  logic        advance,       // the instruction in MEM leaves it: change state now, not before
    input  logic        retire         // an instruction leaves MEM without trapping
);
  import mrv32_pkg::*;

  logic        mie, mpie;              // mstatus.MIE / MPIE (MPP is always M)
  logic [31:0] mtvec, mscratch, mcause, mtval;
  logic [63:0] mcycle, minstret;

  assign trap_vector = {mtvec[31:2], 2'b00};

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
      CSR_MCYCLE,    CSR_CYCLE:    csr_rdata = mcycle[31:0];
      CSR_MCYCLEH,   CSR_CYCLEH:   csr_rdata = mcycle[63:32];
      CSR_MINSTRET,  CSR_INSTRET:  csr_rdata = minstret[31:0];
      CSR_MINSTRETH, CSR_INSTRETH: csr_rdata = minstret[63:32];
      // Present but always zero
      CSR_MSTATUSH, CSR_MIE, CSR_MIP, CSR_MCOUNTINHIBIT,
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
      mcycle   <= 64'd0;
      minstret <= 64'd0;
    end else begin
      mcycle <= mcycle + 64'd1;
      if (retire) minstret <= minstret + 64'd1;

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
          CSR_MTVEC:     mtvec    <= {wdata[31:2], 1'b0, wdata[0]};
          CSR_MSCRATCH:  mscratch <= wdata;
          CSR_MEPC:      mepc     <= {wdata[31:2], 2'b00};
          CSR_MCAUSE:    mcause   <= wdata;
          CSR_MTVAL:     mtval    <= wdata;
          CSR_MCYCLE:    mcycle   <= {mcycle[63:32], wdata};
          CSR_MCYCLEH:   mcycle   <= {wdata, mcycle[31:0]};
          CSR_MINSTRET:  minstret <= {minstret[63:32], wdata};
          CSR_MINSTRETH: minstret <= {wdata, minstret[31:0]};
          default: ; // writes to the always-zero CSRs are ignored
        endcase
      end
    end
  end

endmodule
