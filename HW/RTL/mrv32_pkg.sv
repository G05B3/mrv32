//==============================================================================
// Package: mrv32_pkg v1.2
//------------------------------------------------------------------------------
// Description:
//   Global definitions for the MRV32 core.
//
// Contents:
//   - Opcode encodings
//   - ALU operation encodings
//   - Immediate selectors
//   - LSU width encodings
//   - Architectural constants (XLEN, register count, etc.)
//
// Notes:
//   Centralizes ISA-related definitions to ensure consistency
//   across all modules.
//
// Author: Martim Bento
// Date  : 01/03/2026
//==============================================================================

package mrv32_pkg;

  // ----------------------------
  // RV32I opcodes (instr[6:0])
  // ----------------------------
  localparam logic [6:0] OPCODE_LUI    = 7'b0110111;
  localparam logic [6:0] OPCODE_AUIPC  = 7'b0010111;
  localparam logic [6:0] OPCODE_JAL    = 7'b1101111;
  localparam logic [6:0] OPCODE_JALR   = 7'b1100111;
  localparam logic [6:0] OPCODE_BTYPE  = 7'b1100011;
  localparam logic [6:0] OPCODE_LOAD   = 7'b0000011;
  localparam logic [6:0] OPCODE_STYPE  = 7'b0100011;
  localparam logic [6:0] OPCODE_ITYPE  = 7'b0010011;
  localparam logic [6:0] OPCODE_RTYPE  = 7'b0110011;
  localparam logic [6:0] OPCODE_SYSTEM = 7'b1110011; // CSR instructions, ecall, ebreak, mret, wfi
  localparam logic [6:0] OPCODE_MISCMEM = 7'b0001111; // fence

  // ----------------------------
  // ALU op encoding
  // ----------------------------
  localparam logic [3:0]
      ALU_ADD  = 4'd0,
      ALU_SUB  = 4'd1,
      ALU_AND  = 4'd2,
      ALU_OR   = 4'd3,
      ALU_XOR  = 4'd4,
      ALU_SLL  = 4'd5,
      ALU_SRL  = 4'd6,
      ALU_SRA  = 4'd7,
      ALU_SLT  = 4'd8,
      ALU_SLTU = 4'd9,
      ALU_OP1  = 4'd10; // pass op1 through (CSR operand, dividend)

  // ----------------------------
  // Multiply/divide unit (funct3 selects the exact operation)
  // ----------------------------
  localparam logic [1:0]
      MD_NONE = 2'd0,
      MD_MUL  = 2'd1,
      MD_DIV  = 2'd2;

  // ----------------------------
  // Immediate selector
  // ----------------------------
  localparam logic [2:0]
      IMM_I = 3'd0,
      IMM_S = 3'd1,
      IMM_B = 3'd2,
      IMM_U = 3'd3,
      IMM_J = 3'd4;

  localparam logic [1:0]
      BR_NONE   = 2'b00, // not a branch (default)
      BR_ALWAYS = 2'b01, // unconditional jump (JAL/JALR)
      BR_EQLT   = 2'b10, // branch (BEQ, BLT, BLTU)
      BR_NQLT   = 2'b11; // branch (BNE, BGE, BGEU)

  // ----------------------------
  // SYSTEM operations
  // ----------------------------
  localparam logic [2:0]
      SYS_NONE   = 3'd0,
      SYS_CSRRW  = 3'd1,
      SYS_CSRRS  = 3'd2,
      SYS_CSRRC  = 3'd3,
      SYS_ECALL  = 3'd4,
      SYS_EBREAK = 3'd5,
      SYS_MRET   = 3'd6,
      SYS_WFI    = 3'd7;

  // ----------------------------
  // CSR addresses
  // ----------------------------
  localparam logic [11:0]
      CSR_MSTATUS       = 12'h300,
      CSR_MISA          = 12'h301,
      CSR_MIE           = 12'h304,
      CSR_MTVEC         = 12'h305,
      CSR_MSTATUSH      = 12'h310,
      CSR_MCOUNTINHIBIT = 12'h320,
      CSR_MSCRATCH      = 12'h340,
      CSR_MEPC          = 12'h341,
      CSR_MCAUSE        = 12'h342,
      CSR_MTVAL         = 12'h343,
      CSR_MIP           = 12'h344,
      CSR_MCYCLE        = 12'hB00,
      CSR_MINSTRET      = 12'hB02,
      CSR_MCYCLEH       = 12'hB80,
      CSR_MINSTRETH     = 12'hB82,
      CSR_CYCLE         = 12'hC00,
      CSR_INSTRET       = 12'hC02,
      CSR_CYCLEH        = 12'hC80,
      CSR_INSTRETH      = 12'hC82,
      CSR_MVENDORID     = 12'hF11,
      CSR_MARCHID       = 12'hF12,
      CSR_MIMPID        = 12'hF13,
      CSR_MHARTID       = 12'hF14,
      CSR_MCONFIGPTR    = 12'hF15;

  // ----------------------------
  // Exception causes (mcause)
  // ----------------------------
  localparam logic [31:0]
      CAUSE_FETCH_MISALIGNED = 32'd0,
      CAUSE_ILLEGAL_INSTR    = 32'd2,
      CAUSE_BREAKPOINT       = 32'd3,
      CAUSE_LOAD_MISALIGNED  = 32'd4,
      CAUSE_STORE_MISALIGNED = 32'd6,
      CAUSE_ECALL_M          = 32'd11,
      CAUSE_IRQ_TIMER        = 32'h80000007,
      CAUSE_IRQ_EXTERNAL     = 32'h8000000B;

  // ----------------------------
  // Write strobe helpers (byte enables)
  // ----------------------------
  localparam logic [3:0] WSTRB_NONE = 4'b0000;
  localparam logic [3:0] WSTRB_B    = 4'b0001; // store byte (lane select handled elsewhere)
  localparam logic [3:0] WSTRB_H    = 4'b0011; // store halfword (lane select handled elsewhere)
  localparam logic [3:0] WSTRB_W    = 4'b1111; // store word

  localparam MEM_BYTES  = 1024 * 1024;
  localparam ADDR_WIDTH = $clog2(MEM_BYTES);

  // ----------------------------
  // Common widths / constants
  // ----------------------------
  localparam int unsigned XLEN    = 32;
  localparam int unsigned REGADDR = 5;

  // Branch prediction made for an instruction; travels with it to MEM. The predicted target does
  // not: it is the PC of the next instruction
  typedef struct packed {
    logic                  taken;
    logic                  hit;      // it had a BTB entry ...
    logic [1:0]            counter;  // ... with this counter
  } pred_t;

endpackage : mrv32_pkg
