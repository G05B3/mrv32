//==============================================================================
// Module: mrv32_decode v1.2
//------------------------------------------------------------------------------
// Description:
//   Instruction decode stage for RV32I subset.
//
// Responsibilities:
//   - Decode opcode/funct3/funct7
//   - Generate ALU control signals
//   - Select immediate format
//   - Generate LSU control signals
//   - Identify branch and jump instructions
//
// Output:
//   - Control signals for EX, MEM, WB
//   - Immediate value
//   - Register file addresses
//
// Notes:
//   Designed to be compatible with future fully pipelined operation.
//
// Author: Martim Bento
// Date  : 01/03/2026
//==============================================================================

module mrv32_decode #(
    parameter bit ZICSR = 1'b1,  // 0: SYSTEM instructions are unsupported
    parameter bit RV32M = 1'b1,  // 0: multiplications and divisions are unsupported
    parameter bit WFI = 1'b1     // 0: wfi is a no-op with Zicsr, and unsupported without
) (
    input  logic [31:0] instr,
    output logic [4:0]  rs1_addr,
    output logic [4:0]  rs2_addr,
    output logic [4:0]  rd_addr,

    output logic [3:0]  aluop,
    output logic        alusrc,      // 1 => use immediate for op2
    output logic        mem_ren,
    output logic        mem_wen,
    output logic [3:0]  mem_wstrb,
    output logic        load_unsigned,
    output logic        reg_wen,

    output logic        is_lui,
    output logic        is_auipc,
    output logic        is_jalr,
    output logic [1:0]  br_sel,

    output logic [2:0]  sys_op,
    output logic        csr_imm,     // 1 => CSR operand is the 5-bit immediate in rs1
    output logic        csr_wen,

    output logic [1:0]  md_op,       // multiply/divide

    output logic [31:0] imm,
    output logic        unsupported_instr
);
  import mrv32_pkg::*;

  logic [6:0] opcode, funct7;
  logic [2:0] funct3;
  logic [2:0] imm_sel;
  logic [1:0] funct3_upper;
  logic funct3_lower;

    assign opcode   = instr[6:0];
    assign rd_addr  = instr[11:7];
    assign funct3   = instr[14:12];
    assign rs1_addr = instr[19:15];
    assign rs2_addr = instr[24:20];
    assign funct7   = instr[31:25];
    assign funct3_upper = funct3[2:1];
    assign funct3_lower = funct3[0] ~^ funct3[2];

  always_comb begin

    // Defaults
    aluop            = ALU_ADD;
    alusrc           = 1'b0;
    imm_sel          = IMM_I;
    mem_ren          = 1'b0;
    mem_wen          = 1'b0;
    mem_wstrb        = 4'b0000;
    load_unsigned    = 1'b0;
    reg_wen          = 1'b0;
    is_lui           = 1'b0;
    is_auipc         = 1'b0;
    is_jalr          = 1'b0;
    br_sel           = BR_NONE;
    sys_op           = SYS_NONE;
    csr_imm          = 1'b0;
    csr_wen          = 1'b0;
    md_op            = MD_NONE;
    unsupported_instr = 1'b0;

    case (opcode)
        OPCODE_LUI: begin // LUI
            is_lui  = 1'b1;
            reg_wen = (rd_addr != 5'd0);
            imm_sel = IMM_U;
        end

        OPCODE_AUIPC: begin // AUIPC
            is_auipc = 1'b1;
            reg_wen  = (rd_addr != 5'd0);
            imm_sel  = IMM_U;
        end

        OPCODE_ITYPE: begin // I-TYPE (IMM OPs)
            alusrc = 1'b1;
            reg_wen = (rd_addr != 5'd0);
            imm_sel = IMM_I;
            case (funct3)
            3'b000: aluop = ALU_ADD; // ADDI
            3'b001: begin
                aluop = ALU_SLL; // SLLI
                if (funct7 != 7'b0000000) begin // Unsupported Instruction
                    reg_wen = 1'b0;
                    unsupported_instr = 1'b1;
                end
            end
            3'b010: aluop = ALU_SLT; // SLTI
            3'b011: aluop = ALU_SLTU; // SLTIU
            3'b100: aluop = ALU_XOR; // XORI
            3'b101: begin
                if (funct7 == 7'b0000000) aluop = ALU_SRL; // SRLI
                else if (funct7 == 7'b0100000) aluop = ALU_SRA; // SRAI
                else // Unsupported Instruction
                begin
                    reg_wen = 1'b0;
                    unsupported_instr = 1'b1;               
                end
            end
            3'b110: aluop = ALU_OR; // ORI
            3'b111: aluop = ALU_AND; // ANDI
            default: begin
                reg_wen = 1'b0;
                unsupported_instr = 1'b1;
            end
            endcase
        end

        OPCODE_RTYPE: begin // R-TYPE
            reg_wen = (rd_addr != 5'd0);
            case (funct3)
            3'b000: begin
                if (funct7 == 7'b0000000) aluop = ALU_ADD;
                else if (funct7 == 7'b0100000) aluop = ALU_SUB;
                else begin
                reg_wen = 1'b0;
                unsupported_instr = 1'b1;
                end
            end
            3'b001: aluop = ALU_SLL; // SLL
            3'b010: aluop = ALU_SLT; // SLT
            3'b011: aluop = ALU_SLTU; // SLTU
            3'b100: aluop = ALU_XOR; // XOR
            3'b101: begin
                if (funct7 == 7'b0000000) aluop = ALU_SRL; // SRL
                else if (funct7 == 7'b0100000) aluop = ALU_SRA; // SRA
                else // Unsupported Instruction
                begin
                    reg_wen = 1'b0;
                    unsupported_instr = 1'b1;               
                end
            end
            3'b110: aluop = ALU_OR; // OR
            3'b111: aluop = ALU_AND; // AND
            default: begin
                reg_wen = 1'b0;
                unsupported_instr = 1'b1;
            end
            endcase
            if (RV32M && funct7 == 7'b0000001) begin // M extension
                reg_wen = (rd_addr != 5'd0);
                unsupported_instr = 1'b0;
                aluop = ALU_OP1; // the dividend travels in alu_result
                md_op = funct3[2] ? MD_DIV : MD_MUL;
            end
            // Apart from those, only SUB and SRA use a non-zero funct7
            else if (funct7 != 7'b0000000 && !(funct7 == 7'b0100000 && (funct3 == 3'b000 || funct3 == 3'b101))) begin
                reg_wen = 1'b0;
                unsupported_instr = 1'b1;
            end
        end

        OPCODE_LOAD: begin /// I-TYPE (LOAD)
           alusrc = 1'b1;
           mem_ren = 1'b1;
           reg_wen = (rd_addr != 5'd0);
           imm_sel = IMM_I;
           aluop = ALU_ADD;
           case (funct3)
           3'b000: mem_wstrb = WSTRB_B; // LB
           3'b001: mem_wstrb = WSTRB_H; // LH
           3'b010: mem_wstrb = WSTRB_W; // LW
           3'b100: begin mem_wstrb = WSTRB_B; load_unsigned = 1'b1; end // LBU
           3'b101: begin mem_wstrb = WSTRB_H; load_unsigned = 1'b1; end// LHU
           default: begin
            mem_ren = 1'b0;
            unsupported_instr = 1'b1;
           end
           endcase 
        end

        OPCODE_STYPE: begin // S-TYPE (STORE)
            alusrc = 1'b1;
            mem_wen = 1'b1;
            imm_sel = IMM_S;
            aluop = ALU_ADD;
            case (funct3)
            3'b000: mem_wstrb = WSTRB_B; // SB
            3'b001: mem_wstrb = WSTRB_H; // SH
            3'b010: mem_wstrb = WSTRB_W; // SW
            default: begin
                mem_wen = 1'b0;
                unsupported_instr = 1'b1;
            end
            endcase
        end

        OPCODE_BTYPE: begin // B-TYPE (BRANCHES)
            alusrc = 1'b0;
            imm_sel = IMM_B;
            br_sel = (funct3_lower) ? BR_EQLT : BR_NQLT; // BNE/BEQ, BLT/BGE, BLTU/BGEU
            case(funct3_upper)
            2'b00: aluop = ALU_SUB;  // BEQ  (000) or BNE  (001)
            2'b10: aluop = ALU_SLT;  // BLT  (100) or BGE  (101)
            2'b11: aluop = ALU_SLTU; // BLTU (110) or BGEU (111)
            default: begin
                unsupported_instr = 1'b1;
            end
            endcase
        end

        OPCODE_JAL: begin // JAL
            br_sel = BR_ALWAYS;
            imm_sel = IMM_J;
            reg_wen = (rd_addr != 5'd0);
        end

        OPCODE_JALR: begin // JALR
            is_jalr = 1'b1;
            br_sel = BR_ALWAYS;
            imm_sel = IMM_I;
            reg_wen = (rd_addr != 5'd0);
            alusrc = 1'b1; // op with IMM
            aluop = ALU_ADD; // target addr = rs1 + imm
            if (funct3 != 3'b000) begin // Unsupported Instruction
                br_sel = BR_NONE;
                reg_wen = 1'b0;
                unsupported_instr = 1'b1;
            end
        end

        OPCODE_MISCMEM: begin // FENCE: no-op (single in-order core, memory accesses stay in order)
            alusrc = 1'b1;
            unsupported_instr = (funct3 != 3'b000);
        end

        OPCODE_SYSTEM: begin
            alusrc = 1'b1; // rs2 is never used
            if (WFI && instr == 32'h10500073) begin
                sys_op = SYS_WFI;
            end else if (!ZICSR) begin
                unsupported_instr = 1'b1;
            end else if (funct3 == 3'b000) begin
                case (instr)
                32'h00000073: sys_op = SYS_ECALL;
                32'h00100073: sys_op = SYS_EBREAK;
                32'h30200073: sys_op = SYS_MRET;
                32'h10500073: ; // WFI: allowed to be a no-op
                default: unsupported_instr = 1'b1;
                endcase
            end else begin
                aluop   = ALU_OP1; // the CSR operand travels in alu_result
                csr_imm = funct3[2];
                reg_wen = (rd_addr != 5'd0);
                case (funct3[1:0])
                2'b01: begin sys_op = SYS_CSRRW; csr_wen = 1'b1; end
                2'b10: begin sys_op = SYS_CSRRS; csr_wen = (rs1_addr != 5'd0); end
                2'b11: begin sys_op = SYS_CSRRC; csr_wen = (rs1_addr != 5'd0); end
                default: begin // funct3 = 100
                    reg_wen = 1'b0;
                    unsupported_instr = 1'b1;
                end
                endcase
            end
        end

        default: begin
            unsupported_instr = 1'b1;
        end
    endcase
  end

  // Immediate generator
  mrv32_imm_gen immgen (
    .instr(instr),
    .imm_sel(imm_sel),
    .imm(imm)
  );

endmodule