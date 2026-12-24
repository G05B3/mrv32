# TODO

Provide formal documentation for the considered ISA Subset, memory structure and map and bus protocol

## Considered Instructions

### R-Type
- add, sub
- and, or, xor
- sll, srl, sra
- slt, sltu

### I-Type
- addi
- andi, ori, xori
- slli, srli, srai
- slti, sltiu
- lb, lbu, lh, lhu, lw
- jalr

### S-Type
- sb, sh, sw

### B-Type
- beq, bne, blt, bltu, bge, bgeu

### U-Type
- lui, auipc

### J-Type
- jal

### System (core v1.2 and later)
- csrrw, csrrs, csrrc, csrrwi, csrrsi, csrrci
- ecall, ebreak, mret
- fence, wfi (no-ops)

See HW/RTL/README.md for the implemented CSRs and exceptions.

## Memory Address Map

Memory Address Map can be changed in SW/Link/memmap.mk [REQUIRES REGENERATING THE HEADER WITH "make all" @ SW/ISS]

### RAM

0x00000000 - 0x00100000

### MMIOs

MRV_MMIO_BASE   := 0x10000000

### UART

MRV_UART_TX     := 0x10000000
MRV_UART_STATUS := 0x10000004

### Benchmark timing marker

MRV_BENCH_MARK  := 0x10000030 (a non-zero write starts a timed region, 0 stops it; only the testbench reacts)

### Program end call

MRV_TOHOST      := 0x10000010