# What an interrupt must do, step by step. Exit code 0, or the number of the step that failed (x9).
# The handlers are a vector table: slot 0 for exceptions, 7 for the timer, 11 for the external line.
# x26 = mepc of the last interrupt, x27 = its mcause, x25 = number of interrupts
    .globl _start
_start:
    li    x28, 0x10000000
    li    x25, 0
    la    x1, table + 1        # vectored
    csrw  mtvec, x1
    csrr  x2, mtvec
    li    x9, 1                # mtvec reads back
    bne   x1, x2, fail

    li    x9, 2                # only the bits of the two lines exist in mie
    li    x1, -1
    csrw  mie, x1
    csrr  x2, mie
    li    x3, 0x880
    bne   x2, x3, fail
    csrw  mie, x0

    li    x9, 3                # a line shows up in mip but does nothing without mie
    csrsi mstatus, 8
    li    x1, 1
    sw    x1, 0x44(x28)
    li    x4, 100
1:  addi  x4, x4, -1
    csrr  x2, mip
    andi  x2, x2, 0x80
    bnez  x2, 1f
    bnez  x4, 1b
    j     fail
1:  bnez  x25, fail

    li    x9, 4                # enabling it takes the interrupt before the next instruction
    li    x1, 0x80
    csrw  mie, x1
first:
    li    x5, 1
    li    x6, 1
    bne   x25, x6, fail
    la    x1, first
    bne   x26, x1, fail
    li    x1, 0x80000007
    bne   x27, x1, fail

    li    x9, 5                # the same with mstatus.MIE; both lines wait, and the external one goes first
    csrci mstatus, 8
    li    x1, 0x880
    csrw  mie, x1
    li    x1, 1
    sw    x1, 0x44(x28)
    sw    x1, 0x48(x28)
    li    x4, 40
1:  addi  x4, x4, -1
    bnez  x4, 1b
    li    x6, 1
    bne   x25, x6, fail        # nothing yet
    li    x24, 0               # collects the causes in order
    csrsi mstatus, 8
second:
    li    x5, 2
    li    x6, 3
    bne   x25, x6, fail
    li    x1, 0xb7
    bne   x24, x1, fail
    la    x1, second
    bne   x26, x1, fail

    li    x9, 6                # sleep: the interrupt comes with the PC after wfi
    li    x1, 300              # not before the wfi, on any memory: it would then wait forever
    sw    x1, 0x48(x28)
    wfi
third:
    li    x5, 3
    li    x6, 4
    bne   x25, x6, fail
    la    x1, third
    bne   x26, x1, fail

    li    x9, 7                # interrupts off: wfi still wakes up, and just goes on
    csrci mstatus, 8
    li    x1, 60
    sw    x1, 0x44(x28)
    wfi
    li    x6, 4
    bne   x25, x6, fail
    csrr  x2, mip
    li    x1, 0x80
    bne   x2, x1, fail

    li    x9, 8                # served without a handler: enabling interrupts now does nothing
    sw    x0, 0x44(x28)
    csrsi mstatus, 8
    nop
    nop
    li    x6, 4
    bne   x25, x6, fail

    li    x9, 9                # exceptions still go to slot 0, also with MODE = 1
    li    x23, 0
    ecall
    li    x1, 11
    bne   x23, x1, fail

    li    x9, 10               # MODE = 1 rounds BASE down to a multiple of 64, MODE = 0 does not
    la    x1, table
    addi  x2, x1, 0x25
    csrw  mtvec, x2
    csrr  x3, mtvec
    addi  x4, x1, 1
    bne   x3, x4, fail
    la    x1, direct
    csrw  mtvec, x1
    csrr  x3, mtvec
    bne   x3, x1, fail

    li    x9, 11               # MODE = 0: every interrupt goes to BASE
    li    x22, 0
    li    x1, 300
    sw    x1, 0x48(x28)
    wfi
    li    x1, 0x8000000b
    bne   x22, x1, fail

    li    x9, 12               # counters carry into their upper parts
    csrw  mcycleh, x0
    li    x1, -200
    csrw  mcycle, x1
    csrwi mcycleh, 5
    li    x4, 150
1:  addi  x4, x4, -1
    bnez  x4, 1b
    csrr  x2, mcycleh
    csrr  x3, mcycle
    li    x1, 6
    bne   x2, x1, fail
    li    x1, 20000
    bgeu  x3, x1, fail
    li    x9, 13
    csrwi minstreth, 7
    li    x1, -3
    csrw  minstret, x1
    nop                        # -3
    nop                        # -2
    csrr  x2, minstreth        # -1
    csrr  x3, minstreth        # 0, one up
    csrr  x4, minstret         # 1
    li    x1, 7
    bne   x2, x1, fail
    li    x1, 8
    bne   x3, x1, fail
    li    x1, 1
    bne   x4, x1, fail

    li    x9, 0
fail:
    sw    x9, 0x10(x28)
1:  j     1b

    .align 2
direct:
    csrr  x22, mcause
    sw    x0, 0x48(x28)
    mret

    .align 6
table:
    j     exception
    .rept 6
    j     unexpected
    .endr
    j     timer
    .rept 3
    j     unexpected
    .endr
    j     external
unexpected:
    li    x9, 99
    j     fail
exception:
    csrr  x23, mcause
    csrr  x20, mepc
    addi  x20, x20, 4
    csrw  mepc, x20
    mret
timer:
    sw    x0, 0x44(x28)
    slli  x24, x24, 4
    addi  x24, x24, 7
    j     common
external:
    sw    x0, 0x48(x28)
    slli  x24, x24, 4
    addi  x24, x24, 11
common:
    csrr  x26, mepc
    csrr  x27, mcause
    addi  x25, x25, 1
    mret
