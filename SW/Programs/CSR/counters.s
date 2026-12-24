# mcycle advances by exactly one per cycle, and a write replaces the increment.
# Self-checking: writes 0 to TOHOST on success, or the number of the failing check.
.globl _start
_start:
    li   x31, 0x10000010

    li   x30, 1              # back-to-back reads are one cycle apart
    csrr x1, mcycle
    csrr x2, mcycle
    sub  x3, x2, x1
    li   x4, 1
    bne  x3, x4, fail

    li   x30, 2              # write then read
    csrwi mcycle, 0
    csrr x1, mcycle
    bnez x1, fail

    li   x30, 3              # carry into mcycleh
    csrwi mcycleh, 0
    li   x1, -1
    csrw mcycle, x1
    nop
    csrr x2, mcycleh
    li   x4, 1
    bne  x2, x4, fail

    li   x30, 4              # user-level alias reads the same counter
    csrr x1, mcycle
    csrr x2, 0xc00
    sub  x3, x2, x1
    bne  x3, x4, fail

    li   x30, 0
fail:
    sw   x30, 0(x31)
1:  j 1b
