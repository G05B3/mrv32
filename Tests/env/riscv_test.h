/* Minimal riscv-tests environment for MRV32: no CSRs, no traps, no FENCE.
 * PASS writes 0 to TOHOST; FAIL writes the number of the failing test case.
 * MRV_TOHOST is defined by the linker script (SW/Link/memmap.ldh). */
#ifndef MRV32_RISCV_TEST_H
#define MRV32_RISCV_TEST_H

#define TESTNUM gp

#define RVTEST_RV32U
#define RVTEST_RV64U

#define RVTEST_CODE_BEGIN  \
        .text;             \
        .globl _start;     \
_start: li TESTNUM, 0;

#define RVTEST_CODE_END

#define RVTEST_PASS        \
        li a0, 0;          \
        la t0, MRV_TOHOST; \
        sw a0, 0(t0);      \
1:      j 1b;

#define RVTEST_FAIL        \
        la t0, MRV_TOHOST; \
        sw TESTNUM, 0(t0); \
1:      j 1b;

#define EXTRA_DATA
#define RVTEST_DATA_BEGIN .align 4;
#define RVTEST_DATA_END

#endif
