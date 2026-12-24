/* Minimal riscv-tests environment for MRV32. The user-level (RV32U) variant uses no CSRs.
 * The machine-level (RV32M) variant sends traps to the test's mtvec_handler.
 * PASS writes 0 to TOHOST; FAIL writes the number of the failing test case.
 * MRV_TOHOST is defined by the linker script (SW/Link/memmap.ldh). */
#ifndef MRV32_RISCV_TEST_H
#define MRV32_RISCV_TEST_H

#define TESTNUM gp

#define RVTEST_RV32U .macro init; .endm
#define RVTEST_RV64U RVTEST_RV32U

#ifdef __riscv_zicsr
#include "encoding.h"
#define RVTEST_RV32M           \
        .macro init;           \
        la t0, trap_vector;    \
        csrw mtvec, t0;        \
        j 2f;                  \
        .align 2;              \
        .weak mtvec_handler;   \
trap_vector:                   \
        la t5, mtvec_handler;  \
        beqz t5, 1f;           \
        jr t5;                 \
1:      li t5, MRV_UNEXPECTED_TRAP; \
        la t0, MRV_TOHOST;     \
        sw t5, 0(t0);          \
1:      j 1b;                  \
2:      nop;                   \
        .endm
#define MRV_UNEXPECTED_TRAP 1337
#endif

#define RVTEST_CODE_BEGIN  \
        .text;             \
        .globl _start;     \
_start: li TESTNUM, 0; init;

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
