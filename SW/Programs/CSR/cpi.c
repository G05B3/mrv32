/* Measures its own CPI with mcycle/minstret, and checks that the numbers make sense. */
#include "mrv32_csr.h"
#include "mrv32_printf.h"

#define N 100

int main(void) {
    uint32_t c0 = mrv_cycles(), i0 = mrv_instret();
    uint32_t n = N;
    __asm__ volatile("1: addi %0, %0, -1\n bnez %0, 1b" : "+r"(n)); /* 2N instructions */
    uint32_t i1 = mrv_instret(), c1 = mrv_cycles();

    uint32_t instrs = i1 - i0, cycles = c1 - c0;
    mrv_printf("instret=%u cycles=%u CPI*100=%u\n", instrs, cycles, cycles * 100 / instrs);

    if (instrs < 2 * N || instrs > 2 * N + 10) return 1; /* loop plus a little setup */
    if (cycles < instrs) return 2;                       /* at most one instruction per cycle */
    if (cycles > 20 * instrs) return 3;
    return 0;
}
