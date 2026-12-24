#pragma once
#include <stdint.h>
#include "mrv32_printf.h"

/*
 * Support for MRVBench programs. The rules of the suite:
 *
 *   - Time only the kernel: bench_start() / bench_stop() around it. These are plain stores
 *     that the testbench recognises, so they work on every core version.
 *   - Check the result after bench_stop(), and return 0 only if it is right.
 *   - Put the kernel in a BENCH_KERNEL function, so that it is not optimised away or
 *     merged with the code around it.
 *   - Support two sizes with BENCH_SIZE(small, large).
 */

#ifdef BENCH_LARGE
#define BENCH_SIZE(small, large) (large)
#else
#define BENCH_SIZE(small, large) (small)
#endif

#define BENCH_KERNEL __attribute__((noinline, noclone))

/* The id (not 0) tells regions apart when a program has several */
static inline void bench_start(uint32_t id) {
    __asm__ volatile("" ::: "memory");
    *(volatile uint32_t*)MRV_BENCH_MARK = id;
    __asm__ volatile("" ::: "memory");
}

static inline void bench_stop(void) { bench_start(0); }

/* Reproducible pseudo-random numbers (xorshift32) */
static uint32_t bench_seed = 2463534242u;
static inline uint32_t bench_rand(void) {
    bench_seed ^= bench_seed << 13;
    bench_seed ^= bench_seed >> 17;
    bench_seed ^= bench_seed << 5;
    return bench_seed;
}

/* Returns 0 if the values match, else prints them and returns 1 */
static int bench_check(const char* what, uint32_t got, uint32_t expected) {
    if (got == expected) return 0;
    mrv_printf("%s: got %x, expected %x\n", what, got, expected);
    return 1;
}
