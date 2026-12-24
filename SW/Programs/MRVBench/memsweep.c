/*
 * Reads arrays of growing size, always with the same number of loads, 16 bytes apart.
 * Without a cache every size takes equally long; with one, the time jumps where the
 * array stops fitting. The region id is the array size in KiB.
 */
#include "mrv32_bench.h"

#define MAX_KIB BENCH_SIZE(4, 64)
#define LOADS   BENCH_SIZE(512, 8192) /* at least one full pass over the largest array */
#define STRIDE  4                     /* words */

static uint32_t data[MAX_KIB * 256];

BENCH_KERNEL uint32_t sweep(const uint32_t* p, uint32_t words, int loads) {
    uint32_t sum = 0, i = 0;
    while (loads--) {
        sum += p[i];
        i = (i + STRIDE) & (words - 1);
    }
    return sum;
}

int main(void) {
    for (uint32_t i = 0; i < MAX_KIB * 256; i++) data[i] = i;

    int errors = 0;
    for (uint32_t kib = 1; kib <= MAX_KIB; kib *= 2) {
        uint32_t words = kib * 256, n = words / STRIDE; /* n loads per pass */

        bench_start(kib);
        uint32_t sum = sweep(data, words, LOADS);
        bench_stop();

        errors += bench_check("memsweep", sum, LOADS / n * (STRIDE * (n * (n - 1) / 2)));
    }
    return errors;
}
