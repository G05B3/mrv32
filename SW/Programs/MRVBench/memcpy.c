/* Word-by-word memory copy: alternating loads and stores. */
#include "mrv32_bench.h"

#define N BENCH_SIZE(256, 8192)

static uint32_t src[N], dst[N];

BENCH_KERNEL void copy(uint32_t* to, const uint32_t* from, int n) {
    for (int i = 0; i < n; i++) to[i] = from[i];
}

int main(void) {
    for (int i = 0; i < N; i++) src[i] = bench_rand();

    bench_start(1);
    copy(dst, src, N);
    bench_stop();

    int wrong = 0;
    for (int i = 0; i < N; i++) wrong += dst[i] != src[i];
    return bench_check("memcpy: wrong words", wrong, 0);
}
