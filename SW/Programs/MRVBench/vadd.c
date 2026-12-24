/* Element-wise vector addition: two loads, one store. */
#include "mrv32_bench.h"

#define N BENCH_SIZE(256, 8192)

static uint32_t a[N], b[N], c[N];

BENCH_KERNEL void vadd(uint32_t* z, const uint32_t* x, const uint32_t* y, int n) {
    for (int i = 0; i < n; i++) z[i] = x[i] + y[i];
}

int main(void) {
    for (int i = 0; i < N; i++) {
        a[i] = bench_rand();
        b[i] = i - a[i]; /* so that a + b = i */
    }

    bench_start(1);
    vadd(c, a, b, N);
    bench_stop();

    int wrong = 0;
    for (int i = 0; i < N; i++) wrong += c[i] != (uint32_t)i;
    return bench_check("vadd: wrong elements", wrong, 0);
}
