/* Dot product: loads plus multiply-accumulate. */
#include "mrv32_bench.h"

#define N BENCH_SIZE(64, 2048)

static int a[N], b[N];

BENCH_KERNEL int dotprod(const int* x, const int* y, int n) {
    int acc = 0;
    for (int i = 0; i < n; i++) acc += x[i] * y[i];
    return acc;
}

int main(void) {
    for (int i = 0; i < N; i++) {
        a[i] = i;
        b[i] = N - i;
    }

    bench_start(1);
    int dot = dotprod(a, b, N);
    bench_stop();

    /* sum of i*(N-i) = (N-1)*N*(N+1)/6 */
    return bench_check("dotprod", dot, (uint32_t)((uint64_t)(N - 1) * N * (N + 1) / 6));
}
