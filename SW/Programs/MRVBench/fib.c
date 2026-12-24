/* Recursive Fibonacci: almost nothing but calls, returns and stack accesses. */
#include "mrv32_bench.h"

#define N BENCH_SIZE(12, 18)
#define EXPECTED BENCH_SIZE(144, 2584)

/* Without these limits GCC turns most of the recursion into loops */
BENCH_KERNEL __attribute__((optimize("no-optimize-sibling-calls", "no-inline")))
uint32_t fib(uint32_t n) {
    return n < 2 ? n : fib(n - 1) + fib(n - 2);
}

int main(void) {
    bench_start(1);
    uint32_t f = fib(N);
    bench_stop();

    return bench_check("fib", f, EXPECTED);
}
