/* Recursive quicksort of random numbers: branches that are hard to predict. */
#include "mrv32_bench.h"

#define N BENCH_SIZE(128, 2048)

static uint32_t v[N];

BENCH_KERNEL void quicksort(uint32_t* a, int lo, int hi) {
    while (lo < hi) {
        uint32_t pivot = a[(lo + hi) >> 1];
        int i = lo, j = hi;
        while (i <= j) {
            while (a[i] < pivot) i++;
            while (a[j] > pivot) j--;
            if (i <= j) {
                uint32_t t = a[i];
                a[i++] = a[j];
                a[j--] = t;
            }
        }
        /* Recurse into the smaller part, loop on the other: bounded stack depth */
        if (j - lo < hi - i) {
            quicksort(a, lo, j);
            lo = i;
        } else {
            quicksort(a, i, hi);
            hi = j;
        }
    }
}

int main(void) {
    uint32_t sum = 0, xor = 0;
    for (int i = 0; i < N; i++) {
        v[i] = bench_rand();
        sum += v[i];
        xor ^= v[i];
    }

    bench_start(1);
    quicksort(v, 0, N - 1);
    bench_stop();

    int unordered = 0;
    for (int i = 0; i < N; i++) {
        if (i) unordered += v[i - 1] > v[i];
        sum -= v[i];
        xor ^= v[i];
    }
    return bench_check("quicksort: out of order", unordered, 0) |
           bench_check("quicksort: elements changed", sum | xor, 0);
}
