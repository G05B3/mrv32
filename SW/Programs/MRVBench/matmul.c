/* Square matrix multiplication: nested loops, dominated by multiplications. */
#include "mrv32_bench.h"

#define N BENCH_SIZE(8, 16)

static uint32_t a[N][N], b[N][N], c[N][N];

BENCH_KERNEL void matmul(void) {
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            uint32_t acc = 0;
            for (int k = 0; k < N; k++) acc += a[i][k] * b[k][j];
            c[i][j] = acc;
        }
}

int main(void) {
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) {
            a[i][j] = bench_rand() & 0xff;
            b[i][j] = bench_rand() & 0xff;
        }

    bench_start(1);
    matmul();
    bench_stop();

    /* Freivalds' check: C*x must equal A*(B*x) */
    uint32_t x[N], bx[N];
    int wrong = 0;
    for (int i = 0; i < N; i++) x[i] = bench_rand() & 0xff;
    for (int i = 0; i < N; i++) {
        bx[i] = 0;
        for (int j = 0; j < N; j++) bx[i] += b[i][j] * x[j];
    }
    for (int i = 0; i < N; i++) {
        uint32_t left = 0, right = 0;
        for (int j = 0; j < N; j++) {
            left += c[i][j] * x[j];
            right += a[i][j] * bx[j];
        }
        wrong += left != right;
    }
    return bench_check("matmul: wrong rows", wrong, 0);
}
