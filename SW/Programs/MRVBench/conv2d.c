/* 3x3 convolution over an image, as in image processing and neural networks. */
#include "mrv32_bench.h"

#define H BENCH_SIZE(12, 32)
#define W BENCH_SIZE(12, 32)

static int image[H][W], out[H][W];
static volatile int coeffs[3][3] = {{1, 2, 1}, {2, 4, 2}, {1, 2, 1}}; /* sum = 16 */

BENCH_KERNEL void conv2d(const int k[3][3]) {
    for (int r = 1; r < H - 1; r++)
        for (int c = 1; c < W - 1; c++) {
            int acc = 0;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++) acc += image[r + i - 1][c + j - 1] * k[i][j];
            out[r][c] = acc;
        }
}

int main(void) {
    int k[3][3]; /* copied from volatile, so the compiler cannot use the values */
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) k[i][j] = coeffs[i][j];
    for (int r = 0; r < H; r++)
        for (int c = 0; c < W; c++) image[r][c] = 3 * r + 5 * c;

    bench_start(1);
    conv2d(k);
    bench_stop();

    /* A symmetric kernel only scales a linear ramp, by the sum of its coefficients */
    int wrong = 0;
    for (int r = 1; r < H - 1; r++)
        for (int c = 1; c < W - 1; c++) wrong += out[r][c] != 16 * image[r][c];
    return bench_check("conv2d: wrong pixels", wrong, 0);
}
