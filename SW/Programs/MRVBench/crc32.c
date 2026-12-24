/* CRC-32: builds the lookup table (shifts and logic), then uses it (byte loads, lookups). */
#include "mrv32_bench.h"

#define N BENCH_SIZE(512, 8192)

static uint32_t table[256];
static uint8_t data[N];

BENCH_KERNEL void make_table(void) {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xedb88320u ^ (c >> 1) : c >> 1;
        table[i] = c;
    }
}

BENCH_KERNEL uint32_t crc32(uint32_t crc, const uint8_t* p, int n) {
    crc = ~crc;
    while (n--) crc = table[(crc ^ *p++) & 0xff] ^ (crc >> 8);
    return ~crc;
}

int main(void) {
    for (int i = 0; i < N; i++) data[i] = bench_rand() >> 24;

    bench_start(1);
    make_table();
    bench_stop();

    bench_start(2);
    uint32_t crc = crc32(0, data, N);
    bench_stop();

    /* Standard check value, and: a message followed by its own CRC gives a fixed CRC */
    uint8_t tail[4] = {crc, crc >> 8, crc >> 16, crc >> 24};
    return bench_check("crc32: check value", crc32(0, (const uint8_t*)"123456789", 9), 0xcbf43926u) |
           bench_check("crc32: residue", crc32(crc, tail, 4), 0x2144df1cu);
}
