#include "coremark.h"
#include "mrv32_bench.h"

#if VALIDATION_RUN
#define SEED1 0x3415
#define SEED2 0x3415
#define LIST_CRC   0xe3c1
#define MATRIX_CRC 0x0747
#define STATE_CRC  0x8d84
#else
#define SEED1 0
#define SEED2 0
#define LIST_CRC   0xe714
#define MATRIX_CRC 0x1fd7
#define STATE_CRC  0x8e3a
#endif
volatile ee_s32 seed1_volatile = SEED1;
volatile ee_s32 seed2_volatile = SEED2;
volatile ee_s32 seed3_volatile = 0x66;
volatile ee_s32 seed4_volatile = ITERATIONS;
volatile ee_s32 seed5_volatile = 0;

ee_u32 default_num_contexts = 1;

/*
 * The testbench counts the cycles between these two, because the plain core has no cycle
 * counter. The program therefore sees a time of 0, and says that it ran for less than 10
 * seconds. That is true: a simulation cannot run that long.
 */
void start_time(void) { bench_start(1); }
void stop_time(void) { bench_stop(); }
CORE_TICKS get_time(void) { return 0; }
secs_ret time_in_secs(CORE_TICKS ticks) { return ticks; }

void portable_init(core_portable *p, int *argc, char *argv[]) {
    (void)argc, (void)argv;
    p->portable_id = 1;
}

/* Called at the very end: the exit code is 0 only if all three results are right */
void portable_fini(core_portable *p) {
    const core_results *r = (const core_results *)((char *)p - offsetof(core_results, port));
    mrv_exit(r->crclist != LIST_CRC || r->crcmatrix != MATRIX_CRC || r->crcstate != STATE_CRC);
}

/* What CoreMark needs of printf: %s %d %u %x, with l, and zero padding as in %04x */
int ee_printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    for (; *fmt; fmt++) {
        if (*fmt != '%') { mrv_putchar(*fmt); continue; }
        unsigned width = 0;
        for (fmt++; (*fmt >= '0' && *fmt <= '9') || *fmt == 'l'; fmt++)
            if (*fmt != 'l') width = width * 10 + (unsigned)(*fmt - '0');
        if (*fmt == 's') { mrv_puts(va_arg(ap, const char *)); continue; }
        uint32_t v = va_arg(ap, uint32_t), base = *fmt == 'x' ? 16 : 10;
        if (*fmt == 'd') { mrv_print_i32((int32_t)v); continue; }
        for (uint32_t limit = base; width > 1; width--, limit *= base)
            if (v < limit) {
                /* one zero for every missing digit */
                for (; width > 1; width--, limit *= base) mrv_putchar('0');
                break;
            }
        mrv_print_u32(v, base, 0);
    }
    va_end(ap);
    return 0;
}
