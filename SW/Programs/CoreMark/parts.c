/*
 * The parts of CoreMark on their own, after a short start, to measure power (HW/Synth/power.sh).
 * They call the original functions, but this is not CoreMark: it has no score.
 *   PART 1: lists, 2: matrices, 3: state machine, 4: wait for a flag, as a control core does,
 *        5: sleep with wfi until a device is done (a timer in the simulation)
 */
#include "coremark.h"
#include "mrv32_bench.h"

/* Referred to by core_util.c */
volatile ee_s32 seed1_volatile, seed2_volatile, seed3_volatile, seed4_volatile, seed5_volatile;
int ee_printf(const char *fmt, ...) { (void)fmt; return 0; }

static ee_u32 block[TOTAL_DATA_SIZE / 4 + 8], matrix_block[TOTAL_DATA_SIZE / 4 + 8], state_block[TOTAL_DATA_SIZE / 4 + 8];
volatile int flag;

int main(void) {
#if PART == 1
    static core_results r; /* sorting the list also runs the other two parts */
    r.seed3 = 0x66;
    r.datasize = TOTAL_DATA_SIZE;
    r.memblock[3] = state_block;
    core_init_matrix(TOTAL_DATA_SIZE, matrix_block, 0, &r.mat);
    core_init_state(TOTAL_DATA_SIZE, 0, (ee_u8 *)state_block);
    r.list = core_list_init(TOTAL_DATA_SIZE, (list_head *)block, 0);
    bench_start(1);
    core_bench_list(&r, 1);
#elif PART == 2
    static mat_params m;
    core_init_matrix(TOTAL_DATA_SIZE, block, 0, &m);
    bench_start(1);
    core_bench_matrix(&m, 0x66, 0);
#elif PART == 3
    core_init_state(TOTAL_DATA_SIZE, 0, (ee_u8 *)block);
    bench_start(1);
    core_bench_state(TOTAL_DATA_SIZE, (ee_u8 *)block, 0, 0, 0x66, 0);
#elif PART == 5
    bench_start(1);
    *(volatile ee_u32 *)0x10000040 = 3000;
    __asm__ volatile("wfi");
#else
    bench_start(1);
    for (int i = 0; i < 2000 && !flag; i++) { } /* gives up, so that the program ends */
#endif
    bench_stop();
    return 0;
}
