/* A typical small MCU program: sleep, and let a timer and another device wake the core.
   make sim PROG=blink CORES=work_zicsr */
#include "mrv32_printf.h"
#include "mrv32_csr.h"

/* Devices of the simulation: a write of N starts them, and N cycles later they interrupt.
   A write also ends the interrupt. */
#define TIMER  (*(volatile uint32_t *)0x10000044)
#define BUTTON (*(volatile uint32_t *)0x10000048)

static volatile uint32_t ticks, presses;

__attribute__((interrupt("machine"), aligned(4))) static void handler(void) {
    uint32_t cause = mrv_csr_read(mcause);
    if (cause == MRV_CAUSE_TIMER) {
        TIMER = 500;
        ticks++;
    } else if (cause == MRV_CAUSE_EXTERNAL) {
        BUTTON = 1200;
        presses++;
    } else {
        mrv_exit(2);
    }
}

int main(void) {
    mrv_csr_write(mtvec, handler);
    mrv_csr_write(mie, MRV_IRQ_TIMER | MRV_IRQ_EXTERNAL);
    TIMER = 500;
    BUTTON = 1200;

    uint32_t seen = 0;
    while (seen < 10) {
        /* Check and sleep with interrupts off. Otherwise one could come in between, and wfi
           would wait for the next. wfi wakes up all the same, and then the handler runs */
        mrv_irq_disable();
        if (ticks == seen) mrv_wfi();
        mrv_irq_enable();
        if (ticks != seen) {
            seen = ticks;
            mrv_printf("tick %d, %d presses\n", (int)seen, (int)presses);
        }
    }
    return presses < 3;
}
