#pragma once
#include <stdint.h>

/* CSR access for core v1.2 and later. Compile with -march=rv32i_zicsr (mrvtest.py does). */

#define mrv_csr_read(csr) \
    ({ uint32_t v_; __asm__ volatile("csrr %0, " #csr : "=r"(v_)); v_; })
#define mrv_csr_write(csr, value) \
    __asm__ volatile("csrw " #csr ", %0" : : "r"((uint32_t)(value)))

/* Low halves only: enough for differences below 2^32 */
static inline uint32_t mrv_cycles(void)  { return mrv_csr_read(mcycle); }
static inline uint32_t mrv_instret(void) { return mrv_csr_read(minstret); }

/* Interrupts, v1.92 and later. Bits of mie and mip, and values of mcause.
   The handler: __attribute__((interrupt("machine"), aligned(4))), its address in mtvec */
#define MRV_IRQ_TIMER       (1u << 7)
#define MRV_IRQ_EXTERNAL    (1u << 11)
#define MRV_CAUSE_TIMER     0x80000007u
#define MRV_CAUSE_EXTERNAL  0x8000000Bu

static inline void mrv_irq_enable(void)  { __asm__ volatile("csrsi mstatus, 8" : : : "memory"); }
static inline void mrv_irq_disable(void) { __asm__ volatile("csrci mstatus, 8" : : : "memory"); }

/* Sleeps until a device needs attention: an interrupt enabled in mie, even while they are disabled in mstatus */
static inline void mrv_wfi(void)         { __asm__ volatile("wfi" : : : "memory"); }
