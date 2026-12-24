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
