#pragma once
/*
 * CoreMark settings for MRV32. CoreMark itself (third_party/coremark) stays unmodified;
 * this folder is the part that every platform has to supply.
 */
#include <stddef.h>
#include <stdint.h>

#define HAS_FLOAT        0
#define HAS_TIME_H       0
#define USE_CLOCK        0
#define HAS_STDIO        0
#define HAS_PRINTF       0
#define MAIN_HAS_NOARGC  1
#define MAIN_HAS_NORETURN 0
#define MULTITHREAD      1
#define SEED_METHOD      SEED_VOLATILE
#define MEM_METHOD       MEM_STACK
#define MEM_LOCATION     "STACK"
#define COMPILER_VERSION "GCC " __VERSION__
#ifndef COMPILER_FLAGS
#define COMPILER_FLAGS   "see the suite file"
#endif

typedef int16_t   ee_s16;
typedef uint16_t  ee_u16;
typedef int32_t   ee_s32;
typedef uint8_t   ee_u8;
typedef uint32_t  ee_u32;
typedef uintptr_t ee_ptr_int;
typedef size_t    ee_size_t;
typedef ee_u32    CORE_TICKS;

#define align_mem(x) (void *)(4 + (((ee_ptr_int)(x)-1) & ~3))

extern ee_u32 default_num_contexts;

typedef struct CORE_PORTABLE_S { ee_u8 portable_id; } core_portable;

void portable_init(core_portable *p, int *argc, char *argv[]);
void portable_fini(core_portable *p);
int  ee_printf(const char *fmt, ...);

#if !defined(PROFILE_RUN) && !defined(PERFORMANCE_RUN) && !defined(VALIDATION_RUN)
#define PERFORMANCE_RUN 1
#endif
