/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_PAL_PORT_H
#define PROBEX_PAL_PORT_H

#include <stdint.h>

#include "esp_attr.h"
#include "esp_rom_sys.h"

/* Place timing-critical wire routines in IRAM so flash cache misses do not
 * disturb SWD/JTAG/cJTAG/WCH edges while Wi-Fi runs. */
#define PROBER_DEBUG_RAMFUNC IRAM_ATTR
#define PROBER_DEBUG_COLD_RAMFUNC
#define PROBER_DEBUG_RAMFUNC_WITH_ALIGNMENT(alignment) IRAM_ATTR __attribute__((aligned(alignment)))
#define PROBER_EXECUTABLE_ILM IRAM_ATTR
#define PROBER_NONCACHEABLE_BSS(alignment) __attribute__((aligned(alignment)))
#define PROBER_AHB_DMA

/* Implemented in main/esp_pal.c to avoid pulling ESP-IDF's riscv/encoding.h
 * (which collides with ProbeX's DCSR_STEP macro) into protocol headers. */
uint32_t probex_esp_cycle_count(void);
uint64_t probex_esp_cycles64_now(void);

static inline uint32_t probex_pal_irq_lock(void)
{
    uint32_t prev;
    __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(prev) :: "memory");
    return prev & 8U;
}

static inline void probex_pal_irq_unlock(uint32_t state)
{
    if (state & 8U) {
        __asm__ volatile("csrrsi zero, mstatus, 8" ::: "memory");
    }
}

static inline uint32_t probex_pal_cycles32_now(void)
{
    return probex_esp_cycle_count();
}

static inline uint64_t probex_pal_cycles_now(void)
{
    return probex_esp_cycles64_now();
}

static inline void probex_pal_delay_us(uint32_t delay_us)
{
    esp_rom_delay_us(delay_us);
}

#endif /* PROBEX_PAL_PORT_H */
