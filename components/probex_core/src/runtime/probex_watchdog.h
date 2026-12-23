/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_WATCHDOG_H
#define PROBEX_WATCHDOG_H

#include <stdint.h>

#define PROBER_FAULT_USB_DMA_TIMEOUT UINT32_C(0x100)
#define PROBER_FAULT_USB_INIT UINT32_C(0x102)
#define PROBER_FAULT_RECORD_MAGIC UINT32_C(0x50584631) /* PXF1 */

void probex_watchdog_progress(void);
_Noreturn void probex_fatal_reset(uint32_t cause, uint32_t pc, uint32_t value);

#endif
