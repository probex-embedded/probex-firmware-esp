/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBER_ARM_JTAG_H
#define PROBER_ARM_JTAG_H

#include "probex_features.h"
#include "probex_protocol.h"
#include "probex_pal.h"

/* Acknowledge codes in the shared ARM register reply format. */
typedef enum {
    ARM_JTAG_REPLY_OK = 1U,
    ARM_JTAG_REPLY_FAULT = 4U,
    ARM_JTAG_REPLY_PROTOCOL_ERROR = 7U,
} arm_jtag_reply_t;

#if PROBEX_ENABLE_ARM
#include "jtag_tap.h"

#define ARM_JTAG_MAX_CHAIN_TAPS 16U
#define ARM_JTAG_MAX_CHAIN_IR_BITS 64U
bool arm_jtag_active(void);
bool arm_jtag_selected(void);
void arm_jtag_forget(void);
probex_status_t arm_jtag_attach(uint32_t hz, uint8_t bypass_ir, bool from_idle, uint32_t *id);
probex_status_t arm_jtag_attach_chain(uint32_t hz, const uint8_t *ir_lengths, unsigned count,
                                     unsigned active, bool from_idle, uint32_t *id);
bool arm_jtag_dap_in_idle(void);
jtag_tap_state_t arm_jtag_raw_state(void);
void arm_jtag_note_raw(uint64_t tms, unsigned bits);
unsigned arm_jtag_batch_clock_unit(void);
bool arm_jtag_uses_protocol_v1(void);
probex_status_t arm_jtag_batch_word(uint8_t flags, uint32_t *value, bool *target_fault);

arm_jtag_reply_t arm_jtag_exchange(uint8_t flags, uint32_t *value);
probex_status_t arm_jtag_memory(uint8_t ap, uint32_t address, unsigned words,
                               const uint8_t *write, uint8_t *read);
/* The caller owns SELECT1, SELECT, CSW and the high TAR word. */
probex_status_t arm_jtag_apv2_window(uint32_t address, unsigned words, const uint8_t *write, uint8_t *read);
probex_status_t arm_jtag_sample_begin(uint8_t ap, uint32_t address);
bool arm_jtag_sample_bypass(void);
#ifdef PROBEX_ARM_REGION_LIMIT
probex_status_t arm_jtag_read_regions(uint8_t ap, const probex_arm_region_t *runs, unsigned count, uint8_t *data);
#endif
probex_status_t arm_jtag_timer_begin(uint8_t ap, uint32_t address, bool banked);
/** Read a core word after selecting the banked debug window.
 * @param[in] offset Byte offset of DHCSR (0) or DCRDR (8).
 * @param[out] value Word returned after the status check.
 * @param[in] selector Optional DCRSR selector before reading DHCSR.
 * @return Transfer status.
 */
#ifdef PROBEX_ARM_MEM_PIPELINE
probex_status_t arm_jtag_mem_scan(uint32_t address, bool read, uint32_t *value);
#endif
probex_status_t arm_jtag_core_begin(uint8_t ap, uint32_t address);
probex_status_t arm_jtag_core_end(uint8_t ap);
probex_status_t arm_jtag_core_read(unsigned offset, uint32_t *value, const uint8_t *selector);
bool arm_jtag_timer_read(unsigned lane, uint32_t *previous);
probex_status_t arm_jtag_sample_post(uint8_t *previous);
probex_status_t arm_jtag_sample_flush(uint8_t data[4]);
probex_status_t arm_jtag_sample_end(uint8_t ap);
#else
static inline bool arm_jtag_active(void) { return false; }
static inline bool arm_jtag_selected(void) { return false; }
static inline void arm_jtag_forget(void) {}
#endif

#endif
