/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBEX_RISCV_DEBUG_INTERNAL_H
#define PROBEX_RISCV_DEBUG_INTERNAL_H

#include "riscv_debug.h"
#include "cjtag_gpio.h"
#include "debug_transport.h"
#include "probex_pal.h"
#include "probex_transport.h"
#include "probex_watchdog.h"
#include "riscv_dtm.h"
#include "riscv_sba.h"
#include "wch_sdi.h"
#include "wch_rvswd.h"
#include "jtag_tap.h"

#include <string.h>


static inline uint64_t probex_get_mcycle(void)
{
    return probex_pal_cycles_now();
}

static inline uint64_t rd_run_control_now(void)
{
    return probex_get_mcycle();
}

#define DMI_DM_DATA0        0x04U
#define DMI_DM_DATA1        0x05U
#define DMI_DM_DMCONTROL    0x10U
#define DMI_DM_DMSTATUS     0x11U
#define DMI_DM_HARTINFO     0x12U
#define DMI_DM_ABSTRACTCS   0x16U
#define DMI_DM_COMMAND      0x17U
#define DMI_DM_ABSTRACTAUTO 0x18U
#define DMI_DM_PROGBUF0     0x20U
#define DMI_DM_SBCS         0x38U
#define DMI_DM_SBADDRESS0   0x39U
#define DMI_DM_SBADDRESS1   0x3AU
#define DMI_DM_SBDATA0      0x3CU
#define DMI_DM_SBDATA1      0x3DU

#define DMCONTROL_HALTREQ        (1UL << 31)
#define DMCONTROL_RESUMEREQ      (1UL << 30)
#define DMCONTROL_HARTRESET      (1UL << 29)
#define DMCONTROL_ACKHAVERESET   (1UL << 28)
#define DMCONTROL_ACKUNAVAIL     (1UL << 27)
#define DMCONTROL_HASEL          (1UL << 26)
#define DMCONTROL_HARTSELLO_MASK (0x3FFUL << 16)
#define DMCONTROL_HARTSELHI_MASK (0x3FFUL << 6)
#define DMCONTROL_HARTSEL_MASK   (DMCONTROL_HARTSELLO_MASK | DMCONTROL_HARTSELHI_MASK)
#define DMCONTROL_NDMRESET       (1UL << 1)
#define DMCONTROL_DMACTIVE       (1UL << 0)

#define DMSTATUS_ANYNDMRESETPENDING (1UL << 24)
#define DMSTATUS_STICKYUNAVAIL      (1UL << 23)
#define DMSTATUS_ALLHAVERESET       (1UL << 19)
#define DMSTATUS_ANYHAVERESET       (1UL << 18)
#define DMSTATUS_ALLUNAVAIL         (1UL << 13)
#define DMSTATUS_ANYRESUMEACK       (1UL << 16)
#define DMSTATUS_ANYNONEXISTENT     (1UL << 14)
#define DMSTATUS_ANYUNAVAIL         (1UL << 12)
#define DMSTATUS_ANYRUNNING         (1UL << 10)
#define DMSTATUS_ANYHALTED          (1UL << 8)
#define DMSTATUS_AUTHENTICATED      (1UL << 7)
#define DMSTATUS_AUTHBUSY           (1UL << 6)
#define DMSTATUS_VERSION_MASK       0x0FUL
#define DMSTATUS_VERSION_0_13       2U
#define DMSTATUS_VERSION_1_0        3U

#define ABSTRACTCS_PROGBUFSIZE_MASK (0x1FUL << 24)
#define ABSTRACTCS_BUSY             (1UL << 12)
#define ABSTRACTCS_CMDERR_MASK      (7UL << 8)
#define ABSTRACTCS_DATACOUNT_MASK   0x0FUL
#define ABSTRACTAUTO_AUTOEXECDATA0  (1UL << 0)
#define ABSTRACTAUTO_AUTOEXECDATA3  (1UL << 3)
#define ABSTRACT_POLL_LIMIT         1024U
#define RUN_CONTROL_POLL_LIMIT      1024U
#define FAST_SBA_BUSY_RETRY_LIMIT   2U
#define PROGBUF_STREAM_RETRY_LIMIT  8U

#define COMMAND_AARSIZE_SHIFT      20U
#define COMMAND_POSTEXEC           (1UL << 18)
#define COMMAND_TRANSFER           (1UL << 17)
#define COMMAND_WRITE              (1UL << 16)
#define COMMAND_TYPE_ACCESS_MEMORY (2UL << 24)
#define COMMAND_AAMSIZE_SHIFT      20U
#define COMMAND_AAMPOSTINCREMENT   (1UL << 19)


#define GPR_T0_ABSTRACT_REGNO 0x1005U
#define GPR_S0_ABSTRACT_REGNO 0x1008U
#define GPR_S1_ABSTRACT_REGNO 0x1009U
#define GPR_A0_ABSTRACT_REGNO 0x100AU
#define GPR_A1_ABSTRACT_REGNO 0x100BU
#define GPR_A2_ABSTRACT_REGNO 0x100CU
#define GPR_A3_ABSTRACT_REGNO 0x100DU

#define PROGBUF_FAST_STREAM_MIN_LENGTH      8U
#define PROGBUF_FAST_STREAM_ENABLE          1U
#define PROGBUF_DATA_WINDOW_WORDS           4U
#define PROGBUF_DATA_WINDOW_LENGTH          (PROGBUF_DATA_WINDOW_WORDS * 4U)
#define PROGBUF_DATA_WINDOW_MIN_PROGBUFSIZE 7U
#define PROGBUF_DATA_WINDOW_ENABLE          1U
#define HARTINFO_DATAADDR_MASK              0x0FFFUL
#define HARTINFO_DATASIZE_MASK              (0xFUL << 12)
#define HARTINFO_DATASIZE_SHIFT             12U
#define HARTINFO_DATAACCESS                 (1UL << 16)
/* Polling, not this pre-delay, proves completion. Real-target benchmarking at
 * 30 MHz found 16 cycles faster than both 1 and the former fixed 80-cycle
 * completion assumption because the first status scan usually retires ready. */
#define PROGBUF_FAST_STREAM_IDLE_CYCLES 16U
#define PROGBUF_FAST_STREAM_POLL_LIMIT  1024U

#define RISCV_INSN_EBREAK   0x00100073UL
#define RISCV_INSN_FENCE_I  0x0000100FUL

#define CSR_MISA    0x0301U
#define CSR_DCSR    0x07B0U
#define CSR_DPC     0x07B1U
#define CSR_TSELECT 0x07A0U
#define CSR_TDATA1  0x07A1U
#define CSR_TDATA2  0x07A2U
#define CSR_TDATA3  0x07A3U
#define CSR_TINFO   0x07A4U

#define DCSR_STEPIE (UINT64_C(1) << 11)
#define DCSR_STEP   (UINT64_C(1) << 2)

#define TRIGGER_TYPE_MCONTROL  2U
#define TRIGGER_TYPE_MCONTROL6 6U
#define TRIGGER_ACTION_DEBUG   1U

typedef struct riscv_debug_context {
    riscv_debug_info_t info;
    uint32_t dmcontrol_base;
    uint32_t hartinfo;
    bool selected_hart_valid;
    uint8_t selected_hart_xlen;
    uint16_t wch_sram_kib;
} riscv_debug_context_t;

PROBER_LAYOUT_ASSERT_SIZE(riscv_debug_context_t, 48U);
PROBER_LAYOUT_ASSERT_ALIGN(riscv_debug_context_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_debug_context_t, dmcontrol_base, 36U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_debug_context_t, hartinfo, 40U);
PROBER_LAYOUT_ASSERT_OFFSET(riscv_debug_context_t, selected_hart_valid, 44U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(riscv_debug_context_t, wch_sram_kib);

extern riscv_debug_context_t g_rd_debug;

/* Exact DMI 0x7f IDs and SRAM sizes from probex-targets/boards.json.
 * Unknown devices keep the caller's access width. */
static inline uint16_t wch_sram_kib(uint32_t chip)
{
    switch (chip) {
    case 0x31500010U: return 64U;  /* CH32X315 */
    case 0x46700010U: return 200U; /* CH32V407VET6 */
    default: return 0U;
    }
}

static inline size_t direct_dmi_sram_remaining(uint64_t address)
{
    const uint32_t base = 0x20000000U;
    const uint32_t end = base + (uint32_t)g_rd_debug.wch_sram_kib * 1024U;
    return address >= base && address < end ? end - (uint32_t)address : 0U;
}

static inline bool direct_dmi_sram_range(uint64_t address, size_t words)
{
    return words != 0U && words <= direct_dmi_sram_remaining(address) / 4U;
}

extern bool g_rd_context_restore_failed;
extern bool g_rd_rtt_metadata_configuration;
extern bool g_rd_rtt_metadata_ready;
extern bool g_rd_rtt_chain_active;
extern bool g_rd_rtt_chain_status_valid;
extern bool g_rd_rtt_chain_needs_cleanup;
extern uint8_t g_rd_wch_data1_program_words;
extern bool g_rd_progbuf_data_window_known;
extern bool g_rd_progbuf_data_window_available;
extern uint32_t g_rd_progbuf_data_window_base;

void rd_set_last_memory_path(bool write, riscv_debug_memory_path_t path);
void rd_invalidate_context(void);
probex_status_t rd_dmi_read(uint32_t address, uint32_t *value);
probex_status_t rd_dmi_write(uint32_t address, uint32_t value);
uint32_t rd_decode_hartsel(uint32_t dmcontrol);
probex_status_t rd_observe_register_hart(riscv_debug_register_batch_t *batch, riscv_hart_status_t *hart);
void rd_fill_hart_status(uint32_t dmstatus, riscv_hart_status_t *hart_status);
probex_status_t rd_wait_abstract_idle(uint32_t *abstractcs);
#if PROBEX_ENABLE_WCH && defined(PROBEX_WCH_PACKED_RVSWD)
static inline bool rd_wch_x315(void)
{
    return debug_transport_get_status().type == DEBUG_TRANSPORT_WCH_RVSWD && wch_rvswd_x315();
}

/* Requires an idle, halted RV32 hart with AUTOEXEC disabled. */
probex_status_t rd_wch_command(unsigned arg_reg, uint32_t arg, uint32_t command, uint32_t *result);
probex_status_t rd_wch_autoexec(uint32_t *cs, uint32_t *mask);
probex_status_t rd_wch_stop_data0(void);
probex_status_t rd_wch_registers(const uint16_t *regs, uint32_t *values, unsigned count,
                                bool write, probex_status_t *errors);
#endif
probex_status_t rd_clear_abstract_error(void);
probex_status_t rd_map_cmderr(uint8_t cmderr);
probex_status_t rd_quiesce_sba(uint32_t access_config, uint32_t *sbcs);
probex_status_t rd_refresh_dm_info(void);
probex_status_t rd_read_hart_status(uint32_t *dmstatus);
probex_status_t rd_read_hart_status_after_refresh(uint32_t *dmstatus);
probex_status_t rd_validate_selected_hart(uint32_t dmstatus, bool require_halted);
#if defined(PROBEX_JTAG_FRAME_DMA) || defined(PROBEX_DM_CAPTURE_PIPELINE)
#define RD_CAPTURE_PIPELINE 1
bool rd_capture_pipeline_available(void);
probex_status_t rd_capture_command(uint32_t command, const uint32_t *address, uint32_t *previous);
probex_status_t rd_capture_registers(const riscv_debug_register_batch_t *batch, const uint16_t *regs,
                                      uint32_t *values, unsigned count);
#endif
probex_status_t rd_validate_register_width(uint8_t width_bytes);
/* prepared requires verified BUSY=0, CMDERR=0 and AUTOEXEC disabled.
 * Each operation still verifies its own completion before returning OK. */
probex_status_t rd_abstract_read_register_prepared(uint16_t regno, uint8_t width_bytes, uint64_t *value,
                                                  bool prepared, bool batch);
probex_status_t rd_abstract_write_register_prepared(uint16_t regno, uint8_t width_bytes, uint64_t value,
                                                   bool postexec, bool prepared);
probex_status_t rd_abstract_read_register_raw(uint16_t regno, uint8_t width_bytes, uint64_t *value);
#ifdef PROBEX_CJTAG_FRAME_SCAN
unsigned rd_cjtag_register_polls(void);
probex_status_t rd_cjtag_access_register(uint32_t command, uint64_t prefix, uint32_t *previous,
                                         unsigned *poll_count, probex_status_t *result);
#endif
probex_status_t rd_abstract_write_register_raw(uint16_t regno, uint8_t width_bytes, uint64_t value, bool postexec);
probex_status_t rd_discover_selected_hart_xlen(uint8_t *xlen_bytes);
probex_status_t rd_probe_autoexec(uint32_t mask, bool *available);
probex_status_t rd_enable_autoexec(uint32_t mask, bool direct);
bool rd_allow_direct_data0_batch(uint64_t address, size_t words);
probex_status_t rd_direct_data0_stream(uint8_t *read_data, const uint8_t *write_data, size_t words, bool batch);
probex_status_t rd_abstract_memory_transfer(uint64_t address, uint8_t access_size, uint8_t *read_data, const uint8_t *write_data, size_t length);
uint64_t rd_region_sample_now(void);
uint8_t rd_sbaccess_encoding(uint8_t access_size);
uint32_t rd_sbaccess_support_bit(uint8_t access_size);
probex_status_t rd_wait_sba_ready(uint32_t *sbcs);
probex_status_t rd_map_sba_error(uint32_t sbcs);
uint32_t rd_sba_config_value(uint8_t access_size, bool read_on_address, bool autoincrement, bool read_on_data);
probex_status_t rd_rtt_chain_check_ready(uint32_t *sbcs);
probex_status_t rd_configure_sba(uint8_t access_size, bool read_on_address, bool autoincrement, bool read_on_data);
probex_status_t rd_disable_sba_streaming(uint8_t access_size);
probex_status_t rd_disable_ready_sba(uint8_t access_size, uint32_t generation);
probex_status_t rd_write_sba_address(uint64_t address);
uint64_t rd_load_le_value(const uint8_t *data, uint8_t width);
void rd_store_le_value(uint8_t *data, uint8_t width, uint64_t value);
probex_status_t rd_validate_memory_range(uint64_t address, uint8_t access_size, size_t length, size_t maximum_length);
probex_status_t rd_validate_memory_request_limit(uint64_t address, uint8_t access_size, const void *data, size_t length, size_t maximum_length);
probex_status_t rd_validate_memory_request(uint64_t address, uint8_t access_size, const void *data, size_t length);
probex_status_t rd_validate_sba_memory_request(uint64_t address, uint8_t access_size, const void *data, size_t length);
bool rd_memory_range_fits_sba(uint64_t address, size_t length);
probex_status_t rd_sba_write_data(uint8_t access_size, uint64_t value);
probex_status_t rd_sba_read_memory(uint64_t address, uint8_t access_size, uint8_t *data, size_t length, bool repeatable_ram);
probex_status_t rd_sba_write_memory(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length);
probex_status_t rd_note_pipeline_status(probex_status_t status);
probex_status_t rd_pipeline_write(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, uint32_t data, riscv_dtm_dmi_result_t *completed);
probex_status_t rd_pipeline_read(riscv_dtm_dmi_pipeline_t *pipeline, uint32_t address, riscv_dtm_dmi_result_t *completed);
probex_status_t rd_pipeline_begin(riscv_dtm_dmi_pipeline_t *pipeline);
probex_status_t rd_pipeline_finish(riscv_dtm_dmi_pipeline_t *pipeline, riscv_dtm_dmi_result_t *completed);
probex_status_t rd_sba_write_memory_autoincrement_stream32(uint64_t address, const uint8_t *data, size_t length, size_t *committed_out, bool continuing, bool finish);
probex_status_t rd_sba_write_memory_autoincrement_pipeline(uint64_t address, uint8_t access_size, const uint8_t *data, size_t length, size_t *committed_out);
probex_status_t rd_rtt_read_and_check(uint32_t address, uint32_t *value, uint32_t *sbcs, uint32_t close_config);
probex_status_t rd_check_halted_hart_owner(uint32_t generation, uint32_t hart, uint8_t dm_version, uint32_t *dmstatus);
probex_status_t rd_try_wch_pair_memory(uint64_t address, uint8_t access_size, uint8_t *read_data, const uint8_t *write_data, size_t length, bool progbuf, bool *handled);
typedef enum {
    WCH_SDI_MEMORY_ORDINARY,
    WCH_SDI_MEMORY_ABSTRACT,
    WCH_SDI_MEMORY_PROGBUF,
} wch_sdi_memory_method_t;

probex_status_t rd_try_wch_sdi_aligned_memory(uint64_t address, uint8_t access_size, uint8_t *read_data, const uint8_t *write_data, size_t length, wch_sdi_memory_method_t method, bool *handled);

#endif
