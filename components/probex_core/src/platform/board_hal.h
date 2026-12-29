/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file board_hal.h @brief Board capabilities and hardware contracts. */
/**
 * @defgroup probex_board Board hardware interface
 * @brief Board capabilities and ownership of the target-facing hardware.
 */
/** @addtogroup probex_board
 * @{ */
#ifndef PROBEX_BOARD_HAL_H
#define PROBEX_BOARD_HAL_H

#include <stdbool.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

#include "jtag_dmi_backend.h"
#include "probex_layout.h"
#include "probex_protocol.h"
#include "probex_sched.h"

#if defined(PROBEX_JTAG_FRAME_DMA) && defined(PROBEX_JTAG_FIXED_WORD_CAPTURE)
#define PROBEX_JTAG_FIXED_STREAM 1
/** Drain and validate the last two words of an autonomous read-on-data stream.
 * @param[out] words Penultimate and last word, in order.
 * @return ProbeX status after checking and disarming the system bus.
 */
typedef probex_status_t (*probex_word_drain_t)(uint32_t words[2]);
#endif

#define PROBEX_ARM_JTAG_MAX_HZ 30000000U
#define PROBEX_SWD_MIN_HZ      100000U
#define PROBEX_SWD_BURST_MAX_HZ 30000000U
#ifndef PROBER_PACED_RAMFUNC
#define PROBER_PACED_RAMFUNC
#endif

/** Logical LED states produced by the common status service. */
typedef enum {
    PROBEX_STATUS_LED_OFF = 0,
    PROBEX_STATUS_LED_WAIT_TARGET,
    PROBEX_STATUS_LED_READY,
    PROBEX_STATUS_LED_ERROR,
} probex_status_led_state_t;

/** Snapshot of target reference voltage and probe I/O state. */
typedef struct {
    uint16_t vref_mv;   /**< Measured target reference in millivolts. */
    uint16_t io_mv;     /**< Probe I/O supply in millivolts. */
    bool valid;         /**< The board considers the voltage observation valid. */
    bool matched;       /**< The voltages satisfy the board's interlock. */
    bool port_enabled;  /**< The target-facing interface is enabled. */
} probex_board_voltage_status_t;

/** Collect a sample set in the board's sampling context.
 * @param[out] data Payload after the record's 64-bit timestamp.
 * @param[in] deadline Last allowed CPU cycle, in the low 32 bits of the cycle counter.
 * @param[in] verify Check the transport state at the current frame boundary.
 * @return ProbeX status. An error stops the stream. */
typedef probex_status_t (*probex_paced_sample_set_t)(uint8_t *data, uint32_t deadline, bool verify);
/** Drain pending sample data after the timer stops. */
typedef probex_status_t (*probex_paced_sample_finish_t)(void);

/**
 * Timed capture operations for a board. Start, poll, and take run in foreground.
 * The board is responsible for scheduling sample execution and safely publishing
 * completed records to the caller, including when the producer runs on a separate core.
 * The stream and callbacks must remain valid until capture has stopped.
 * Each record begins with a little-endian 64-bit probe CPU cycle timestamp.
 */
typedef struct {
    uint16_t slot_bytes; /**< Record storage per hardware-paced slot, in bytes. */
    bool (*timer_preempt)(void); /**< Whether this backend owns the wire in the timer ISR. */
    bool (*cdc_out_hold)(void); /**< Whether the sampler needs priority over accepting another CDC packet. */
    /** Sample one fixed 32-bit SBA address.
     * @param[in] stream DMI binding. Keep it alive until sampling and foreground tail handling finish.
     * @param[in] idle Additional Run-Test/Idle clocks per DMI frame.
     * @param[in] address Target byte address aligned to four bytes.
     * @param[in] period_us Time between samples in microseconds.
     * @param[in] total Total number of samples to attempt, or zero for continuous capture.
     * @param[in] frame Number of records per returned frame.
     * @return ProbeX status. On failure the caller still owns the supplied DMI binding.
     */
    probex_status_t (*start_word)(const struct debug_transport_dmi_stream *stream, uint32_t idle,
                             uint32_t address, uint32_t period_us, uint32_t total, uint16_t frame);
#ifdef PROBEX_JTAG_FIXED_STREAM
    /** Start a finite fixed-address read with the address already set and read-on-data enabled.
     * @param[in] stream DMI binding retained until the last reply or cancellation.
     * @param[in] total Number of timed reads, at least two.
     * @param[in] frame Maximum number of samples in a reply.
     * @param[in] clocks Exact TCK periods per sample, including idle.
     * @param[in] drain Foreground callback to collect the final two words after the wire stops.
     * @return ProbeX status.
     */
    probex_status_t (*start_fixed)(const struct debug_transport_dmi_stream *stream, uint32_t total,
                                   uint16_t frame, unsigned clocks, probex_word_drain_t drain);
#endif
    /** Capture a sample set on every timer tick.
     * @param[in] stream DMI binding retained until the stream and any pipeline drain finish.
     * @param[in] capture Callback invoked once per sample set by the sampling context.
     * @param[in] finish Optional foreground callback for draining the pipeline. May be NULL.
     * @param[in] record_size Bytes per record, including the eight-byte cycle timestamp.
     * @param[in] period_us Time between sample sets in microseconds.
     * @param[in] total Total number of sample sets to attempt, or zero for continuous capture.
     * @param[in,out] frame Requested records per frame on entry, actual limit on success.
     * @return ProbeX status for stream setup.
     */
    probex_status_t (*start_set)(const struct debug_transport_dmi_stream *stream,
                                 probex_paced_sample_set_t capture, probex_paced_sample_finish_t finish, uint32_t record_size,
                                 uint32_t period_us, uint32_t total, uint16_t *frame);
    /** Foreground timing hooks. A board with its own sampling context may omit them. */
    probex_rt_source_t rt_source;
    /** Whether foreground can take a frame or process the terminal result. */
    bool (*ready)(void);
    /** Copy ready records to caller storage.
     * @param[out] records Buffer for the negotiated frame length multiplied by bytes per record.
     * @param[out] count Number of valid records written to the buffer.
     * @param[out] late Whether the returned records include a late sample. Only written when records are returned.
     * @return ProbeX status. Inspect the returned count before consuming records.
     */
    probex_status_t (*take)(uint8_t *records, uint16_t *count, bool *late);
    /** Stop the timer and release the capture state. */
    void (*stop)(void);
} probex_paced_stream_t;

/** Immutable board capabilities. Clock limits are in Hz and voltage limits in mV. */
typedef struct probex_board_info {
    uint32_t cpu_clock_hz;
    uint32_t jtag_max_clock_hz;
    uint32_t arm_jtag_max_clock_hz;
    uint32_t arm_jtag_split_io_min_hz; /**< Separate TAR and DRW payloads at or above this rate. Zero disables. */
    uint32_t swd_max_clock_hz;
    uint32_t cjtag_max_clock_hz;
    uint32_t swd_clock_bitmap_word0;
    uint32_t swd_clock_bitmap_word1;
    uint32_t swd_clock_bitmap_word2;
    uint32_t swd_clock_bitmap_word3;
    uint32_t arm_jtag_clock_bitmap_word0;
    uint32_t arm_jtag_clock_bitmap_word1;
    uint32_t arm_jtag_clock_bitmap_word2;
    uint32_t arm_jtag_clock_bitmap_word3;
    uint8_t vtref_default_preset;
    uint16_t vtref_preset_mask;
    uint16_t vtref_min_mv;
    uint16_t vtref_max_mv;
    bool evk_jtag_acceleration;
    bool dmi_41_variable_idle; /**< Fixed 41-bit JTAG scanner supports DTMCS.idle. */
    bool cjtag_dmi_41_variable_idle; /**< OScan1 scanner also accepts variable idle clocks. */
    bool status_led_supported;
    bool vtref_measurement_supported;
    bool vtref_loss_detection_supported;
    bool vtref_status_supported;
    bool vtref_config_supported;
    bool target_reset_supported;
    bool target_reset_owns_all_debug_pins;
    bool jtag_trst_supported;
    bool cjtag_supported;
    bool wch_transports_supported;
    bool swd_burst_irq_safe;
    bool arm_mem_burst_all_rates; /**< Interruptible SWD and JTAG-DP bursts, including short windows. */
    bool arm_core_banked_reads; /**< Use MEM-AP BD0..2 for halted core register batches. */
    bool paced_jtag_word_batch;
    bool paced_word_stream_short;
    const probex_paced_stream_t *paced_stream; /**< NULL when timed streaming is unavailable. */
    void (*finish_swd_memory)(void); /**< Optional release after a successful drained MEM-AP batch. */
    uint32_t (*hardware_version)(void); /**< Optional 0x00MMmmpp version, zero if unknown. */
    uint8_t (*get_status_led_brightness)(void); /**< Optional brightness in percent. */
    void (*set_status_led_brightness)(uint8_t percent); /**< Optional brightness, 0–100 percent. */
    probex_status_led_state_t (*get_status_led_state)(void); /**< Optional state, including errors. */
} probex_board_info_t;

/** Return the active profile's descriptor, valid for the lifetime of the firmware.
 * @return Pointer to the immutable board descriptor.
 */
//! [board-profile-query]
const probex_board_info_t *probex_board_info(void);
//! [board-profile-query]
/** Diagnostic log hook for boot bring-up.
 * @param[in] text Diagnostic text ignored by builds without a logging backend.
 */
void probex_board_debug_log(const char *text);
/** Initialize board clocks and pins before portable services start. */
void probex_board_init(void);
/** Notify the board once after application services have initialized. */
void probex_board_mark_boot_success(void);
/** Poll board state from foreground. @return true when target VTref loss disabled debug.
 * @param[in] cdc_open Whether the host has opened the CDC serial session.
 */
bool probex_board_poll(bool cdc_open);

/** Check whether @p destination is available without resetting the probe.
 * @param[in] destination Requested ROM ISP or UF2 loader.
 * @return PROBER_STATUS_OK if entry is available, PROBER_STATUS_UNAVAILABLE if unsupported or absent, or PROBER_STATUS_INVALID_ARGUMENT for an unknown destination.
 */
probex_status_t probex_board_bootloader_status(probex_bootloader_t destination);
/** Hand off to @p destination from foreground after the host reply has been sent.
 * A reset-based handoff does not return on success.
 * @param[in] destination ROM ISP or UF2 destination already accepted by the status check.
 * @return ProbeX error status if the handoff cannot start.
 */
probex_status_t probex_board_enter_bootloader(probex_bootloader_t destination);

/** Whether the board permits target UART transmission in the current CDC state.
 * @param[in] cdc_open Whether the host has opened the CDC serial session.
 * @return true when board conditions allow CDC traffic to the target UART.
 */
bool probex_board_cdc_tx_ready(bool cdc_open);

/* Electrical status/configuration and target nRESET control. */
/** Copy a voltage snapshot to @p out. @return false if unavailable.
 * @param[out] out Writable voltage snapshot. Read it only when the function returns true.
 */
bool probex_board_get_voltage_status(probex_board_voltage_status_t *out);
/** Return the selected voltage preset, including automatic detection when selected.
 * @return Board voltage-preset ID.
 */
probex_voltage_preset_t probex_board_get_voltage_preset(void);
/** Apply a target I/O voltage preset.
 * @param[in] preset Requested board voltage-preset ID.
 * @param[out] reconnect Required output. Set when the preset change invalidates the existing debug connection. Read it only on success.
 * @return ProbeX status for the preset change.
 */
probex_status_t probex_board_set_voltage_preset(probex_voltage_preset_t preset, bool *reconnect);
/** Whether the current electrical state permits driving the debug interface.
 * @return true when the board interlock permits target-facing debug signals.
 */
bool probex_board_voltage_matched_for_debug(void);
/** Apply a target-reset operation. @p asserted reports the resulting nRESET state.
 * @param[in] operation Reset command. Zero queries, one asserts, and two releases nRESET.
 * @param[out] asserted Whether nRESET is asserted after a successful operation.
 * @return true when the board completed the operation. A board can reject assertion when its electrical interlock fails.
 */
bool probex_board_target_reset(uint8_t operation, bool *asserted);
/** Release nRESET during transport or session teardown. */
void probex_board_target_reset_release(void);

/* Status LED HAL (polled from main loop when supported). */
void probex_status_led_init(void);
void probex_status_led_poll(void);
bool probex_board_status_led_init(void);
void probex_board_status_led_poll(probex_status_led_state_t state);

/* Debug pin ownership & safety interlocks. */
bool probex_board_debug_gpio_available(void);
/* Drive selected SWJ pins and sample the acquired Arm connector. nRESET
 * has its own HAL and is not part of this board-specific pin mask. */
bool probex_board_swj_pins(bool jtag, uint8_t output, uint8_t select, uint8_t *sample);
/** Acquire permission to drive the shared debug pins at @p clock_hz.
 * @param[in] clock_hz Requested wire frequency in Hz.
 * @return true when the board granted permission to drive the pins.
 */
bool probex_board_debug_pins_acquire(uint32_t clock_hz);
#ifdef PROBEX_CDC_SHARED_TDI_TDO
/** Update shared pin routing on a CDC control-line transition. */
void probex_board_cdc_set_dtr(bool enabled);
/** Acquire a narrow debug link that permits UART use while DTR is high. */
bool probex_board_two_wire_pins_acquire(bool drive_data);
#endif
/** Park the wire while retaining board state for the current transport. */
void probex_board_debug_pins_park(void);
/** Clear the board's parked state before driving the wire again. */
void probex_board_debug_pins_clear_park(void);
/** Immediately make target-facing outputs safe after an interlock failure. */
void probex_board_debug_pins_emergency_disable(void);
/** Release the board's debug-pin lease. */
void probex_board_debug_pins_release(void);
void probex_wire_emergency_disable(void);

/** Whether the board supports the exact JTAG clock @p hz.
 * @param[in] hz Exact JTAG clock in Hz.
 * @return true if accepted by the board's JTAG backend.
 */
bool probex_board_jtag_clock_supported(uint32_t hz);
/** Write the four-word protocol bitmap of supported JTAG clocks.
 * @param[out] words Four writable words in protocol bitmap order.
 */
void probex_board_jtag_get_supported_frequency_bitmap(uint32_t words[4]);
/** Whether Arm JTAG is available at the requested rate in Hz.
 * @param[in] hz Exact Arm JTAG clock in Hz.
 * @return true if the board's Arm JTAG backend accepts this rate.
 */
bool probex_board_arm_jtag_rate_supported(uint32_t hz);
/** Convert a JTAG rate to a half-period in CPU cycles, rounded up.
 * @param[in] clock_hz Requested TCK in Hz. Zero selects the default 100 kHz on HPM.
 * @return CPU cycles per TCK half-period, rounded up.
 */
uint32_t probex_board_jtag_half_period_cycles(uint32_t clock_hz);
/** Drive one JTAG clock and optionally return its TDO sample in @p tdo.
 * @param[in] tms TMS level for the clock.
 * @param[in] tdi TDI level for the clock.
 * @param[in] half_period_cycles Software-timed TCK half-period in probe CPU cycles.
 * @param[in] clock_hz Configured TCK rate in Hz for board-specific dispatch.
 * @param[out] tdo Sampled TDO level, or NULL to discard it.
 * @return true if the clock completed on the active wire.
 */
bool probex_board_jtag_clock_sample(bool tms, bool tdi, uint32_t half_period_cycles, uint32_t clock_hz, bool *tdo);
/** Issue @p count uncaptured clocks with TMS and TDI held constant.
 * @param[in] tms Constant TMS level.
 * @param[in] tdi Constant TDI level.
 * @param[in] count Number of TCK pulses.
 * @param[in] half_period_cycles Software-timed TCK half-period in probe CPU cycles.
 * @param[in] clock_hz Configured TCK rate in Hz for board-specific dispatch.
 * @return true if the requested clock sequence completed.
 */
bool probex_board_jtag_repeat(bool tms, bool tdi, size_t count, uint32_t half_period_cycles, uint32_t clock_hz);
/** Execute @p bit_count clock symbols, each packed as two bits with TDI in the low bit.
 * @param[in] cycles Packed two-bit clock symbols. Provide at least ceil(bit_count / 4) bytes.
 * @param[out] tdo Packed TDO buffer with at least ceil(bit_count / 8) bytes, or NULL to skip capture.
 * @param[in] bit_count Number of TCK pulses to issue.
 * @param[in] half_period_cycles Software-timed TCK half-period in probe CPU cycles.
 * @param[in] clock_hz Configured TCK rate in Hz for board-specific dispatch.
 * @return true if the complete sequence was accepted and shifted.
 */
bool probex_board_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t bit_count, uint32_t half_period_cycles, uint32_t clock_hz);
/** Execute a fixed 41-bit DR scan with additional Run-Test/Idle clocks.
 * @param[in] tdi Six bytes containing the 41 request bits, least significant bit first.
 * @param[out] tdo Six writable bytes for the 41 returned bits.
 * @param[in] additional_idle_cycles Extra TCK pulses in Run-Test/Idle after the scan.
 * @param[in] half_period_cycles Software-timed TCK half-period in probe CPU cycles.
 * @param[in] clock_hz Configured TCK rate in Hz for board-specific dispatch.
 * @return true if the backend completed the fixed-width scan.
 */
bool probex_board_jtag_scan_dr_41_idle(const uint8_t tdi[6], uint8_t tdo[6], uint32_t additional_idle_cycles, uint32_t half_period_cycles, uint32_t clock_hz);
/** Fill the DMI backend for @p clock_hz. Optional acceleration callbacks may be NULL.
 * @param[in] clock_hz Exact configured TCK rate in Hz.
 * @param[out] backend Writable callback table. Use only after success and check optional entries.
 * @return true when the board supplied a DMI backend for this rate.
 */
bool probex_board_jtag_bind_dmi_stream_backend(uint32_t clock_hz, jtag_dmi_stream_backend_t *backend);
#ifdef PROBEX_JTAG_SBA_WRITE_CONTINUATION
#ifdef PROBEX_CJTAG_FRAME_SCAN
/** Transfer complete DATA0 through DATA3 groups and poll ABSTRACTCS before the next trigger.
 * @param[in] write Source payload for writes, NULL for reads.
 * @param[out] read Destination payload for reads, NULL for writes.
 * @param[in] count Number of words, divisible by four.
 * @param[in] idle Idle clocks per scan.
 * @param[in] limit Maximum poll requests per group.
 * @param[out] done Words completed without DMI or abstract command errors.
 * @param[out] ack DMI status.
 * @param[out] abstractcs Most recent ABSTRACTCS value.
 * @param[out] polls Number of polls performed.
 * @return Whether the transfer retired without a wire fault.
 */
bool probex_board_cjtag_data4(const uint8_t *write, uint8_t *read, unsigned count, unsigned idle, unsigned limit,
                              unsigned *done, uint8_t *ack, uint32_t *abstractcs, unsigned *polls);
#endif
#ifdef PROBEX_CJTAG_FRAME_SCAN
/** Execute a bounded 2 to 18 frame exchange on the bound cJTAG transport.
 * @param[in] tx Packed 41-bit DMI request values, first frame first.
 * @param[out] rx Packed responses in the same order.
 * @param[in] count Number of requests and responses.
 * @param[in] idle Additional idle clocks before each response scan.
 * @return Whether all frames finished on the configured transport.
 */
bool probex_board_cjtag_sba_control(const uint64_t *tx, uint64_t *rx, unsigned count, unsigned idle);
#endif
/** Execute a two- or three-frame control exchange on four-wire JTAG.
 * @param[in] tx Packed 41-bit DMI requests.
 * @param[out] rx Packed DMI responses.
 * @param[in] count Frame count, including the final drain.
 * @param[in] idle Additional idle clocks for each frame.
 * @return Whether all frames completed on the bound transport.
 */
bool probex_board_jtag_sba_control(const uint64_t *tx, uint64_t *rx, unsigned count, unsigned idle);
#if defined(PROBEX_JTAG_FRAME_DMA)
/** Transfer DATA words while checking ABSTRACTCS after each autoexec trigger.
 * @param[in] write Source words, or NULL for read.
 * @param[out] read Destination words, or NULL for write.
 * @param[in] count Number of words.
 * @param[in] group_words One for DATA0 autoexec, four for DATA3 autoexec.
 * @param[in] idle DMI idle clocks.
 * @param[in] limit Poll budget per word.
 * @param[out] completed Number of successfully checked words.
 * @param[out] dmi_status Last DMI status.
 * @param[out] abstractcs Last ABSTRACTCS response.
 * @param[out] polls Number of ABSTRACTCS reads.
 * @return Whether the mailbox batch retired.
 */
bool probex_board_jtag_progbuf_batch(const uint8_t *write, uint8_t *read, unsigned count, unsigned group_words,
                                   unsigned idle, unsigned limit,
                                   unsigned *completed, uint8_t *dmi_status, uint32_t *abstractcs, unsigned *polls);
#endif
#endif

/* Fast wire scan primitives implemented by the active board profile. */
struct debug_transport_dmi_stream;
struct debug_dmi_sample_region;
bool probex_wire_jtag_prepare(uint32_t hz);
bool probex_wire_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t count, uint32_t hz);
bool probex_wire_jtag_dmi_full(const uint8_t tdi[6], uint8_t tdo[6], uint32_t idle);
uint64_t probex_wire_jtag_dmi_data(uint32_t low, uint32_t high, uint32_t idle);
uint32_t probex_wire_jtag_dmi_status(uint32_t low, uint32_t high, uint32_t idle);
uint32_t probex_wire_jtag_dmi_status_word(const uint8_t *data, uint32_t high, uint32_t idle);
uint32_t probex_wire_jtag_rtt_read(const struct debug_transport_dmi_stream *stream, uint8_t *data, size_t count);
#ifdef PROBEX_JTAG_FIXED_WORD_CAPTURE
#ifdef PROBEX_PLUS_SCAN
/** Non-cacheable scratch for 2048 words, exclusive to the current JTAG transfer. */
uint32_t *probex_board_capture_buffer(void);
#endif
enum { PROBEX_JTAG_FIXED_WORD_PERIOD_US = 2U, PROBEX_JTAG_FIXED_WORD_MAX_SAMPLES = 680U };
/** Issue fixed-address SBDATA0 reads using a bound JTAG link.
 * @param[in] stream Current DMI binding. SBA is configured for read-on-data without autoincrement.
 * @param[out] data Four writable bytes per scan. The first two words precede the capture.
 * @param[in] count Number of SBDATA0 requests.
 * @param[in] idle Additional Run-Test/Idle clocks. For frame DMA the caller supplies the full idle budget.
 * @param[out] first_cycle Estimated CPU cycle of the first Update-DR, derived from the wire counter.
 * @return True when all TCKs, DMA moves and captured DMI statuses have been checked.
 */
bool probex_wire_jtag_capture_fixed_words(const struct debug_transport_dmi_stream *stream, uint8_t *data,
                                        uint16_t count, unsigned idle, uint64_t *first_cycle);
#ifdef PROBEX_JTAG_FRAME_DMA
/** Plan an exact fixed-address capture on the current JTAG clock.
 * @param[in] hz Bound TCK frequency in Hz.
 * @param[in] idle Minimum additional idle, including DTM backoff.
 * @param[in] period_us Requested interval in microseconds, zero for maximum speed.
 * @return TCK periods per sample or zero if the scanner cannot represent this interval.
 */
unsigned probex_board_jtag_capture_clocks(unsigned hz, unsigned idle, unsigned period_us);
/** The optional PLB stream has a 3000 us descriptor limit and an 8192 TCK
 * counter. Only long intervals may use the region sampler in its place. */
static inline bool probex_board_jtag_capture_period_too_long(uint32_t hz, uint32_t period_us)
{
    return period_us > 3000U || (uint64_t)hz * period_us > 8192ULL * 1000000U;
}
/** Capture repeated sets of 32-bit words using read-on-data without read-on-address.
 * @param[in] stream Bound JTAG stream.
 * @param[in] addresses Word addresses in sample order.
 * @param[in] words Number of 32-bit words per set, from 2 through 16.
 * @param[in] increment Use one address and hardware autoincrement per set.
 * @param[out] samples Storage for count times words values, with two leading pipeline slots.
 * @param[in] count Number of sets.
 * @param[in] clocks TCK periods per DR including idle.
 * @param[out] first_cycle Estimated cycle of the first SBDATA0 Update-DR.
 * @return Zero on success, a DMI response on failure, or 4 for a wire failure.
 */
unsigned probex_wire_jtag_capture_region_words(const struct debug_transport_dmi_stream *stream,
                                               const uint32_t *addresses, unsigned words, bool increment,
                                               uint32_t *samples, unsigned count, unsigned clocks,
                                               uint64_t *first_cycle);
#endif
#endif
uint32_t probex_wire_jtag_periodic_batch(const struct debug_transport_dmi_stream *stream,
    const struct debug_dmi_sample_region *regions, uint8_t region_count, uint16_t words, uint8_t width,
    uint8_t *records, uint32_t stride, uint16_t count, uint32_t idle, uint32_t period_cycles, bool *late);
uint64_t probex_wire_jtag_sba_burst(const uint8_t *write_data, uint8_t *read_data, size_t count, uint32_t high, uint32_t idle,
                                  const struct debug_transport_dmi_stream *stream,
                                  const _Atomic uint32_t *abort_generation, uint32_t epoch);

/** Prepare board-specific SWD timing for @p hz.
 * @param[in] hz Desired SWCLK in Hz.
 * @return true when the timing configuration was accepted.
 */
bool probex_board_swd_prepare_clock(uint32_t hz);
/** Whether the SWD backend accepts the requested rate in Hz.
 * @param[in] hz Exact requested SWCLK in Hz.
 * @return true if this clock is supported.
 */
bool probex_swd_rate_supported(uint32_t hz);
/** Acquire the SWD pins for an active link. Pair success with probex_swd_stop().
 * @param[in] hz SWCLK in Hz for the session.
 * @return true if the SWD wire was acquired.
 */
bool probex_swd_start(uint32_t hz);
/** Acquire SWCLK low with SWDIO released for a raw sequence.
 * @param[in] hz SWCLK in Hz for the raw sequence.
 * @return true if the wire was acquired in its initial raw-sequence state.
 */
bool probex_swd_start_sequence(uint32_t hz);
/** Enable accelerated reads for this SWD batch until the wire is parked. */
void probex_swd_batch_enable(void);
/** Acquire SWD pads for static SWJ_PINS control without routing a clock peripheral. */
bool probex_board_swd_pins_acquire(void);
/** Release the currently acquired SWD wire. */
void probex_swd_stop(void);
/** Shift 1..64 bits LSB-first in an already-open SWD link. The link remains at
 * the final data direction, and rx receives samples only on input phases.
 * @param[in] bits Number of clocks, from 1 to 64.
 * @param[in] drive true drives SWDIO, false releases it and samples input.
 * @param[in] tx Bits to send LSB-first for a driven phase.
 * @param[out] rx Packed input samples when capturing. May be NULL to discard capture.
 * @return true if the requested sequence completed.
 */
bool probex_swd_sequence(unsigned bits, bool drive, uint64_t tx, uint64_t *rx);
#ifdef PROBEX_SWD_WINDOW_30
bool probex_swd_window_word(uint8_t request, uint32_t *data);
#endif
#ifdef PROBEX_ARM_FAST_IR
bool probex_arm_jtag_fast_ir_available(void);
bool probex_arm_jtag_fast_ir(unsigned bits);
#endif

/** Exchange one SWD request on the open link and return its wire ACK separately.
 * @param[in] request SWD APnDP, RnW and A[3:2] request bits in the low nibble.
 * @param[in,out] data Payload to write, or destination for the received 32-bit word.
 * @param[out] ack Wire acknowledgement. Interpret it separately from the function result.
 * @return true when the exchange path completed and returned a wire result.
 */
bool probex_swd_exchange(uint8_t request, uint32_t *data, uint8_t *ack);
/** Open, optionally select SWD, exchange one request, and release the link.
 * @param[in] hz SWCLK in Hz.
 * @param[in] select_swd Whether to issue the wire selection sequence before the request.
 * @param[in] request SWD APnDP, RnW and A[3:2] request bits in the low nibble.
 * @param[in,out] data Payload to write, or destination for the received 32-bit word.
 * @param[out] ack Wire acknowledgement, initialized to no ACK before opening the link.
 * @return true when the exchange path completed and returned a wire result.
 */
bool probex_swd_transfer(uint32_t hz, bool select_swd, uint8_t request, uint32_t *data, uint8_t *ack);
/** Transfer @p words 32-bit words on an already configured MEM-AP.
 * @param[in] words Number of consecutive 32-bit transfers.
 * @param[in] write_data Little-endian write data or NULL. Four-byte aligned unless arm_mem_burst_all_rates is set.
 * @param[out] read_data Buffer of at least four bytes per word for a read. Unused for a write.
 * @return true when the burst completes. A failed write can leave a partial transfer.
 */
bool probex_swd_mem_ap_burst(unsigned words, const uint8_t *write_data, uint8_t *read_data);
/** Optional fixed-address SWD acceleration. A declined handoff issues no DRW.
 * Each post returns the previous word. End before RDBUFF or any other access. */
bool probex_swd_sample_acquire(void);
bool probex_swd_sample_post(uint8_t *previous);
void probex_swd_sample_release(void);
/** Optional board fast path for an Arm RTT read window or an all-rate MEM-AP window.
 * The board implementation owns AP_TAR setup and the final RDBUFF drain.
 * @param[in] address Four-byte-aligned target address of the first word.
 * @param[in] words Number of consecutive 32-bit words to read.
 * @param[out] read_data Buffer of at least four bytes per word.
 * @return true when the complete window was read successfully.
 */
bool probex_swd_rtt_read_burst(uint32_t address, unsigned words, uint8_t *read_data) __attribute__((weak));
/** Submit TAR and a contiguous DRW write in one ordered SWD batch.
 * The caller drains the last posted write and checks CTRL/STAT.
 * @param[in] address Word-aligned start address.
 * @param[in] words Number of words, 2 to 256 within one TAR window.
 * @param[in] data Source bytes, possibly unaligned.
 * @return True on success. A failed batch must not be replayed.
 */
bool probex_swd_write_window(uint32_t address, unsigned words, const uint8_t *data) __attribute__((weak));
/** Whether the active SWD backend supports ordered MEM-AP sequences.
 * @return true if the current clock and transport support the sequence hook.
 */
bool probex_swd_mem_sequence_ready(void) __attribute__((weak));
/** Execute a checked MEM-AP sequence without replaying accepted writes.
 * Pairs are CSW read plus RDBUFF, RDBUFF plus CTRL/STAT, or TAR write
 * plus DRW write. AP reads through CTRL/STAT insert RDBUFF between them.
 * @param[in] first First SWD request nibble.
 * @param[in] last Last SWD request nibble.
 * @param[in,out] a First write word or penultimate read result.
 * @param[in,out] b Second write word or final read result.
 * @return true if every request completed successfully.
 */
bool probex_swd_mem_sequence(uint8_t first, uint8_t last, uint32_t *a, uint32_t *b) __attribute__((weak));
/** Ordered SWD programs with a write prefix and a posted read tail. */
typedef enum {
    PROBEX_SWD_SELECT_CSW, /**< SELECT, CSW read, RDBUFF. */
    PROBEX_SWD_MEMORY,     /**< TAR, one or more DRWs, RDBUFF, CTRL/STAT. */
    PROBEX_SWD_REG_POLL,   /**< BD1 write, BD0 read, RDBUFF, CTRL/STAT. */
} probex_swd_transaction_t;

enum { PROBEX_SWD_TRANSACTION_WORDS = 16U };

/** Results are staged until the caller checks the returned status. */
typedef struct {
    const uint32_t *data; /**< Read words, valid until the next SWD operation. NULL on writes. */
    uint32_t status;      /**< CTRL/STAT, or zero for SELECT_CSW. */
} probex_swd_result_t;

/** Execute one transaction on a sequence-capable link.
 * @param[in] op Program to run on the selected AP bank.
 * @param[in] prefix SELECT, TAR or BD1 value.
 * @param[in] words One for register operations, 1..16 within one TAR window for memory.
 * @param[in] src Write bytes for a memory write, otherwise NULL.
 * @param[out] result Staged data and status. Only valid on success.
 * @return true on wire success. Never replay a failed transaction.
 */
bool probex_swd_transaction(probex_swd_transaction_t op, uint32_t prefix, unsigned words,
                            const uint8_t *src, probex_swd_result_t *result) __attribute__((weak));
/** Whether the Arm JTAG wire backend currently owns the debug pins.
 * @return true if the current wire owner is Arm JTAG.
 */
bool probex_wire_arm_jtag_active(void);
/** Acquire the wire for Arm JTAG at @p hz.
 * @param[in] hz Requested Arm JTAG TCK in Hz.
 * @return true when the wire was acquired.
 */
bool probex_wire_arm_jtag_start(uint32_t hz);
/** Release the Arm JTAG wire backend. */
void probex_wire_arm_jtag_stop(void);
unsigned probex_wire_arm_jtag_mem_batch(bool bypass, unsigned words, const uint8_t *write, uint8_t *read,
                                  unsigned extra_idle, uint8_t *ack);
bool probex_wire_arm_jtag_execute(const uint8_t *cycles, uint8_t *tdo, size_t count);
bool probex_arm_jtag_scan(uint64_t request, bool bypass, bool capture_data, uint64_t *response);

#endif /* PROBEX_BOARD_HAL_H */
/** @} */
