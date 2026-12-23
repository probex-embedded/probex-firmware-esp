/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef CDC_UART_BRIDGE_H
#define CDC_UART_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "probex_layout.h"
#include "usbd_core.h"
#include "usbd_cdc_acm.h"

typedef struct cdc_uart_bridge_stats {
    uint32_t usb_to_uart_bytes;
    uint32_t uart_to_usb_bytes;
    uint32_t uart_rx_dropped_bytes;
    uint32_t usb_out_backpressure_events;
    uint32_t uart_rx_overrun_errors;
    uint32_t uart_rx_framing_errors;
    uint32_t uart_rx_parity_errors;
    uint32_t uart_rx_break_events;
    uint32_t dma_rx_errors;
    uint32_t dma_tx_errors;
    uint32_t line_coding_errors;
} cdc_uart_bridge_stats_t;

PROBER_LAYOUT_ASSERT_SIZE(cdc_uart_bridge_stats_t, 44U);
PROBER_LAYOUT_ASSERT_ALIGN(cdc_uart_bridge_stats_t, 4U);
PROBER_LAYOUT_ASSERT_OFFSET(cdc_uart_bridge_stats_t, usb_to_uart_bytes, 0U);
PROBER_LAYOUT_ASSERT_NO_TAIL_PADDING(cdc_uart_bridge_stats_t, line_coding_errors);

void cdc_uart_bridge_init(void);
/** Process pending UART DMA and USB CDC work in the foreground.
 * @param[in] sample_poll Optional callback to service a due sample between
 * independent bridge operations without waiting for the next sample.
 */
void cdc_uart_bridge_poll(void (*sample_poll)(bool wait));

/*
 * Called from the USB OUT callback. The packet is accepted atomically or not
 * at all. A false return applies USB endpoint backpressure; the USB runtime
 * retains that packet and retries it from the cooperative main loop.
 */
bool cdc_uart_bridge_usb_out(const uint8_t *data, size_t length);

#ifdef PROBEX_CDC_TX_ZERO_COPY
/** Borrow the next UART TX slot for the only outstanding USB OUT transfer.
 * Publish the buffer with cdc_uart_bridge_usb_out() after USB completion.
 * @return A USB-aligned packet buffer, or NULL until a slot can be armed.
 */
uint8_t *cdc_uart_bridge_usb_out_slot(void);
#endif

void cdc_uart_bridge_set_line_coding(const struct cdc_line_coding *line_coding);
void cdc_uart_bridge_get_line_coding(struct cdc_line_coding *line_coding);
void cdc_uart_bridge_set_dtr(bool enabled);
bool cdc_uart_bridge_is_open(void);
void cdc_uart_bridge_set_rts(bool enabled);
void cdc_uart_bridge_reset(void);
void cdc_uart_bridge_get_stats(cdc_uart_bridge_stats_t *stats);

#ifdef PROBEX_CDC_COPY_AUDIT
#define PROBEX_CDC_COPY_AUDIT_BUCKETS 8U
#define PROBEX_CDC_COPY_AUDIT_FIELDS 13U
/** Read the diagnostic CDC TX copy counters.
 * @param[out] rows Counters grouped by short packet, unaligned pointer and ring wrap.
 * @param[in] clear Clear the stored counters after reading them.
 */
void cdc_uart_copy_audit_peaks(
    uint32_t rows[PROBEX_CDC_COPY_AUDIT_BUCKETS][PROBEX_CDC_COPY_AUDIT_FIELDS], bool clear);
#endif

#if defined(PROBEX_SCHED_AUDIT) && defined(PROBEX_CDC_SERVICE_IRQ)
/** Return the cumulative number of UART TX batches started with a DMA link.
 * @return Number of chained TX submissions since firmware startup.
 */
uint32_t cdc_uart_tx_chain_count(void);
/** Return the cumulative bytes accepted directly into the UART TX slots.
 * @return Byte count since firmware startup, modulo 2^32.
 */
uint32_t cdc_uart_tx_direct_bytes(void);
#endif

#endif
