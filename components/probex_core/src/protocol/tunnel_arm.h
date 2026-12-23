/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef TUNNEL_ARM_H
#define TUNNEL_ARM_H

#include "tunnel_arm_protocol.h"
#include "probex_sched.h"

struct probex_vendor_tx_slot;

#if defined(PROBEX_ENABLE_ARM_STRICT_DUMP) && PROBEX_ENABLE_ARM
#ifdef PROBEX_ENABLE_ARM_PACED_RTT
probex_status_t arm_paced_stop_continuous(void);
#endif
bool arm_paced_active(void);
bool arm_paced_timer_mode(void);
/** Whether buffered timer samples need priority over accepting more CDC OUT data.
 * @return True while the sample backlog is above the CDC OUT service limit.
 */
bool arm_paced_cdc_out_hold(void);
#ifdef PROBEX_SCHED_AUDIT
/** Report UART DMA bytes, elapsed cycles and count of completed timer captures.
 * @param[out] stats Three counters in the order described above.
 * @param[in] clear Reset the counters after reading them.
 */
void arm_paced_timer_uart_audit(uint32_t stats[3], bool clear);
#ifdef PROBEX_COMPACT_ILM
enum { ARM_PACED_USB_AUDIT_COUNT = 11U };
/** Record submission of a 5 us capture frame to the USB controller.
 * @param[in] frame Wire frame.
 * @param[in] length Wire frame length in bytes.
 */
void arm_paced_usb_audit_submit(const uint8_t *frame, uint16_t length);
/** Timestamp observation of a vendor IN completion in the controller IRQ. */
void arm_paced_usb_audit_irq(void);
/** Record the foreground release of the completed vendor IN frame. */
void arm_paced_usb_audit_release(void);
/** Read the 5 us capture frame latency peaks and overflow counters.
 * @param[out] stats Peaks in cycles, frame and overflow counts, and the last overflow position.
 * @param[in] clear Reset the values after reading them.
 */
void arm_paced_usb_audit_read(uint32_t stats[ARM_PACED_USB_AUDIT_COUNT], bool clear);
#endif
#endif
bool arm_paced_ready(void);
void arm_paced_poll(bool wait);
void arm_paced_abort(probex_status_t status);
void arm_paced_reset(void);
probex_status_t arm_paced_take(struct probex_vendor_tx_slot *slot, tunnel_reply_t *reply);
probex_status_t arm_paced_start(const probex_session_t *session, const tunnel_frame_t *request,
                                tunnel_reply_t *reply);
#else
static inline bool arm_paced_active(void) { return false; }
static inline bool arm_paced_timer_mode(void) { return false; }
static inline bool arm_paced_cdc_out_hold(void) { return false; }
static inline bool arm_paced_ready(void) { return false; }
static inline void arm_paced_abort(probex_status_t status) { (void)status; }
static inline void arm_paced_reset(void) {}
static inline probex_status_t arm_paced_take(struct probex_vendor_tx_slot *slot, tunnel_reply_t *reply)
{
    (void)slot;
    (void)reply;
    return PROBER_STATUS_UNAVAILABLE;
}
#endif

#endif
