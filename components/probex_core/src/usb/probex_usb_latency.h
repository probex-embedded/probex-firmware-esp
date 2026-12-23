/* SPDX-License-Identifier: BSD-3-Clause */
#pragma once

#include <stdint.h>

/* Optional lab instrumentation for single-request round trips. */
enum probex_usb_stage {
    PROBEX_USB_OUT = 1,
    PROBEX_USB_REARM,
    PROBEX_USB_PARSED,
    PROBEX_USB_DISPATCH,
    PROBEX_USB_REPLY,
    PROBEX_USB_SUBMIT,
    PROBEX_USB_ARMED,
    PROBEX_USB_COMPLETE,
};

#ifdef PROBEX_USB_LATENCY_TRACE
/**
 * Record a lab-only USB transaction boundary.
 * @param[in] stage Boundary reached by the driver or dispatcher.
 * @param[in] header Request or response header at OUT and SUBMIT, otherwise null.
 */
void probex_usb_latency_mark(enum probex_usb_stage stage, const uint8_t *header);
#else
#define probex_usb_latency_mark(stage, header) ((void)0)
#endif

#ifdef PROBEX_USB_STOP_TRACE
/**
 * Timestamp the return from request dispatch, using the parsed frame identity.
 * @param[in] tunnel Wire tunnel ID.
 * @param[in] opcode Request opcode.
 * @param[in] tag Request tag.
 */
void probex_usb_stop_reply(uint8_t tunnel, uint8_t opcode, uint16_t tag);
#endif
