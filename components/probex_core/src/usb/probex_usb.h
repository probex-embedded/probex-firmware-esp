/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/** @file probex_usb.h @brief USB endpoint, buffer, and reset contracts. */
/** @defgroup probex_usb_api USB and protocol service
 * @brief Probe USB I/O, buffer ownership, and foreground recovery.
 */
/** @addtogroup probex_usb_api
 * @{ */
#ifndef PROBER_USB_H
#define PROBER_USB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "probex_protocol.h"

#define PROBER_USB_BUS_ID 0U

#define PROBER_USB_VENDOR_IN_EP  0x81U
#define PROBER_USB_VENDOR_OUT_EP 0x02U
#define PROBER_USB_CDC_IN_EP     0x83U
#define PROBER_USB_CDC_OUT_EP    0x04U
#define PROBER_USB_CDC_INT_EP    0x85U

/* One OUT transfer must be able to contain any maximum-size tunnel frame. */
#define PROBER_USB_BULK_PACKET_SIZE_HS            512U
#ifndef PROBER_USB_CDC_IN_BATCH_BYTES
#define PROBER_USB_CDC_IN_BATCH_BYTES PROBER_USB_BULK_PACKET_SIZE_HS
#endif
#define PROBER_USB_HS_BULK_PACKETS_PER_MICROFRAME 13U
#define PROBER_USB_VENDOR_OUT_BUFFER_SIZE         ((PROBER_MAX_FRAME_SIZE + 7U) & ~7U)

struct probex_vendor_tx_slot;
typedef struct probex_vendor_tx_slot probex_vendor_tx_slot_t;

/** Counters and reset diagnostics for the current firmware boot. */
typedef struct {
    uint32_t vendor_out_retries;
    uint32_t cdc_out_retries;
    uint32_t vendor_zlp_retries;
    uint32_t cdc_zlp_retries;
    uint32_t vendor_tx_watchdogs;
    uint32_t cdc_tx_watchdogs;
    uint32_t uptime_ms;        /**< Milliseconds since firmware start, modulo 2^32. */
    uint32_t usb_resets;       /**< Bus resets delivered to the firmware. */
    uint32_t usb_disconnects; /**< Disconnect events delivered to the firmware. */
    uint32_t reset_flags;      /**< Latched hardware reset causes consumed at startup. */
    uint32_t cdc_in_retries;
} probex_usb_diagnostics_t;

/** Initialize the CherryUSB device after the PAL configures its hardware.
 * @param[in] busid Logical CherryUSB bus ID.
 * @param[in] reg_base Controller MMIO base supplied by probex_pal_usb_hw_init().
 */
void probex_usb_init(uint8_t busid, uintptr_t reg_base);
/** Notify the service after endpoint DMA drains and CherryUSB receives the bus reset. */
void probex_usb_on_hw_bus_reset(void);
/** Check an EP0 setup packet before dispatch. SET_CONFIGURATION can require
 * draining non-control DMA, indicated by @p need_quiesce.
 * @param[in] busid CherryUSB bus ID for the control endpoint.
 * @param[in] setup Eight bytes of the USB SETUP packet in wire order.
 * @param[out] need_quiesce Set when non-control DMA must drain before dispatch. May be NULL.
 * @return true to forward the packet. False means EP0 has been stalled.
 */
bool probex_usb_on_ep0_setup_precheck(uint8_t busid, const uint8_t *setup, bool *need_quiesce);
/** Foreground safe point. Call only outside protocol dispatch, with no live
 * RX borrow. After a USB bus reset, reclaim buffers once the controller has
 * drained DMA and the engine has reset the protocol session. Rearm endpoints
 * only after configuration.
 * @param[in] sample_poll Optional foreground sampler to run between USB steps.
 */
void probex_usb_poll(void (*sample_poll)(bool wait));
/** Service live endpoints without reclaiming buffers borrowed by the dispatcher. */
void probex_usb_poll_during_transfer(void);
/** Whether the host has configured the device.
 * @return true after the host configures the device.
 */
bool probex_usb_is_configured(void);
/** Whether a USB event requires resetting the protocol session.
 * @return true while a USB session reset is pending.
 */
bool probex_usb_protocol_reset_pending(void);

/** Read-only views of the same live flags used by protocol dispatch. The
 * sampler binds them once and checks them before every scan. */
typedef struct {
    const volatile bool *requested;
    const volatile bool *rx_overflow;
} probex_usb_reset_guard_t;

/** Bind the live reset and RX overflow flags for polling from the sample path.
 * @return Read-only pointers to live firmware flags. The fields remain valid for the firmware lifetime.
 */
probex_usb_reset_guard_t probex_usb_bind_reset_guard(void);
/** Consume a pending protocol reset request from foreground.
 * @return true when a pending reset request was consumed.
 */
bool probex_usb_take_protocol_reset_request(void);
/** Consume the TX watchdog event before submitting another vendor IN transfer.
 * The outstanding slot remains owned by USB until DMA completes or is drained
 * during bus reset. The protocol engine decides how to recover the stream.
 * @return true when a TX watchdog event was consumed.
 */
bool probex_usb_take_vendor_tx_abandoned(void);
/** Consume a bootloader handoff made ready by vendor IN completion.
 * @return Bootloader destination ready for foreground handoff, or PROBEX_BOOTLOADER_NONE.
 */
probex_bootloader_t probex_usb_take_reboot_request(void);
/** Copy a coherent diagnostics snapshot into caller storage.
 * @param[out] diagnostics Writable snapshot destination. NULL makes this call a no-op.
 */
void probex_usb_get_diagnostics(probex_usb_diagnostics_t *diagnostics);

/** Borrow the next contiguous vendor RX span without consuming it.
 * @param[out] data Address of the borrowed bytes. Use only when the return is nonzero.
 * @return Number of contiguous bytes available.
 * @warning Finish using the span before consuming or flushing it or calling probex_usb_poll(). */
size_t probex_usb_vendor_rx_peek(uint8_t **data);
/** Release @p length bytes from the current vendor RX span.
 * @param[in] length Number of bytes the caller has finished using from the receive queue.
 */
void probex_usb_vendor_rx_consume(size_t length);
#if defined(PROBEX_JTAG_FRAME_DMA) && defined(PROBEX_JTAG_SBA_WRITE_CONTINUATION)
/** Release a borrowed frame and defer OUT priming when another frame is queued.
 * @param[in] length Number of bytes no longer borrowed by the caller.
 * @param[out] next Address of the next borrowed span, valid until consume or flush.
 * @return Number of queued bytes in that span, or zero if none is ready.
 */
size_t probex_usb_vendor_rx_advance(size_t length, uint8_t **next);
/** Prime a pending vendor OUT without retiring or reclaiming any borrowed span. */
void probex_usb_vendor_rx_prime(void);
#endif
/** Discard queued vendor RX data when no caller is borrowing it. */
void probex_usb_vendor_rx_flush(void);
/** Whether vendor IN can accept a transfer.
 * @return true when the vendor endpoint can accept a slot.
 */
bool probex_usb_vendor_tx_ready(void);
/** Submit a TX slot. Ownership transfers to USB only on success.
 * @param[in] slot Filled vendor TX slot.
 * @param[in] reboot_after_tx Optional bootloader destination to publish after transfer completion.
 * @return true when USB accepted the slot. */
bool probex_usb_vendor_submit_slot(probex_vendor_tx_slot_t *slot, probex_bootloader_t reboot_after_tx);

/** Whether CDC IN can accept a transfer.
 * @return true when CDC IN can accept a write.
 */
bool probex_usb_cdc_tx_ready(void);
#ifdef PROBEX_CDC_RX_ZERO_COPY
/** Queue a DMA-visible UART RX span without copying it.
 * @param[in] data Borrowed span, valid until the completion callback.
 * @param[in] length Number of bytes to send.
 * @param[in] release Receives the bytes sent, or zero after controller quiescence.
 * @return Whether USB took ownership of the span.
 */
bool probex_usb_cdc_submit_borrowed(const uint8_t *data, uint16_t length, void (*release)(uint16_t));
#else
/** Submit @p length bytes from @p data to CDC IN.
 * @param[in] data Caller buffer, copied to USB-owned storage before this call returns.
 * @param[in] length Number of bytes to copy, up to PROBER_USB_CDC_IN_BATCH_BYTES.
 * @return true when the transfer was accepted for submission.
 */
bool probex_usb_cdc_submit(const uint8_t *data, size_t length);
#endif
/** Forward a pending CDC OUT packet to the UART bridge and schedule rearm.
 * @param[in] bridge_space_changed Whether the bridge released space since its last poll.
 */
void probex_usb_cdc_out_resume(bool bridge_space_changed);

#endif
/** @} */
