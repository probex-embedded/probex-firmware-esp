/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
/* Minimal alignment shim for probex_vendor_tx_slots.{h,c} when CherryUSB is
 * not enabled (e.g. Wi-Fi/TCP builds on ESP32-C6). */
#ifndef PROBEX_ESP_USBD_CORE_SHIM_H
#define PROBEX_ESP_USBD_CORE_SHIM_H

#ifndef CONFIG_USB_ALIGN_SIZE
#define CONFIG_USB_ALIGN_SIZE 16U
#endif

#ifndef USB_NOCACHE_RAM_SECTION
#define USB_NOCACHE_RAM_SECTION
#endif

#ifndef USB_MEM_ALIGNX
#define USB_MEM_ALIGNX __attribute__((aligned(CONFIG_USB_ALIGN_SIZE)))
#endif

#endif /* PROBEX_ESP_USBD_CORE_SHIM_H */
