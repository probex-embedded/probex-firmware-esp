/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef PROBER_PROTOCOL_H
#define PROBER_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "probex_features.h"

#define PROBER_PROTOCOL_MAJOR 2U
#define PROBER_PROTOCOL_MINOR 0U

#define PROBER_OPTION_CJTAG_IN_PAIR 0x01U

#define RISCV_DEBUG_TUNNEL_MAJOR 1U
#define RISCV_DEBUG_TUNNEL_MINOR 31U
#define JTAG_TUNNEL_MAJOR        1U
#define JTAG_TUNNEL_MINOR        4U

#define PROBER_TUNNEL_CONTROL     0x00U
#define PROBER_TUNNEL_RISCV_DEBUG 0x01U
#define PROBER_TUNNEL_JTAG        0x02U

#define PROBER_TUNNEL_ARM         0x03U
#define PROBER_TUNNEL_WCH         0x04U
#define PROBER_TUNNEL_CJTAG       0x05U
#define PROBER_TUNNEL_SPI         0x11U
#define PROBER_TUNNEL_GPIO        0x12U

#define PROBER_FRAME_HEADER_SIZE 8U
#ifndef PROBER_MAX_WIRE_PAYLOAD
#define PROBER_MAX_WIRE_PAYLOAD 8180U
#endif
#define PROBER_MIN_HOST_PAYLOAD 256U
#define PROBER_MAX_FRAME_SIZE (PROBER_FRAME_HEADER_SIZE + PROBER_MAX_WIRE_PAYLOAD)

_Static_assert(PROBER_MAX_WIRE_PAYLOAD >= PROBER_MIN_HOST_PAYLOAD, "wire payload must hold minimum host window");
_Static_assert(PROBER_MAX_WIRE_PAYLOAD <= 8180U, "wire payload cannot exceed V2.0 maximum frame window");
_Static_assert((PROBER_MAX_WIRE_PAYLOAD % 2U) == 0U, "wire payload must remain halfword-aligned");

#define PROBER_FRAME_CLASS_MASK    0x03U
#define PROBER_FRAME_REQUEST       0x00U
#define PROBER_FRAME_RESPONSE      0x01U
#define PROBER_FRAME_EVENT         0x02U
#define PROBER_FRAME_STREAM        0x03U
#define PROBER_FRAME_ERROR         0x04U
#define PROBER_FRAME_MORE          0x08U
#define PROBER_FRAME_RESERVED_MASK 0xF0U

/* Firmware bootloader destinations. NONE is internal to reply delivery. */
typedef uint8_t probex_bootloader_t;
enum {
    PROBEX_BOOTLOADER_NONE = 0U,
    PROBEX_BOOTLOADER_ROM_ISP = 1U,
    PROBEX_BOOTLOADER_UF2 = 2U,
};

typedef uint8_t probex_voltage_preset_t;
enum {
    PROBEX_VOLTAGE_3V3 = 0U,
    PROBEX_VOLTAGE_1V8 = 1U,
    PROBEX_VOLTAGE_5V0 = 2U,
    PROBEX_VOLTAGE_1V2 = 3U,
    PROBEX_VOLTAGE_2V5 = 4U,
    PROBEX_VOLTAGE_AUTO = 5U,
};

/* Common command status values from the protocol design. */
typedef enum probex_status {
    PROBER_STATUS_OK = 0x00,
    PROBER_STATUS_UNSUPPORTED_OPCODE = 0x01,
    PROBER_STATUS_INVALID_ARGUMENT = 0x02,
    PROBER_STATUS_INVALID_STATE = 0x03,
    PROBER_STATUS_BUSY = 0x04,
    PROBER_STATUS_TIMEOUT = 0x05,
    PROBER_STATUS_CANCELLED = 0x06,
    PROBER_STATUS_RESOURCE_CONFLICT = 0x07,
    PROBER_STATUS_IO_FAULT = 0x08,
    PROBER_STATUS_LENGTH_MISMATCH = 0x09,
    PROBER_STATUS_NOT_CONFIGURED = 0x0A,
    PROBER_STATUS_SAFETY_INTERLOCK = 0x0B,
    PROBER_STATUS_OVERFLOW = 0x0C,
    PROBER_STATUS_UNAVAILABLE = 0x0D,
    PROBER_STATUS_VERSION_MISMATCH = 0x0E,
    PROBER_STATUS_INTERNAL_FAULT = 0x0F,
} probex_status_t;

static inline uint16_t probex_load_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t probex_load_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t probex_load_le64(const uint8_t *p)
{
    return (uint64_t)probex_load_le32(p) | ((uint64_t)probex_load_le32(p + 4U) << 32);
}

static inline void probex_store_le16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static inline void probex_store_le32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static inline void probex_store_le64(uint8_t *p, uint64_t value)
{
    probex_store_le32(p, (uint32_t)value);
    probex_store_le32(p + 4U, (uint32_t)(value >> 32));
}

#endif
