/*
 * Copyright (c) 2026, ProbeX Contributors
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "probex_memory.h"
#include "probex_pal.h"

#include <stdint.h>

/*
 * Portable fallback implementations for architectures without custom assembly.
 * Preserves word-aligned burst behavior when both buffers share 4-byte
 * alignment while remaining safe on unaligned byte spans.
 */
PROBER_DEBUG_RAMFUNC
void *probex_memcpy(void *destination, const void *source, size_t length)
{
    uint8_t *dst = (uint8_t *)destination;
    const uint8_t *src = (const uint8_t *)source;

    if ((((uintptr_t)dst | (uintptr_t)src) & 3U) == 0U) {
        while (length >= sizeof(uint32_t)) {
            *(uint32_t *)dst = *(const uint32_t *)src;
            dst += sizeof(uint32_t);
            src += sizeof(uint32_t);
            length -= sizeof(uint32_t);
        }
    }
    while (length > 0U) {
        *dst++ = *src++;
        --length;
    }
    return destination;
}

void *probex_memset(void *destination, int value, size_t length)
{
    uint8_t *dst = (uint8_t *)destination;
    const uint8_t byte = (uint8_t)value;

    if (length >= sizeof(uint32_t)) {
        const uint32_t pattern = (uint32_t)byte * 0x01010101UL;
        while ((((uintptr_t)dst) & 3U) != 0U) {
            *dst++ = byte;
            --length;
        }
        while (length >= sizeof(uint32_t)) {
            *(uint32_t *)dst = pattern;
            dst += sizeof(uint32_t);
            length -= sizeof(uint32_t);
        }
    }
    while (length > 0U) {
        *dst++ = byte;
        --length;
    }
    return destination;
}
